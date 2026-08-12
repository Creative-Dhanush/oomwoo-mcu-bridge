<div align="center">

# oomwoo_mcu_bridge

*The ROS 2 side of the OOMWOO CPU↔MCU serial link.*

ROS 2 Jazzy · rclpy · lifecycle node · custom serial protocol

![License](https://img.shields.io/badge/license-Apache--2.0-blue)
[![Part of OOMWOO](https://img.shields.io/badge/part%20of-OOMWOO-5eead4)](https://github.com/makerspet/oomwoo)

</div>

Translates standard ROS 2 interfaces into the OOMWOO CPU/MCU serial contract and
publishes MCU telemetry back as standard ROS 2 topics. It is the counterpart to
the MCU firmware in
[Creative-Dhanush/oomwoo-io-firmware](https://github.com/Creative-Dhanush/oomwoo-io-firmware),
and it implements the mapping drafted in
[`io-board-interface/xbattlax/docs/ros2_mapping.md`](https://github.com/makerspet/oomwoo/blob/main/contributions/io-board-interface/xbattlax/docs/ros2_mapping.md)
— which named this node `oomwoo_mcu_bridge` before it existed — plus the topic
table in [`SOFTWARE_INTERFACES.md`](https://github.com/makerspet/oomwoo/blob/main/docs/SOFTWARE_INTERFACES.md)
§"Hardware Bridge Draft".

**It runs today with no hardware**, against `ow_sim_mcu` — the firmware's own
safety core speaking the real binary protocol over a pseudo-terminal. That is
the whole point: the CPU side and the MCU side can now be developed and tested
end to end before the I/O board is fabbed.

```
Nav2 / recovery / jobs                 ow_sim_mcu (today)
        │                              real I/O board (later)
        ▼                                      ▲
 oomwoo_mcu_bridge ──── OW binary frames ──────┘
        │                (UART or pty)
        ▼
 /joint_states  /odom  /battery_state  /oomwoo/io/*  /diagnostics
```

## The design rule

**ROS 2 owns behaviour. The MCU owns safety.** The bridge is deliberately thin:
it clamps, translates, and forwards. It does not decide to back away from a
cliff, retry a stalled brush, or override a latched fault.

The consequence worth internalising: **when this node stops sending heartbeats
— including by crashing — the MCU stops the motors by itself.** That is not a
fallback path, it is the design. There is an end-to-end test for it below.

## Quick start (no hardware)

Build the simulator in the firmware repo:

```bash
git clone https://github.com/Creative-Dhanush/oomwoo-io-firmware
cd oomwoo-io-firmware && pio run -e native_sim
```

Build and launch the bridge:

```bash
colcon build --packages-select oomwoo_mcu_bridge
source install/setup.bash
ros2 launch oomwoo_mcu_bridge demo.launch.py \
    sim_binary:=/path/to/oomwoo-io-firmware/.pio/build/native_sim/program
```

The launch file starts the simulator and walks the bridge through
configure → activate. Then, in other terminals:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard   # drive it
ros2 topic echo /odom
ros2 topic echo /oomwoo/io/cliff
ros2 service call /oomwoo/io/clear_faults std_srvs/srv/Trigger
```

To trigger a fault, type `cliff left on` into the simulator's stdin (run it by
hand for that — `ros2 launch` does not forward stdin to a managed process).
The wheels stop, `/oomwoo/io/cliff` goes to 1, and **`/cmd_vel` cannot bring
them back** — only `/oomwoo/io/clear_faults` can, and only once the cliff is
physically gone.

## Interfaces

### Subscribed

| Topic | Type | MCU frame |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | `DRIVE_SETPOINT`, clamped and duration-bounded |
| `/oomwoo/dock/final_cmd_vel` | `geometry_msgs/Twist` | `DRIVE_SETPOINT` with tighter clamps and shorter duration |
| `/oomwoo/safety/e_stop` | `std_msgs/Bool` | `ESTOP_SET` |
| `/oomwoo/cleaning/main_brush_pct` | `std_msgs/UInt8` | `CLEANING_MOTORS_SET` |
| `/oomwoo/cleaning/side_brush_pct` | `std_msgs/UInt8` | `CLEANING_MOTORS_SET` |
| `/oomwoo/cleaning/fan_pct` | `std_msgs/UInt8` | `CLEANING_MOTORS_SET` |
| `/oomwoo/cleaning/pump_pct` | `std_msgs/UInt8` | `CLEANING_MOTORS_SET` |
| `/oomwoo/lidar/motor_pct` | `std_msgs/UInt8` | `LIDAR_MOTOR_SET` |
| `/oomwoo/io/clear_faults` (service) | `std_srvs/Trigger` | `CLEAR_LATCHED_FAULT` |

The four cleaning percentages arrive on separate topics but ship in one frame,
so the last value of each is remembered and the whole set is re-sent when any
one changes.

### Published

| Topic | Type | Source frame |
|---|---|---|
| `/joint_states` | `sensor_msgs/JointState` | `FAST_TELEMETRY` encoder ticks |
| `/odom` | `nav_msgs/Odometry` | `FAST_TELEMETRY`, dead-reckoned |
| `/battery_state` | `sensor_msgs/BatteryState` | `FAST_TELEMETRY` voltage only — see gaps |
| `/oomwoo/io/bumper` | `std_msgs/UInt8` | `FAST_TELEMETRY` |
| `/oomwoo/io/cliff` | `std_msgs/UInt8` | `FAST_TELEMETRY` |
| `/oomwoo/io/wheel_drop` | `std_msgs/UInt8` | `FAST_TELEMETRY` |
| `/oomwoo/io/dock` | `std_msgs/UInt8` | `FAST_TELEMETRY` dock bits |
| `/oomwoo/status` | `std_msgs/String` | JSON, on each `SAFETY_EVENT` |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | lifecycle state, frame counts, CRC drops, latch masks |

Sensor and safety topics are **reliable + volatile**, per
`SOFTWARE_INTERFACES.md`: a stale "all clear" must never be replayed to a late
subscriber.

### Lifecycle

| State | Behaviour |
|---|---|
| `unconfigured` | No serial connection, no output. |
| `inactive` | Serial open, telemetry **published**, no heartbeat, nothing sent. Lets you inspect a robot without arming it. |
| `active` | Heartbeat running, setpoints forwarded, telemetry published. |
| `error` | Heartbeat stopped, setpoints zeroed, cause in `/diagnostics`. |

## Known contract gaps

Interfaces that `ros2_mapping.md` specifies and this node **does not** publish,
because the data does not exist on the wire yet. Left unimplemented rather than
filled with plausible values — a fabricated `/battery_state.percentage` is worse
than a missing one, because Nav2 and Home Assistant are entitled to trust it.

| Interface | Blocked on |
|---|---|
| `/battery_state` current, charge, percentage, charging status | `POWER_TELEMETRY` has no payload layout in the contract |
| `/oomwoo/io/mcu_status` | `MCU_DIAGNOSTIC` has no payload layout |
| `/oomwoo/dock_ir/*` (4 topics) | no IR-strength field exists in any defined frame |
| `/oomwoo/dock/state` | belongs to the `dock-cycle` module, not this one |
| Selective fault clearing | `std_srvs/Trigger` cannot carry a fault mask; the service currently clears all codes |

Two further findings worth raising against the contract itself:

* **`FAST_TELEMETRY.safety_latched_flags` is one byte, but `SafetyEvent` runs
  1..10.** `CPU_HEARTBEAT_TIMEOUT` (9) and `ESTOP` (10) do not fit in the
  periodic snapshot. This node therefore tracks those two from their
  `SAFETY_EVENT` frames instead, which works but means latch state arrives by
  two different routes.
* **A CPU that attaches late misses `MCU_HELLO`,** and the message catalog has
  no CPU→MCU "identify" request to ask again with. On a pty the boot frame sits
  in the buffer; on a real UART it is simply gone.

## Odometry caveat

`/odom` is dead reckoning from encoder ticks — no IMU fusion, no slip model — so
it drifts. It is also only as correct as the `ticks_per_meter` and
`wheel_base_m` parameters, and **both are placeholders**: the board `SPEC.md`
does not fix gearbox ratio or encoder resolution yet. Treat `/odom` as something
to fuse, not something to trust.

## Tests

```bash
colcon test --packages-select oomwoo_mcu_bridge          # 10 framing unit tests
python3 src/oomwoo_mcu_bridge/test/integration_test.py \
    --sim-binary /path/to/ow_sim_mcu                     # 5 end-to-end cases
```

The unit tests cover the framing layer, including the one place
`FrameStreamDecoder` deliberately diverges from the upstream reference — plus a
test asserting the reference really does lose byte-at-a-time input, so if
upstream ever fixes it, that test fails and tells us to delete our version.

There is no `ament_flake8`/`ament_pep257` gate. ament's plugin set mandates
single quotes and a docstring on every function; the vendored upstream codec
breaks both, and reformatting a vendored file to satisfy a linter would defeat
the reason for vendoring it unmodified.

The integration test asserts on ROS 2 topics only — what a Nav2 stack would
see — across five cases: bring-up and telemetry, `/cmd_vel` moving the robot, a
cliff latching and refusing to be overridden, the clear-faults service releasing
it, and **deactivating the bridge stopping the robot with nothing in ROS 2
asking the MCU to stop.**

CI runs all of it in the `ros:jazzy-ros-base` container, and builds `ow_sim_mcu`
from the firmware repo to do it — so if the two sides ever diverge, CI fails.

## Relationship to the rest of OOMWOO

* MCU firmware: [Creative-Dhanush/oomwoo-io-firmware](https://github.com/Creative-Dhanush/oomwoo-io-firmware)
* Serial contract and this node's mapping: [io-board-interface](https://github.com/makerspet/oomwoo/tree/main/contributions/io-board-interface) (xbattlax) — the codec in `oomwoo_mcu_frame.py` is vendored from there unmodified, deliberately, so both ends of the link share one definition of the wire format
* Board: [oomwoo-io-board](https://github.com/makerspet/oomwoo-io-board)
* It replaces the newline-delimited-JSON stub in [oomwoo-install](https://github.com/makerspet/oomwoo-install) `ubuntu/tools/oomwoo_sim_mcu_serial.py` as the thing CPU-side code talks to

## License

[Apache License 2.0](LICENSE).
