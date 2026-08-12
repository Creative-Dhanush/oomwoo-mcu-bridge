"""``oomwoo_mcu_bridge`` -- the ROS 2 side of the OOMWOO CPU/MCU serial link.

Implements the mapping in
``contributions/io-board-interface/xbattlax/docs/ros2_mapping.md`` (which names
this node) and the topic table in ``docs/SOFTWARE_INTERFACES.md``
§"Hardware Bridge Draft". Node name, topic names, message types, lifecycle
states, and the arbitration rules are taken from those documents rather than
invented here; where a specified interface cannot be implemented yet, it is
left out and listed in the README instead of being faked.

The division of responsibility this node is built around: **ROS 2 owns
behaviour, the MCU owns safety.** So the bridge is deliberately thin. It
clamps, translates, and forwards. It does not decide to back away from a
cliff, retry a stalled brush, or override a latched fault -- and critically,
when it stops sending heartbeats for any reason, including crashing, the MCU
stops the motors on its own. That is the design, not a fallback.
"""

from __future__ import annotations

import math
import struct
from typing import Optional

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Quaternion, Twist
from nav_msgs.msg import Odometry
from rclpy.lifecycle import LifecycleNode, State, TransitionCallbackReturn
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import BatteryState, JointState
from std_msgs.msg import Bool, String, UInt8
from std_srvs.srv import Trigger

from .oomwoo_mcu_frame import (
    MAX_ANGULAR_MRAD_S,
    MAX_LINEAR_MM_S,
    MAX_SETPOINT_DURATION_MS,
    MessageType,
    SafetyEvent,
    pack_cleaning_motors,
    pack_drive_setpoint,
    pack_heartbeat,
    unpack_fast_telemetry,
)
from .serial_link import OwSerialLink

# Latched-fault bit for a SafetyEvent code: bit (code - 1), matching the
# firmware's fault_bit().
def fault_bit(event: SafetyEvent) -> int:
    return 1 << (int(event) - 1)


# Faults that must stop the bridge forwarding motion, per ros2_mapping.md's
# "Arbitration" section: "stop forwarding motion while e-stop, cliff,
# wheel-drop, or CPU timeout is latched".
#
# Only the ones that fit in FAST_TELEMETRY's 8-bit safety_latched_flags can be
# read from the periodic snapshot; ESTOP (code 10) and CPU_HEARTBEAT_TIMEOUT
# (code 9) do not fit, so those two are tracked from their SAFETY_EVENT frames
# instead. See the README's "Known contract gaps".
MOTION_BLOCKING_TELEMETRY_BITS = (
    fault_bit(SafetyEvent.CLIFF_LEFT)
    | fault_bit(SafetyEvent.CLIFF_RIGHT)
    | fault_bit(SafetyEvent.WHEEL_DROP_LEFT)
    | fault_bit(SafetyEvent.WHEEL_DROP_RIGHT)
)

EVENT_TRACKED_LATCHES = (SafetyEvent.ESTOP, SafetyEvent.CPU_HEARTBEAT_TIMEOUT)


def yaw_to_quaternion(yaw: float) -> Quaternion:
    return Quaternion(x=0.0, y=0.0, z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0))


class OomwooMcuBridge(LifecycleNode):
    def __init__(self) -> None:
        super().__init__("oomwoo_mcu_bridge")

        # -- parameters ----------------------------------------------------
        self.declare_parameter("device", "/tmp/oomwoo-mcu-serial")
        self.declare_parameter("heartbeat_period_ms", 50)
        self.declare_parameter("poll_period_ms", 5)
        self.declare_parameter("diagnostics_period_ms", 1000)
        # Clamps. Defaulted to the contract's own limits so the bridge can
        # never ask for something pack_drive_setpoint would reject, but
        # overridable downward for a cautious bring-up.
        self.declare_parameter("max_linear_mm_s", MAX_LINEAR_MM_S)
        self.declare_parameter("max_angular_mrad_s", MAX_ANGULAR_MRAD_S)
        self.declare_parameter("setpoint_duration_ms", 200)
        # Docking's low-speed final approach: "tighter velocity clamps and
        # shorter setpoint durations than normal navigation".
        self.declare_parameter("dock_max_linear_mm_s", 100)
        self.declare_parameter("dock_max_angular_mrad_s", 800)
        self.declare_parameter("dock_setpoint_duration_ms", 100)
        # Odometry geometry. Placeholders until SPEC.md fixes them; /odom is
        # only as trustworthy as these two numbers.
        self.declare_parameter("wheel_base_m", 0.235)
        self.declare_parameter("ticks_per_meter", 2000.0)
        self.declare_parameter("wheel_radius_m", 0.035)
        self.declare_parameter("odom_frame_id", "odom")
        self.declare_parameter("base_frame_id", "base_link")
        self.declare_parameter("left_wheel_joint", "left_wheel_joint")
        self.declare_parameter("right_wheel_joint", "right_wheel_joint")

        self._link: Optional[OwSerialLink] = None
        self._timers: list = []

        # Actuator setpoints are sticky: the contract sends all four cleaning
        # percentages in one CLEANING_MOTORS_SET, but ROS 2 publishes them on
        # four separate topics, so the last value of each is remembered and the
        # whole set is re-sent whenever any one changes.
        self._cleaning = {"main_brush": 0, "side_brush": 0, "fan": 0, "pump": 0}

        self._latched_from_events = 0
        self._latched_from_telemetry = 0
        self._last_ticks: Optional[tuple] = None
        self._x = 0.0
        self._y = 0.0
        self._yaw = 0.0
        self._last_telemetry_stamp_ms: Optional[int] = None
        self._telemetry_count = 0
        self._safety_event_count = 0

    # -- helpers -----------------------------------------------------------

    def _param_int(self, name: str) -> int:
        return int(self.get_parameter(name).value)

    def _param_float(self, name: str) -> float:
        return float(self.get_parameter(name).value)

    def _param_str(self, name: str) -> str:
        return str(self.get_parameter(name).value)

    @property
    def _active(self) -> bool:
        return self._state_machine.current_state[1] == "active"

    @property
    def _motion_blocked(self) -> bool:
        """True while any latched fault forbids forwarding motion."""
        blocking = self._latched_from_telemetry & MOTION_BLOCKING_TELEMETRY_BITS
        return bool(blocking or self._latched_from_events)

    # -- lifecycle ---------------------------------------------------------

    def on_configure(self, state: State) -> TransitionCallbackReturn:
        """Serial may be open, but no heartbeat and no motion outputs."""
        device = self._param_str("device")
        try:
            self._link = OwSerialLink(device)
        except OSError as exc:
            self.get_logger().error(f"cannot open {device}: {exc}")
            return TransitionCallbackReturn.FAILURE

        # Sensor and safety state is reliable and volatile per
        # SOFTWARE_INTERFACES.md: a stale "all clear" must never be replayed to
        # a late subscriber.
        volatile = QoSProfile(
            depth=10,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.VOLATILE,
            history=QoSHistoryPolicy.KEEP_LAST,
        )

        self._pub_joint_states = self.create_publisher(JointState, "/joint_states", volatile)
        self._pub_odom = self.create_publisher(Odometry, "/odom", volatile)
        self._pub_battery = self.create_publisher(BatteryState, "/battery_state", volatile)
        self._pub_bumper = self.create_publisher(UInt8, "/oomwoo/io/bumper", volatile)
        self._pub_cliff = self.create_publisher(UInt8, "/oomwoo/io/cliff", volatile)
        self._pub_wheel_drop = self.create_publisher(UInt8, "/oomwoo/io/wheel_drop", volatile)
        self._pub_dock = self.create_publisher(UInt8, "/oomwoo/io/dock", volatile)
        self._pub_diagnostics = self.create_publisher(DiagnosticArray, "/diagnostics", volatile)
        self._pub_status = self.create_publisher(String, "/oomwoo/status", volatile)

        # Subscriptions exist while inactive but every callback returns early
        # unless active, so an inactive node is genuinely silent on the link
        # rather than merely unsubscribed.
        self._sub_cmd_vel = self.create_subscription(Twist, "/cmd_vel", self._on_cmd_vel, 1)
        self._sub_dock_cmd_vel = self.create_subscription(
            Twist, "/oomwoo/dock/final_cmd_vel", self._on_dock_cmd_vel, 1
        )
        self._sub_estop = self.create_subscription(Bool, "/oomwoo/safety/e_stop", self._on_estop, 1)
        self._cleaning_subs = [
            self.create_subscription(
                UInt8, f"/oomwoo/cleaning/{name}_pct", self._make_cleaning_cb(name), 1
            )
            for name in ("main_brush", "side_brush", "fan", "pump")
        ]
        self._sub_lidar = self.create_subscription(UInt8, "/oomwoo/lidar/motor_pct", self._on_lidar_motor, 1)
        self._srv_clear = self.create_service(Trigger, "/oomwoo/io/clear_faults", self._on_clear_faults)

        # Reading the link while inactive is intentional: telemetry is
        # published and MCU_HELLO is caught, but nothing is ever *sent*. That
        # is what lets an operator inspect a robot without arming it.
        self._timers.append(self.create_timer(self._param_int("poll_period_ms") / 1000.0, self._poll_link))
        self._timers.append(
            self.create_timer(self._param_int("diagnostics_period_ms") / 1000.0, self._publish_diagnostics)
        )

        self.get_logger().info(f"configured on {device}")
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state: State) -> TransitionCallbackReturn:
        """Heartbeat running, setpoints accepted, telemetry published."""
        self._heartbeat_timer = self.create_timer(
            self._param_int("heartbeat_period_ms") / 1000.0, self._send_heartbeat
        )
        self._timers.append(self._heartbeat_timer)
        self.get_logger().info("active: heartbeat running")
        return super().on_activate(state)

    def on_deactivate(self, state: State) -> TransitionCallbackReturn:
        """Heartbeat stops and setpoints are zeroed.

        The zero setpoint is a courtesy, not the safety mechanism -- stopping
        the heartbeat is. If this process is killed hard enough that this never
        runs, the MCU still stops the motors on heartbeat timeout.
        """
        self._send_zero_setpoint()
        if self._heartbeat_timer is not None:
            self._heartbeat_timer.cancel()
            self._heartbeat_timer = None
        self.get_logger().info("inactive: heartbeat stopped, setpoints zeroed")
        return super().on_deactivate(state)

    def on_cleanup(self, state: State) -> TransitionCallbackReturn:
        self._shutdown_link()
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state: State) -> TransitionCallbackReturn:
        self._shutdown_link()
        return TransitionCallbackReturn.SUCCESS

    def on_error(self, state: State) -> TransitionCallbackReturn:
        """Heartbeat stopped, setpoints zeroed, diagnostics explain cause."""
        self.get_logger().error("error state: heartbeat stopped, setpoints zeroed")
        if getattr(self, "_heartbeat_timer", None) is not None:
            self._heartbeat_timer.cancel()
            self._heartbeat_timer = None
        self._send_zero_setpoint()
        self._publish_diagnostics()
        return TransitionCallbackReturn.SUCCESS

    def _shutdown_link(self) -> None:
        for timer in self._timers:
            timer.cancel()
        self._timers.clear()
        self._heartbeat_timer = None
        if self._link is not None:
            self._link.close()
            self._link = None

    # -- outbound ----------------------------------------------------------

    def _send_heartbeat(self) -> None:
        if self._link is None:
            return
        stamp_ms = self.get_clock().now().nanoseconds // 1_000_000
        self._link.send(MessageType.HEARTBEAT, pack_heartbeat(stamp_ms & 0xFFFFFFFF))

    def _send_zero_setpoint(self) -> None:
        if self._link is None:
            return
        self._link.send(MessageType.DRIVE_SETPOINT, pack_drive_setpoint(0, 0, self._clamped_duration()))

    def _clamped_duration(self, requested: Optional[int] = None) -> int:
        duration = self._param_int("setpoint_duration_ms") if requested is None else requested
        return max(1, min(int(duration), MAX_SETPOINT_DURATION_MS))

    def _forward_twist(self, msg: Twist, max_linear: int, max_angular: int, duration_ms: int) -> None:
        if self._link is None or not self._active:
            return
        if self._motion_blocked:
            # Not an error: the MCU is already refusing to move and would
            # ignore this. Dropping it here keeps the link quiet and makes the
            # reason visible in diagnostics.
            return

        linear_mm_s = int(round(msg.linear.x * 1000.0))
        angular_mrad_s = int(round(msg.angular.z * 1000.0))
        linear_mm_s = max(-max_linear, min(max_linear, linear_mm_s))
        angular_mrad_s = max(-max_angular, min(max_angular, angular_mrad_s))

        self._link.send(
            MessageType.DRIVE_SETPOINT,
            pack_drive_setpoint(linear_mm_s, angular_mrad_s, self._clamped_duration(duration_ms)),
        )

    def _on_cmd_vel(self, msg: Twist) -> None:
        self._forward_twist(
            msg,
            min(self._param_int("max_linear_mm_s"), MAX_LINEAR_MM_S),
            min(self._param_int("max_angular_mrad_s"), MAX_ANGULAR_MRAD_S),
            self._param_int("setpoint_duration_ms"),
        )

    def _on_dock_cmd_vel(self, msg: Twist) -> None:
        self._forward_twist(
            msg,
            min(self._param_int("dock_max_linear_mm_s"), MAX_LINEAR_MM_S),
            min(self._param_int("dock_max_angular_mrad_s"), MAX_ANGULAR_MRAD_S),
            self._param_int("dock_setpoint_duration_ms"),
        )

    def _on_estop(self, msg: Bool) -> None:
        if self._link is None or not self._active:
            return
        # ESTOP_SET payload is "<HBH"-shaped in the contract but the reference
        # codec has no pack_estop_set, so it is built here: active flag plus a
        # reason code. reason 0 = "requested by the CPU, no further detail".


        self._link.send(MessageType.ESTOP_SET, struct.pack("<BH", 1 if msg.data else 0, 0))

    def _make_cleaning_cb(self, name: str):
        def callback(msg: UInt8) -> None:
            if self._link is None or not self._active:
                return
            self._cleaning[name] = max(0, min(100, int(msg.data)))
            self._link.send(
                MessageType.CLEANING_MOTORS_SET,
                pack_cleaning_motors(
                    self._cleaning["main_brush"],
                    self._cleaning["side_brush"],
                    self._cleaning["fan"],
                    self._cleaning["pump"],
                ),
            )

        return callback

    def _on_lidar_motor(self, msg: UInt8) -> None:
        if self._link is None or not self._active:
            return


        self._link.send(MessageType.LIDAR_MOTOR_SET, struct.pack("<B", max(0, min(100, int(msg.data)))))

    def _on_clear_faults(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        del request
        if self._link is None:
            response.success = False
            response.message = "link not open"
            return response


        # Clears every code the contract defines (1..10). A selective clear
        # needs a richer service type than std_srvs/Trigger; noted in the
        # README rather than guessed at here.
        self._link.send(MessageType.CLEAR_LATCHED_FAULT, struct.pack("<H", 0x03FF))
        # Optimistic local clear: the MCU re-latches immediately if the
        # physical cause is still present, and the next telemetry frame
        # overwrites this. Without it, a cleared fault would keep motion
        # blocked until the next telemetry arrives.
        self._latched_from_events = 0
        response.success = True
        response.message = "CLEAR_LATCHED_FAULT sent"
        return response

    # -- inbound -----------------------------------------------------------

    def _poll_link(self) -> None:
        if self._link is None:
            return
        for frame in self._link.read_frames():
            if frame.message_type == int(MessageType.FAST_TELEMETRY):
                self._handle_telemetry(frame.payload)
            elif frame.message_type == int(MessageType.SAFETY_EVENT):
                self._handle_safety_event(frame.payload)
            elif frame.message_type == int(MessageType.MCU_HELLO):
                self._handle_hello(frame.payload)
            elif frame.message_type == int(MessageType.NACK):
                self._handle_nack(frame.payload)
            # ACK, POWER_TELEMETRY and MCU_DIAGNOSTIC are accepted and ignored:
            # ACK is opt-in on the MCU side and carries no state this node
            # needs, and the other two have no payload layout in the contract
            # yet (see the README).

    def _handle_hello(self, payload: bytes) -> None:


        major, minor, build_id = struct.unpack("<HHI", payload)
        self.get_logger().info(f"MCU_HELLO: firmware {major}.{minor} build 0x{build_id:08X}")
        # A hello means the MCU (re)started: its latches were cleared with it,
        # so local belief about them must not outlive it.
        self._latched_from_events = 0
        self._latched_from_telemetry = 0

    def _handle_nack(self, payload: bytes) -> None:


        rejected_seq, error_code = struct.unpack("<HH", payload)
        self.get_logger().warning(f"MCU NACKed sequence {rejected_seq} with error {error_code}")

    def _handle_safety_event(self, payload: bytes) -> None:


        code, active, detail = struct.unpack("<HBH", payload)
        self._safety_event_count += 1
        try:
            event = SafetyEvent(code)
        except ValueError:
            self.get_logger().warning(f"unknown SafetyEvent code {code}")
            return

        if event in EVENT_TRACKED_LATCHES:
            bit = fault_bit(event)
            if active:
                self._latched_from_events |= bit
            else:
                self._latched_from_events &= ~bit

        self._publish_status(
            f'{{"safety_event": "{event.name}", "active": {str(bool(active)).lower()}, "detail": {detail}}}'
        )
        if active:
            self.get_logger().warning(f"SAFETY_EVENT {event.name} asserted (detail={detail})")
        else:
            self.get_logger().info(f"SAFETY_EVENT {event.name} cleared")

    def _handle_telemetry(self, payload: bytes) -> None:
        telemetry = unpack_fast_telemetry(payload)
        self._telemetry_count += 1
        self._latched_from_telemetry = telemetry["safety_latched_flags"]

        stamp = self.get_clock().now().to_msg()

        self._pub_bumper.publish(UInt8(data=telemetry["bumper_flags"]))
        self._pub_cliff.publish(UInt8(data=telemetry["cliff_flags"]))
        self._pub_wheel_drop.publish(UInt8(data=telemetry["wheel_drop_flags"]))
        self._pub_dock.publish(UInt8(data=telemetry["dock_flags"]))

        battery = BatteryState()
        battery.header.stamp = stamp
        battery.voltage = telemetry["battery_mv"] / 1000.0
        # Everything else is left at its "unknown" default on purpose. Current,
        # charge, capacity, percentage, and charging state live in
        # POWER_TELEMETRY, which has no payload layout in the contract yet;
        # inventing values here would put fiction on a standard ROS 2 topic
        # that other packages are entitled to trust.
        battery.current = float("nan")
        battery.charge = float("nan")
        battery.capacity = float("nan")
        battery.design_capacity = float("nan")
        battery.percentage = float("nan")
        battery.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_UNKNOWN
        battery.power_supply_health = BatteryState.POWER_SUPPLY_HEALTH_UNKNOWN
        battery.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_UNKNOWN
        battery.present = telemetry["battery_mv"] > 0
        self._pub_battery.publish(battery)

        self._publish_wheel_state(telemetry, stamp)

    def _publish_wheel_state(self, telemetry: dict, stamp) -> None:
        ticks_per_meter = self._param_float("ticks_per_meter")
        wheel_radius = self._param_float("wheel_radius_m")
        wheel_base = self._param_float("wheel_base_m")

        left_ticks = telemetry["left_ticks"]
        right_ticks = telemetry["right_ticks"]

        left_m = left_ticks / ticks_per_meter
        right_m = right_ticks / ticks_per_meter

        joint = JointState()
        joint.header.stamp = stamp
        joint.name = [self._param_str("left_wheel_joint"), self._param_str("right_wheel_joint")]
        joint.position = [left_m / wheel_radius, right_m / wheel_radius]  # radians
        self._pub_joint_states.publish(joint)

        if self._last_ticks is not None:
            # Differential-drive dead reckoning. This is odometry from encoder
            # ticks and nothing else -- no IMU fusion, no slip model -- so it
            # drifts, and it is only as correct as ticks_per_meter and
            # wheel_base_m, both of which are placeholders until SPEC.md fixes
            # them. Callers wanting a pose should fuse this, not trust it.
            delta_left = (left_ticks - self._last_ticks[0]) / ticks_per_meter
            delta_right = (right_ticks - self._last_ticks[1]) / ticks_per_meter
            delta_s = (delta_left + delta_right) / 2.0
            delta_yaw = (delta_right - delta_left) / wheel_base

            self._x += delta_s * math.cos(self._yaw + delta_yaw / 2.0)
            self._y += delta_s * math.sin(self._yaw + delta_yaw / 2.0)
            self._yaw = math.atan2(math.sin(self._yaw + delta_yaw), math.cos(self._yaw + delta_yaw))

        self._last_ticks = (left_ticks, right_ticks)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self._param_str("odom_frame_id")
        odom.child_frame_id = self._param_str("base_frame_id")
        odom.pose.pose.position.x = self._x
        odom.pose.pose.position.y = self._y
        odom.pose.pose.orientation = yaw_to_quaternion(self._yaw)
        self._pub_odom.publish(odom)

    # -- diagnostics -------------------------------------------------------

    def _publish_status(self, json_text: str) -> None:
        self._pub_status.publish(String(data=json_text))

    def _publish_diagnostics(self) -> None:
        if self._link is None:
            return
        status = DiagnosticStatus()
        status.name = "oomwoo_mcu_bridge"
        status.hardware_id = self._link.device

        if self._motion_blocked:
            status.level = DiagnosticStatus.ERROR
            status.message = "motion blocked by a latched fault"
        elif self._telemetry_count == 0:
            status.level = DiagnosticStatus.WARN
            status.message = "no telemetry received yet"
        else:
            status.level = DiagnosticStatus.OK
            status.message = "ok"

        status.values = [
            KeyValue(key="lifecycle_state", value=str(self._state_machine.current_state[1])),
            KeyValue(key="telemetry_frames", value=str(self._telemetry_count)),
            KeyValue(key="safety_events", value=str(self._safety_event_count)),
            KeyValue(key="crc_drops", value=str(self._link.dropped_frame_count)),
            KeyValue(key="tx_errors", value=str(self._link.tx_error_count)),
            KeyValue(key="latched_from_telemetry", value=f"0x{self._latched_from_telemetry:02X}"),
            KeyValue(key="latched_from_events", value=f"0x{self._latched_from_events:04X}"),
        ]

        array = DiagnosticArray()
        array.header.stamp = self.get_clock().now().to_msg()
        array.status = [status]
        self._pub_diagnostics.publish(array)


def main(argv=None) -> None:
    rclpy.init(args=argv)
    node = OomwooMcuBridge()
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
