#!/usr/bin/env python3
"""End-to-end test of the full CPU<->MCU loop, with no hardware.

Starts ``ow_sim_mcu`` (the firmware's real safety core, over a pty), starts
``oomwoo_mcu_bridge``, drives it through its lifecycle, and asserts on ROS 2
topics only -- what a Nav2 stack would actually see.

What each case is really checking:

* ``test_lifecycle_and_telemetry`` -- the link comes up and standard ROS 2
  topics carry real MCU telemetry.
* ``test_cmd_vel_moves_the_robot`` -- ``/cmd_vel`` reaches the MCU as a bounded
  ``DRIVE_SETPOINT`` and ``/odom`` moves.
* ``test_cliff_latches_and_blocks_motion`` -- an MCU-side fault stops the robot
  and is visible on ``/oomwoo/io/cliff``; ``/cmd_vel`` cannot override it.
* ``test_clear_faults_service_releases_the_latch`` -- and the CPU's only way out
  is the service, which maps to ``CLEAR_LATCHED_FAULT``.
* ``test_deactivate_stops_the_robot`` -- the CPU-watchdog design: the bridge
  going quiet is enough to stop the motors, with no cooperation from the bridge
  and nothing in ROS 2 asking the MCU to stop.

Run::

    ros2 run oomwoo_mcu_bridge ...   # not needed; this launches what it needs
    python3 test/integration_test.py --sim-binary /path/to/ow_sim_mcu
"""

from __future__ import annotations

import argparse
import os
import subprocess
import sys
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import BatteryState, JointState
from std_msgs.msg import UInt8
from std_srvs.srv import Trigger

BRIDGE_NODE = "/oomwoo_mcu_bridge"


class Harness(Node):
    """Test driver: owns the simulator process and watches the bridge's topics."""

    def __init__(self, sim_binary: Path, device: str) -> None:
        super().__init__("oomwoo_bridge_integration_test")

        self.joint_states: list[JointState] = []
        self.odom: list[Odometry] = []
        self.battery: list[BatteryState] = []
        self.cliff: list[int] = []
        self.bumper: list[int] = []

        self.create_subscription(JointState, "/joint_states", self.joint_states.append, 10)
        self.create_subscription(Odometry, "/odom", self.odom.append, 10)
        self.create_subscription(BatteryState, "/battery_state", self.battery.append, 10)
        self.create_subscription(UInt8, "/oomwoo/io/cliff", lambda m: self.cliff.append(m.data), 10)
        self.create_subscription(UInt8, "/oomwoo/io/bumper", lambda m: self.bumper.append(m.data), 10)

        self._cmd_vel = self.create_publisher(Twist, "/cmd_vel", 10)
        self._change_state = self.create_client(ChangeState, f"{BRIDGE_NODE}/change_state")
        self._clear_faults = self.create_client(Trigger, "/oomwoo/io/clear_faults")

        if Path(device).is_symlink() or Path(device).exists():
            Path(device).unlink()

        self._sim = subprocess.Popen(
            [str(sim_binary), "--link", device, "--period", "0.02"],
            stdin=subprocess.PIPE,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            text=True,
            bufsize=1,
        )
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            if Path(device).is_symlink() and Path(os.readlink(device)).exists():
                break
            if self._sim.poll() is not None:
                raise RuntimeError(f"ow_sim_mcu exited early (rc={self._sim.returncode})")
            time.sleep(0.02)
        else:
            raise RuntimeError(f"{device} never appeared")

        self._bridge = subprocess.Popen(
            [
                "ros2",
                "run",
                "oomwoo_mcu_bridge",
                "bridge_node",
                "--ros-args",
                "-p",
                f"device:={device}",
            ],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )

    # -- plumbing ----------------------------------------------------------

    def spin(self, seconds: float) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def drive(self, linear_m_s: float, seconds: float) -> None:
        """Publish /cmd_vel at 20 Hz, like a real controller would."""
        end = time.monotonic() + seconds
        msg = Twist()
        msg.linear.x = linear_m_s
        while time.monotonic() < end:
            self._cmd_vel.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.05)

    def inject(self, command: str) -> None:
        self._sim.stdin.write(command + "\n")
        self._sim.stdin.flush()

    def transition(self, transition_id: int, label: str) -> None:
        if not self._change_state.wait_for_service(timeout_sec=15.0):
            raise RuntimeError(f"{BRIDGE_NODE}/change_state never appeared")
        request = ChangeState.Request()
        request.transition.id = transition_id
        future = self._change_state.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=15.0)
        if future.result() is None or not future.result().success:
            raise RuntimeError(f"{label} transition failed")

    def clear_faults(self) -> None:
        if not self._clear_faults.wait_for_service(timeout_sec=10.0):
            raise RuntimeError("/oomwoo/io/clear_faults never appeared")
        future = self._clear_faults.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
        result = future.result()
        if result is None or not result.success:
            raise RuntimeError(f"clear_faults failed: {result}")

    def wheel_position(self) -> float:
        assert self.joint_states, "no /joint_states received"
        return self.joint_states[-1].position[0]

    def reset(self) -> None:
        self.joint_states.clear()
        self.odom.clear()
        self.battery.clear()
        self.cliff.clear()
        self.bumper.clear()

    def close(self) -> None:
        for proc in (self._bridge, self._sim):
            if proc.poll() is None:
                proc.terminate()
                try:
                    proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    proc.kill()

    def kill_bridge(self) -> None:
        if self._bridge.poll() is None:
            self._bridge.kill()
            self._bridge.wait(timeout=5)


# ---------------------------------------------------------------------------
# Cases
# ---------------------------------------------------------------------------


def test_lifecycle_and_telemetry(h: Harness) -> None:
    h.transition(Transition.TRANSITION_CONFIGURE, "configure")
    h.spin(1.0)
    assert h.joint_states, "no /joint_states after configure (telemetry should flow while inactive)"
    assert h.battery, "no /battery_state after configure"
    assert h.battery[-1].voltage > 10.0, f"implausible battery voltage {h.battery[-1].voltage}"

    h.transition(Transition.TRANSITION_ACTIVATE, "activate")
    h.spin(0.5)
    print(f"  configure+activate ok; {len(h.joint_states)} /joint_states, {len(h.odom)} /odom")


def test_cmd_vel_moves_the_robot(h: Harness) -> None:
    h.reset()
    h.spin(0.3)
    before = h.wheel_position()
    h.drive(0.2, 1.0)  # 0.2 m/s = 200 mm/s
    h.spin(0.2)
    after = h.wheel_position()
    assert after > before, f"wheels did not turn under /cmd_vel ({before} -> {after})"
    assert h.odom, "no /odom published"
    assert h.odom[-1].pose.pose.position.x > 0.0, "odometry did not advance"
    print(f"  /cmd_vel moved the wheels {before:.3f} -> {after:.3f} rad, odom x={h.odom[-1].pose.pose.position.x:.3f} m")


def test_cliff_latches_and_blocks_motion(h: Harness) -> None:
    h.inject("cliff left on")
    h.spin(0.5)
    assert any(v & 0x1 for v in h.cliff), f"/oomwoo/io/cliff never reported a cliff (saw {set(h.cliff)})"

    # The sensor going quiet must NOT release it, and /cmd_vel must not
    # override it -- both are the safety policy, enforced on the MCU.
    h.inject("cliff left off")
    h.reset()
    h.drive(0.2, 0.8)
    h.spin(0.2)
    positions = [js.position[0] for js in h.joint_states]
    assert positions, "no /joint_states while the cliff was latched"
    assert max(positions) - min(positions) < 1e-6, f"wheels moved while a cliff was latched: {positions[:5]}"
    print("  cliff latched; /cmd_vel could not override it and the sensor clearing did not release it")


def test_clear_faults_service_releases_the_latch(h: Harness) -> None:
    h.clear_faults()
    h.reset()
    h.drive(0.2, 1.0)
    h.spin(0.2)
    positions = [js.position[0] for js in h.joint_states]
    assert positions, "no /joint_states after clearing faults"
    assert max(positions) - min(positions) > 1e-6, "wheels did not resume after /oomwoo/io/clear_faults"
    print("  /oomwoo/io/clear_faults released the latch and motion resumed")


def test_deactivate_stops_the_robot(h: Harness) -> None:
    """The CPU watchdog: no heartbeat is all it takes.

    Deactivating stops the heartbeat. Nothing then asks the MCU to stop -- it
    decides on its own, after its heartbeat timeout, and the robot is stopped by
    the time anyone in ROS 2 could have noticed. The bridge keeps *reading* the
    link while inactive, which is how this is observable at all.
    """
    h.reset()
    h.drive(0.2, 0.5)
    h.transition(Transition.TRANSITION_DEACTIVATE, "deactivate")
    h.spin(0.5)  # well past the 150 ms heartbeat timeout

    h.reset()
    h.spin(0.6)
    positions = [js.position[0] for js in h.joint_states]
    assert positions, "no /joint_states after deactivate (the bridge should still be reading)"
    assert max(positions) - min(positions) < 1e-6, f"wheels still turning after the heartbeat stopped: {positions[:5]}"
    print("  heartbeat stopped on deactivate and the MCU stopped the wheels by itself")


CASES = [
    test_lifecycle_and_telemetry,
    test_cmd_vel_moves_the_robot,
    test_cliff_latches_and_blocks_motion,
    test_clear_faults_service_releases_the_latch,
    test_deactivate_stops_the_robot,
]


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sim-binary", default=os.environ.get("OW_SIM_MCU", "/tmp/ow_sim_mcu"))
    parser.add_argument("--device", default="/tmp/oomwoo-mcu-serial-itest")
    args = parser.parse_args()

    sim_binary = Path(args.sim_binary).resolve()
    if not sim_binary.exists():
        print(f"ow_sim_mcu not found at {sim_binary}", file=sys.stderr)
        print("Build it in the firmware repo: pio run -e native_sim", file=sys.stderr)
        return 2

    # One harness for all cases, in order: the cases are a narrative (bring up,
    # drive, fault, clear, watchdog) and each depends on the state the previous
    # one left behind. Restarting the MCU between them would reset the latches
    # this is meant to be testing.
    rclpy.init()
    harness = Harness(sim_binary, args.device)
    failures = 0
    try:
        for case in CASES:
            print(f"{case.__name__} ...")
            try:
                case(harness)
                print(f"  PASS {case.__name__}")
            except AssertionError as exc:
                failures += 1
                print(f"  FAIL {case.__name__}: {exc}", file=sys.stderr)
            except Exception as exc:  # noqa: BLE001
                failures += 1
                print(f"  ERROR {case.__name__}: {type(exc).__name__}: {exc}", file=sys.stderr)
    finally:
        harness.close()
        harness.destroy_node()
        rclpy.shutdown()

    print(f"\n{len(CASES) - failures}/{len(CASES)} passed")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
