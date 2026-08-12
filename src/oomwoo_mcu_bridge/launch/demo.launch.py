"""Bring up the whole CPU<->MCU loop on one machine, with no hardware.

Starts ``ow_sim_mcu`` (the firmware's safety core speaking the real binary
contract over a pseudo-terminal), then starts ``oomwoo_mcu_bridge`` and walks
it through configure -> activate so the heartbeat begins and telemetry flows.

    ros2 launch oomwoo_mcu_bridge demo.launch.py sim_binary:=/path/to/ow_sim_mcu

Then, in other terminals::

    ros2 topic echo /oomwoo/io/cliff
    ros2 run teleop_twist_keyboard teleop_twist_keyboard
    ros2 service call /oomwoo/io/clear_faults std_srvs/srv/Trigger

Inject a fault by typing ``cliff left on`` into the simulator's stdin (run it
by hand for that -- launch does not forward stdin to a managed process), or run
``sim/demo_walkthrough.py`` in the firmware repo, which scripts the whole
sequence unattended.
"""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    RegisterEventHandler,
    TimerAction,
)
from launch.event_handlers import OnProcessStart
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition


def generate_launch_description() -> LaunchDescription:
    device = LaunchConfiguration("device")
    sim_binary = LaunchConfiguration("sim_binary")

    declare_device = DeclareLaunchArgument(
        "device",
        default_value="/tmp/oomwoo-mcu-serial",
        description="Serial device (or pty symlink) the bridge opens.",
    )
    declare_sim = DeclareLaunchArgument(
        "sim_binary",
        default_value="/tmp/ow_sim_mcu",
        description="Path to the ow_sim_mcu binary built by `pio run -e native_sim`.",
    )

    simulator = ExecuteProcess(
        cmd=[sim_binary, "--link", device, "--period", "0.02"],
        name="ow_sim_mcu",
        output="screen",
    )

    bridge = LifecycleNode(
        package="oomwoo_mcu_bridge",
        executable="bridge_node",
        name="oomwoo_mcu_bridge",
        namespace="",
        output="screen",
        parameters=[{"device": device}],
    )

    # Configure only once the simulator is up, so the pty symlink exists before
    # on_configure() tries to open it. Without this ordering the bridge's
    # configure transition legitimately fails on a missing device.
    #
    # The TimerAction is load-bearing, not padding. A ChangeState event is
    # delivered to whichever matching lifecycle node exists *at that moment*; it
    # is not queued for one that has not finished starting. The simulator is a
    # plain process and comes up in milliseconds, while the bridge is a Python
    # node that has to import rclpy and register its services, so emitting on
    # the simulator's start alone is a race — it wins often enough to look fine
    # and lose often enough to leave the node sitting in `unconfigured`. Two
    # seconds is far more than the observed gap and costs nothing in a demo.
    configure_after_sim = RegisterEventHandler(
        OnProcessStart(
            target_action=simulator,
            on_start=[
                TimerAction(
                    period=2.0,
                    actions=[
                        EmitEvent(
                            event=ChangeState(
                                lifecycle_node_matcher=matches_action(bridge),
                                transition_id=Transition.TRANSITION_CONFIGURE,
                            )
                        )
                    ],
                )
            ],
        )
    )

    activate_after_configure = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=bridge,
            goal_state="inactive",
            entities=[
                EmitEvent(
                    event=ChangeState(
                        lifecycle_node_matcher=matches_action(bridge),
                        transition_id=Transition.TRANSITION_ACTIVATE,
                    )
                )
            ],
        )
    )

    return LaunchDescription(
        [
            declare_device,
            declare_sim,
            simulator,
            bridge,
            configure_after_sim,
            activate_after_configure,
        ]
    )
