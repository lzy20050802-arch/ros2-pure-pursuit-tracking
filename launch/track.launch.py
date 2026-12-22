"""Run one Gazebo trial, closing the loop through ROS 2 and ros_gz_bridge."""

from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch_ros.actions import Node

from launch import LaunchDescription


def start(context):
    args = context.launch_configurations
    share = Path(get_package_share_directory("drive_lab"))
    executable = Path(get_package_prefix("drive_lab")) / "lib/drive_lab/gz_trial"
    trace = Path(args["output"]).expanduser().resolve()
    trace.parent.mkdir(parents=True, exist_ok=True)
    params = {k: args[k] for k in ("shape", "method", "profile")}
    params.update({k: float(args[k]) for k in ("speed", "offset", "lookahead")})
    command = [str(executable), str(share / "worlds/drive.sdf"), str(trace), "--ros"]
    for key, value in params.items():
        command.extend(["--" + key, str(value)])
    if args["paced"] == "true":
        command.append("--paced")
    trial = ExecuteProcess(cmd=command, output="screen")
    nodes = [
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            output="screen",
            parameters=[{"config_file": str(share / "config/bridge.yaml")}],
        ),
        Node(
            package="drive_lab",
            executable="path_tracker",
            parameters=[params],
            output="screen",
        ),
    ]
    if args["rviz"] == "true":
        nodes.append(
            Node(
                package="rviz2",
                executable="rviz2",
                arguments=["-d", str(share / "config/paths.rviz")],
                parameters=[{"use_sim_time": True}],
            )
        )
    if args["bag"]:
        bag = Path(args["bag"]).expanduser().resolve()
        if bag.exists():
            raise FileExistsError(f"Choose a new bag directory: {bag}")
        nodes.append(
            ExecuteProcess(
                cmd=[
                    "ros2",
                    "bag",
                    "record",
                    "-o",
                    str(bag),
                    "-s",
                    "sqlite3",
                    "/cmd_vel",
                    "/tf",
                    "/odom",
                    "/ground_truth",
                    "/clock",
                    "/reference_path",
                    "/actual_path",
                    "/lookahead_point",
                ],
                output="screen",
            )
        )
    return nodes + [
        LogInfo(msg=f"Writing Gazebo trace to {trace}"),
        RegisterEventHandler(
            OnProcessExit(
                target_action=trial,
                on_exit=[
                    TimerAction(
                        period=1.0,
                        actions=[EmitEvent(event=Shutdown(reason="Trial exited"))],
                    )
                ],
            )
        ),
        TimerAction(period=4.0, actions=[trial]),
    ]


def generate_launch_description():
    defaults = {
        "shape": "sine",
        "method": "combined",
        "profile": "constant",
        "speed": "0.5",
        "offset": "0.1",
        "lookahead": "0.2",
        "output": "trial.csv",
        "bag": "",
        "rviz": "false",
        "paced": "true",
    }
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
        + [OpaqueFunction(function=start)]
    )
