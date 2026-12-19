import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("rm_task_orchestrator")
    default_cfg = os.path.join(pkg_share, "config", "trajectory_orchestrator.yaml")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "output_root_dir",
                default_value="~/Desktop/robot_arm_dev/trajectories_recording",
            ),
            DeclareLaunchArgument("control_rate_hz", default_value="50.0"),
            Node(
                package="rm_task_orchestrator",
                executable="trajectory_recorder_replayer_node",
                name="trajectory_recorder_replayer_node",
                output="screen",
                parameters=[
                    default_cfg,
                    {
                        "output_root_dir": LaunchConfiguration("output_root_dir"),
                        "control_rate_hz": LaunchConfiguration("control_rate_hz"),
                    },
                ],
            ),
        ]
    )
