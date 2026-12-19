import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_ws_src = os.path.expanduser("~/Desktop/robot_arm_dev/rm_screw_ws/src")
    return LaunchDescription(
        [
            DeclareLaunchArgument("host", default_value="0.0.0.0"),
            DeclareLaunchArgument("port", default_value="8088"),
            DeclareLaunchArgument("workspace_src_dir", default_value=default_ws_src),
            DeclareLaunchArgument(
                "trajectories_root",
                default_value=os.path.expanduser("~/Desktop/robot_arm/trajectories_recording"),
            ),
            DeclareLaunchArgument(
                "recordings_root",
                default_value=os.path.expanduser("~/Desktop/robot_arm/data_recording"),
            ),
            DeclareLaunchArgument("robot_ip", default_value="192.168.1.18"),
            DeclareLaunchArgument("robot_port", default_value="8080"),
            Node(
                package="rm_debug_ui",
                executable="debug_ui_node",
                name="rm_debug_ui_node",
                output="screen",
                parameters=[
                    {
                        "host": LaunchConfiguration("host"),
                        "port": LaunchConfiguration("port"),
                        "workspace_src_dir": LaunchConfiguration("workspace_src_dir"),
                        "trajectories_root": LaunchConfiguration("trajectories_root"),
                        "recordings_root": LaunchConfiguration("recordings_root"),
                        "robot_ip": LaunchConfiguration("robot_ip"),
                        "robot_port": LaunchConfiguration("robot_port"),
                    }
                ],
            ),
        ]
    )
