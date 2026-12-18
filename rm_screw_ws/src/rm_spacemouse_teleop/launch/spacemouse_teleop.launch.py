import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("rm_spacemouse_teleop")
    default_cfg = os.path.join(pkg_share, "config", "spacemouse_teleop.yaml")

    return LaunchDescription(
        [
            DeclareLaunchArgument("enable_spacenav", default_value="true"),
            DeclareLaunchArgument("backend_mode", default_value="movej_canfd"),
            DeclareLaunchArgument("control_frame", default_value="base"),
            DeclareLaunchArgument("speed_scale", default_value="1.0"),
            DeclareLaunchArgument("min_z_m", default_value="0.02"),
            Node(
                package="spacenav",
                executable="spacenav_node",
                name="spacenav_node",
                output="screen",
                condition=IfCondition(LaunchConfiguration("enable_spacenav")),
            ),
            Node(
                package="rm_spacemouse_teleop",
                executable="spacemouse_teleop_node",
                name="spacemouse_teleop_node",
                output="screen",
                parameters=[
                    default_cfg,
                    {
                        "backend_mode": LaunchConfiguration("backend_mode"),
                        "control_frame": LaunchConfiguration("control_frame"),
                        "speed_scale": LaunchConfiguration("speed_scale"),
                        "min_z_m": LaunchConfiguration("min_z_m"),
                    },
                ],
            ),
        ]
    )
