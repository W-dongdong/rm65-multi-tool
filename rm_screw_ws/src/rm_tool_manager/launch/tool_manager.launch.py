import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("rm_tool_manager")
    default_cfg = os.path.join(pkg_share, "config", "tools_modbus.yaml")

    return LaunchDescription(
        [
            DeclareLaunchArgument("config_file", default_value=default_cfg),
            DeclareLaunchArgument("transport_mode", default_value="mock"),
            DeclareLaunchArgument("serial_port", default_value="/dev/ttyUSB0"),
            DeclareLaunchArgument("controller_type", default_value="-1"),
            DeclareLaunchArgument("heartbeat_hz", default_value="8.0"),
            Node(
                package="rm_tool_manager",
                executable="tool_manager_node",
                name="tool_manager_node",
                output="screen",
                parameters=[
                    {
                        "config_file": LaunchConfiguration("config_file"),
                        "transport_mode": LaunchConfiguration("transport_mode"),
                        "serial_port": LaunchConfiguration("serial_port"),
                        "controller_type": LaunchConfiguration("controller_type"),
                        "heartbeat_hz": LaunchConfiguration("heartbeat_hz"),
                    }
                ],
            ),
        ]
    )
