import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _build_camera_actions(context):
    realsense_share = get_package_share_directory("realsense2_camera")
    rs_launch_path = os.path.join(realsense_share, "launch", "rs_launch.py")

    enable_depth = LaunchConfiguration("enable_depth").perform(context).lower()
    enable_wrist = LaunchConfiguration("enable_cam_wrist").perform(context).lower() == "true"
    enable_overhead = LaunchConfiguration("enable_cam_overhead").perform(context).lower() == "true"
    wrist_serial = LaunchConfiguration("cam_wrist_serial").perform(context).strip()
    overhead_serial = LaunchConfiguration("cam_overhead_serial").perform(context).strip()
    color_profile = LaunchConfiguration("color_profile").perform(context).strip()
    depth_profile = LaunchConfiguration("depth_profile").perform(context).strip()

    cameras = []
    if enable_wrist:
        cameras.append(("cam_wrist", wrist_serial))
    if enable_overhead:
        cameras.append(("cam_overhead", overhead_serial))

    actions = []
    for name, serial_no in cameras:
        args = {
            "camera_namespace": "",
            "camera_name": name,
            "enable_color": "true",
            "rgb_camera.color_profile": color_profile,
            "enable_depth": enable_depth,
            "depth_module.depth_profile": depth_profile,
            "align_depth.enable": enable_depth,
            "pointcloud.enable": "false",
            "enable_infra": "false",
            "enable_infra1": "false",
            "enable_infra2": "false",
        }
        if serial_no:
            args["serial_no"] = f"'{serial_no}'" if not serial_no.startswith("'") else serial_no

        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(rs_launch_path),
                launch_arguments=args.items(),
            )
        )
    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("enable_depth", default_value="false"),
            DeclareLaunchArgument("enable_cam_wrist", default_value="true"),
            DeclareLaunchArgument("enable_cam_overhead", default_value="true"),
            DeclareLaunchArgument("cam_wrist_serial", default_value=""),
            DeclareLaunchArgument("cam_overhead_serial", default_value=""),
            DeclareLaunchArgument("color_profile", default_value="640,480,30"),
            DeclareLaunchArgument("depth_profile", default_value="640,480,30"),
            OpaqueFunction(function=_build_camera_actions),
        ]
    )
