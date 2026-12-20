import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from rm_data_recorder.paths import resolve_default_output_root_dir


def _build_launch_actions(context):
    pkg_share = get_package_share_directory("rm_data_recorder")
    default_driver_cfg = os.path.join(pkg_share, "config", "rm_65_driver_config.yaml")
    default_recorder_cfg = os.path.join(pkg_share, "config", "recorder_config.yaml")
    default_gravity_cfg = os.path.join(pkg_share, "config", "gravity_comp_params.yaml")

    recorder_mode = LaunchConfiguration("recorder_mode").perform(context).strip().lower()
    if recorder_mode not in ("folder", "mcap"):
        raise ValueError(f"recorder_mode must be 'folder' or 'mcap', got '{recorder_mode}'")

    enable_driver = LaunchConfiguration("enable_driver").perform(context).lower() == "true"
    udp_cycle_ms = int(LaunchConfiguration("udp_cycle_ms").perform(context))
    if udp_cycle_ms <= 0 or udp_cycle_ms % 5 != 0:
        raise ValueError(f"udp_cycle_ms must be a positive multiple of 5, got {udp_cycle_ms}")

    robot_record_rate_hz = float(LaunchConfiguration("robot_record_rate_hz").perform(context))
    partial_frame_timeout_ms = float(
        LaunchConfiguration("partial_frame_timeout_ms").perform(context)
    )
    max_frame_span_ms = float(LaunchConfiguration("max_frame_span_ms").perform(context))
    max_period_jitter_ratio = float(
        LaunchConfiguration("max_period_jitter_ratio").perform(context)
    )
    min_period_jitter_ms = float(
        LaunchConfiguration("min_period_jitter_ms").perform(context)
    )
    max_sample_error_ms = float(LaunchConfiguration("max_sample_error_ms").perform(context))

    enable_cameras = LaunchConfiguration("enable_cameras").perform(context).lower() == "true"
    rec_cam_arg = LaunchConfiguration("record_cameras").perform(context).strip().lower()
    record_cameras = enable_cameras if rec_cam_arg == "" else (rec_cam_arg == "true")
    enable_cam_wrist = record_cameras and (
        LaunchConfiguration("enable_cam_wrist").perform(context).lower() == "true"
    )
    enable_cam_overhead = record_cameras and (
        LaunchConfiguration("enable_cam_overhead").perform(context).lower() == "true"
    )
    cam_wrist_serial = LaunchConfiguration("cam_wrist_serial").perform(context).strip()
    cam_overhead_serial = LaunchConfiguration("cam_overhead_serial").perform(context).strip()

    enable_depth = LaunchConfiguration("enable_depth").perform(context).lower() == "true"
    auto_start = LaunchConfiguration("auto_start").perform(context).lower() == "true"
    auto_session_name = LaunchConfiguration("auto_session_name").perform(context)
    mcap_preset_profile = LaunchConfiguration("mcap_preset_profile").perform(context)
    max_bag_size_mb = int(LaunchConfiguration("max_bag_size_mb").perform(context))
    jpeg_quality = int(LaunchConfiguration("jpeg_quality").perform(context))
    png_compression = int(LaunchConfiguration("png_compression").perform(context))
    enable_aggregator = LaunchConfiguration("enable_aggregator").perform(context).lower() == "true"
    tool_profile = LaunchConfiguration("tool_profile").perform(context)
    output_root_dir = resolve_default_output_root_dir(
        LaunchConfiguration("output_root_dir").perform(context)
    )
    gravity_params_file = LaunchConfiguration("gravity_params_file").perform(context).strip()
    if not gravity_params_file:
        gravity_params_file = default_gravity_cfg

    driver_config_file = LaunchConfiguration("driver_config_file").perform(context).strip()
    if not driver_config_file:
        driver_config_file = default_driver_cfg

    actions = []

    if enable_driver:
        actions.append(
            Node(
                package="rm_driver",
                executable="rm_driver",
                name="rm_driver",
                output="screen",
                parameters=[driver_config_file, {"udp_cycle": udp_cycle_ms}],
            )
        )

    actions.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg_share, "launch", "cameras.launch.py")),
            condition=IfCondition(LaunchConfiguration("enable_cameras")),
            launch_arguments={
                "enable_depth": "true" if enable_depth else "false",
                "enable_cam_wrist": LaunchConfiguration("enable_cam_wrist"),
                "enable_cam_overhead": LaunchConfiguration("enable_cam_overhead"),
                "cam_wrist_serial": LaunchConfiguration("cam_wrist_serial"),
                "cam_overhead_serial": LaunchConfiguration("cam_overhead_serial"),
                "color_profile": LaunchConfiguration("color_profile"),
                "depth_profile": LaunchConfiguration("depth_profile"),
            }.items(),
        )
    )

    if recorder_mode == "mcap" or enable_aggregator:
        actions.append(
            Node(
                package="rm_data_recorder",
                executable="robot_state_aggregator_node",
                name="robot_state_aggregator_node",
                output="screen",
                parameters=[
                    {
                        "expected_driver_period_ms": float(udp_cycle_ms),
                        "robot_record_rate_hz": robot_record_rate_hz,
                        "partial_frame_timeout_ms": partial_frame_timeout_ms,
                        "max_frame_span_ms": max_frame_span_ms,
                        "max_period_jitter_ratio": max_period_jitter_ratio,
                        "min_period_jitter_ms": min_period_jitter_ms,
                        "max_sample_error_ms": max_sample_error_ms,
                        "gravity_params_file": gravity_params_file,
                        "tool_profile": tool_profile,
                    }
                ],
            )
        )

    if recorder_mode == "folder":
        actions.append(
            Node(
                package="rm_data_recorder",
                executable="folder_recorder_node",
                name="folder_recorder_node",
                output="screen",
                parameters=[
                    default_recorder_cfg,
                    {
                        "output_root_dir": output_root_dir,
                        "enable_depth": enable_depth,
                        "auto_start": auto_start,
                        "auto_session_name": auto_session_name,
                        "jpeg_quality": jpeg_quality,
                        "png_compression": png_compression,
                        "tool_profile": tool_profile,
                        "gravity_params_file": gravity_params_file,
                        "camera_names": ["cam_wrist", "cam_overhead"],
                        "camera_enabled": [enable_cam_wrist, enable_cam_overhead],
                        "camera_serials": [cam_wrist_serial, cam_overhead_serial],
                    },
                ],
            )
        )
    else:
        actions.append(
            Node(
                package="rm_data_recorder",
                executable="bag_recorder_node.py",
                name="bag_recorder_node",
                output="screen",
                parameters=[
                    default_recorder_cfg,
                    {
                        "output_root_dir": output_root_dir,
                        "enable_depth": enable_depth,
                        "auto_start": auto_start,
                        "auto_session_name": auto_session_name,
                        "mcap_preset_profile": mcap_preset_profile,
                        "max_bag_size_mb": max_bag_size_mb,
                        "tool_profile": tool_profile,
                        "camera_names": ["cam_wrist", "cam_overhead"],
                        "camera_enabled": [enable_cam_wrist, enable_cam_overhead],
                        "camera_serials": [cam_wrist_serial, cam_overhead_serial],
                    },
                ],
            )
        )

    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("recorder_mode", default_value="folder"),
            DeclareLaunchArgument("enable_aggregator", default_value="false"),
            DeclareLaunchArgument("enable_driver", default_value="false"),
            DeclareLaunchArgument("driver_config_file", default_value=""),
            DeclareLaunchArgument("udp_cycle_ms", default_value="5"),
            DeclareLaunchArgument("robot_record_rate_hz", default_value="0.0"),
            DeclareLaunchArgument("partial_frame_timeout_ms", default_value="15.0"),
            DeclareLaunchArgument("max_frame_span_ms", default_value="2.0"),
            DeclareLaunchArgument("max_period_jitter_ratio", default_value="0.20"),
            DeclareLaunchArgument("min_period_jitter_ms", default_value="2.0"),
            DeclareLaunchArgument("max_sample_error_ms", default_value="1.5"),
            DeclareLaunchArgument("enable_cameras", default_value="false"),
            DeclareLaunchArgument("record_cameras", default_value=""),
            DeclareLaunchArgument("enable_depth", default_value="false"),
            DeclareLaunchArgument("enable_cam_wrist", default_value="true"),
            DeclareLaunchArgument("enable_cam_overhead", default_value="true"),
            DeclareLaunchArgument("cam_wrist_serial", default_value=""),
            DeclareLaunchArgument("cam_overhead_serial", default_value=""),
            DeclareLaunchArgument("color_profile", default_value="640,480,30"),
            DeclareLaunchArgument("depth_profile", default_value="640,480,30"),
            DeclareLaunchArgument("gravity_params_file", default_value=""),
            DeclareLaunchArgument("tool_profile", default_value="uncalibrated"),
            DeclareLaunchArgument("auto_start", default_value="false"),
            DeclareLaunchArgument("auto_session_name", default_value=""),
            DeclareLaunchArgument("jpeg_quality", default_value="95"),
            DeclareLaunchArgument("png_compression", default_value="1"),
            DeclareLaunchArgument("mcap_preset_profile", default_value="fastwrite"),
            DeclareLaunchArgument("max_bag_size_mb", default_value="1024"),
            DeclareLaunchArgument("output_root_dir", default_value=""),
            OpaqueFunction(function=_build_launch_actions),
        ]
    )
