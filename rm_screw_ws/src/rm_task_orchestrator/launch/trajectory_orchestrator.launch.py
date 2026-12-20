import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _resolve_repo_root(pkg_share: str) -> str:
    env_root = os.environ.get("RM_REPO_ROOT", "").strip()
    if env_root:
        expanded = os.path.expanduser(env_root)
        if os.path.isdir(expanded):
            return expanded
    p = os.path.abspath(pkg_share)
    for _ in range(6):
        if os.path.basename(p) == "rm_screw_ws":
            parent = os.path.dirname(p)
            if os.path.isdir(parent):
                return parent
            break
        nxt = os.path.dirname(p)
        if nxt == p:
            break
        p = nxt
    dev_path = os.path.expanduser("~/Desktop/robot_arm_dev")
    if os.path.isdir(dev_path):
        return dev_path
    return os.path.expanduser("~/Desktop/robot_arm")


def _launch_orchestrator_node(context):
    pkg_share = get_package_share_directory("rm_task_orchestrator")
    default_cfg = os.path.join(pkg_share, "config", "trajectory_orchestrator.yaml")

    overrides = {}
    out_dir = LaunchConfiguration("output_root_dir").perform(context).strip()
    if out_dir:
        overrides["output_root_dir"] = out_dir
    else:
        overrides["output_root_dir"] = os.path.join(
            _resolve_repo_root(pkg_share), "trajectories_recording"
        )

    rate_str = LaunchConfiguration("control_rate_hz").perform(context).strip()
    if rate_str:
        overrides["control_rate_hz"] = float(rate_str)

    params = [default_cfg]
    if overrides:
        params.append(overrides)

    return [
        Node(
            package="rm_task_orchestrator",
            executable="trajectory_recorder_replayer_node",
            name="trajectory_recorder_replayer_node",
            output="screen",
            parameters=params,
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("output_root_dir", default_value=""),
            DeclareLaunchArgument("control_rate_hz", default_value=""),
            OpaqueFunction(function=_launch_orchestrator_node),
        ]
    )
