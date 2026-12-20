import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _default_repo_root() -> str:
    env_root = os.environ.get("RM_REPO_ROOT", "").strip()
    if env_root and os.path.isdir(os.path.expanduser(env_root)):
        return os.path.expanduser(env_root)
    try:
        from ament_index_python.packages import get_package_share_directory

        share_dir = Path(get_package_share_directory("rm_debug_ui")).resolve()
        for parent in share_dir.parents:
            if (parent / "rm_screw_ws").is_dir():
                return str(parent)
        if len(share_dir.parents) >= 5:
            cand = share_dir.parents[4]
            if cand.is_dir():
                return str(cand)
    except Exception:
        pass
    dev_root = os.path.expanduser("~/Desktop/robot_arm_dev")
    if os.path.isdir(dev_root):
        return dev_root
    return os.path.expanduser("~/Desktop/robot_arm")


def generate_launch_description():
    repo_root = _default_repo_root()
    default_ws_src = os.path.join(repo_root, "rm_screw_ws", "src")
    default_traj_root = os.path.join(repo_root, "trajectories_recording")
    default_rec_root = os.path.join(repo_root, "data_recording")
    return LaunchDescription(
        [
            DeclareLaunchArgument("host", default_value="0.0.0.0"),
            DeclareLaunchArgument("port", default_value="8088"),
            DeclareLaunchArgument("workspace_src_dir", default_value=default_ws_src),
            DeclareLaunchArgument("trajectories_root", default_value=default_traj_root),
            DeclareLaunchArgument("recordings_root", default_value=default_rec_root),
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
