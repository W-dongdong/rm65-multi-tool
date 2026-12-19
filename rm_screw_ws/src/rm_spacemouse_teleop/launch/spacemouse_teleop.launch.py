import os
import subprocess

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

_SPNAV_SOCKETS = ("/run/spnav.sock", "/var/run/spnav.sock")


def _spacenavd_active() -> bool:
    """Return True if spacenavd is reachable through its socket or systemd."""
    if any(os.path.exists(path) for path in _SPNAV_SOCKETS):
        return True
    try:
        result = subprocess.run(
            ["systemctl", "is-active", "--quiet", "spacenavd"],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            timeout=3.0,
        )
    except (OSError, subprocess.TimeoutExpired):
        return False
    return result.returncode == 0


def _ensure_spacenavd(context):
    """Start the spacenavd daemon before ROS nodes if it is not running.

    spacenavd must read /dev/input/event* as root. This launch therefore uses
    the existing systemd unit: `systemctl start spacenavd` when running as
    root, otherwise non-interactive `sudo -n systemctl start spacenavd`.
    A normal user needs the one-time NOPASSWD rule documented in the package
    README (or can start the service manually before launching).
    """
    if LaunchConfiguration("enable_spacenavd").perform(context).strip().lower() not in (
        "true",
        "1",
        "yes",
        "on",
    ):
        return []

    if _spacenavd_active():
        return []

    if os.geteuid() == 0:
        attempts = [["systemctl", "start", "spacenavd"]]
    else:
        attempts = [["sudo", "-n", "systemctl", "start", "spacenavd"]]

    failures = []
    for command in attempts:
        try:
            result = subprocess.run(
                command,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
                timeout=6.0,
            )
        except FileNotFoundError:
            failures.append(f"{command[0]}: 未找到命令")
            continue
        except subprocess.TimeoutExpired:
            failures.append(f"{' '.join(command)}: 超时")
            continue
        if result.returncode == 0 and _spacenavd_active():
            return [LogInfo(msg="[spacemouse_teleop] 已自动启动 spacenavd")]
        detail = (result.stderr or result.stdout or f"exit code {result.returncode}").strip()
        failures.append(f"{' '.join(command)}: {detail}")

    raise RuntimeError(
        "spacenavd 未运行且自动启动失败。请执行 `sudo systemctl start spacenavd`，"
        "或按 rm_spacemouse_teleop/README.md 配置免密启动；"
        "如果已手动启动仍报错，请检查 /run/spnav.sock；"
        "也可传入 enable_spacenavd:=false 跳过自动检查。"
        f" 失败原因: {'; '.join(failures)}"
    )


def generate_launch_description():
    pkg_share = get_package_share_directory("rm_spacemouse_teleop")
    default_cfg = os.path.join(pkg_share, "config", "spacemouse_teleop.yaml")

    return LaunchDescription(
        [
            DeclareLaunchArgument("enable_spacenavd", default_value="true"),
            DeclareLaunchArgument("enable_spacenav", default_value="true"),
            DeclareLaunchArgument("backend_mode", default_value="movej_canfd"),
            DeclareLaunchArgument("control_frame", default_value="base"),
            DeclareLaunchArgument("speed_scale", default_value="1.0"),
            DeclareLaunchArgument("min_z_m", default_value="0.02"),
            OpaqueFunction(function=_ensure_spacenavd),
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
