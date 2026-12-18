"""Atomic YAML parameter persistence and session directory scanner."""

import os
from pathlib import Path
import shutil
import tempfile
from typing import Any, Dict, List
import yaml


def _atomic_yaml_write(path: Path, data: Dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp_name = tempfile.mkstemp(prefix=path.name + ".", suffix=".tmp", dir=str(path.parent))
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as fh:
            yaml.safe_dump(data, fh, allow_unicode=True, sort_keys=False)
            fh.flush()
            os.fsync(fh.fileno())
        os.replace(tmp_name, str(path))
    except Exception:
        if os.path.exists(tmp_name):
            os.unlink(tmp_name)
        raise


def _load_yaml_dict(path: Path) -> Dict[str, Any]:
    if not path.is_file():
        return {}
    with open(path, "r", encoding="utf-8") as fh:
        obj = yaml.safe_load(fh)
    return obj if isinstance(obj, dict) else {}


class YamlConfigStore:
    """Read/write workspace config YAMLs and scan recording/trajectory sessions."""

    def __init__(
        self,
        workspace_src_dir: str,
        trajectories_root: str = "~/Desktop/robot_arm/trajectories_recording",
        recordings_root: str = "~/Desktop/robot_arm/data_recording",
    ):
        self.ws_src = Path(os.path.expanduser(workspace_src_dir))
        self.trajectories_root = Path(os.path.expanduser(trajectories_root))
        self.recordings_root = Path(os.path.expanduser(recordings_root))

    @property
    def spacemouse_yaml(self) -> Path:
        return self.ws_src / "rm_spacemouse_teleop" / "config" / "spacemouse_teleop.yaml"

    @property
    def orchestrator_yaml(self) -> Path:
        return self.ws_src / "rm_task_orchestrator" / "config" / "trajectory_orchestrator.yaml"

    @property
    def tools_yaml(self) -> Path:
        return self.ws_src / "rm_tool_manager" / "config" / "tools_modbus.yaml"

    @property
    def gravity_yaml(self) -> Path:
        return self.ws_src / "rm_data_recorder" / "config" / "gravity_comp_params.yaml"

    def read_all_defaults(self) -> Dict[str, Any]:
        sm_raw = _load_yaml_dict(self.spacemouse_yaml)
        or_raw = _load_yaml_dict(self.orchestrator_yaml)
        tl_raw = _load_yaml_dict(self.tools_yaml)
        return {
            "spacemouse": sm_raw.get("spacemouse_teleop_node", {}).get("ros__parameters", {}),
            "orchestrator": or_raw.get("trajectory_recorder_replayer_node", {}).get("ros__parameters", {}),
            "tools": {
                "tcp_offsets_m": tl_raw.get("tcp_offsets_m", {}),
                "screwdriver_max_run_duration_s": (
                    tl_raw.get("screwdriver", {}).get("max_run_duration_s", 6.0)
                ),
            },
        }

    def save_params(self, group: str, updates: Dict[str, Any]) -> Dict[str, Any]:
        if not isinstance(updates, dict) or not updates:
            return {"ok": False, "message": "未提供需要保存的参数"}

        if group == "orchestrator":
            path = self.orchestrator_yaml
            root = _load_yaml_dict(path)
            root.setdefault("trajectory_recorder_replayer_node", {})
            params = root["trajectory_recorder_replayer_node"].setdefault("ros__parameters", {})
            allowed = {
                "min_safe_z_m",
                "safe_arch_z_m",
                "enable_safety_height_guard",
                "enable_auto_arch_replan",
                "tool_profile",
                "tcp_offset_xyz",
                "max_linear_vel_m_s",
            }
            written = {}
            for k, v in updates.items():
                if k in allowed:
                    params[k] = v
                    written[k] = v
            if not written:
                return {"ok": False, "message": "无有效轨迹规划参数可保存"}
            _atomic_yaml_write(path, root)
            return {"ok": True, "path": str(path), "written": written, "message": f"已写回 {path.name}"}

        if group == "spacemouse":
            path = self.spacemouse_yaml
            root = _load_yaml_dict(path)
            root.setdefault("spacemouse_teleop_node", {})
            params = root["spacemouse_teleop_node"].setdefault("ros__parameters", {})
            allowed = {
                "speed_scale",
                "max_linear_vel_m_s",
                "max_angular_vel_rad_s",
                "deadzone",
                "curve_exponent",
                "alpha_up",
                "alpha_down",
                "min_z_m",
                "control_frame",
                "require_deadman",
                "watchdog_timeout_ms",
                "axis_signs",
                "tcp_offset_xyz",
            }
            written = {}
            for k, v in updates.items():
                if k in allowed:
                    params[k] = v
                    written[k] = v
            if not written:
                return {"ok": False, "message": "无有效 SpaceMouse 参数可保存"}
            _atomic_yaml_write(path, root)
            return {"ok": True, "path": str(path), "written": written, "message": f"已写回 {path.name}"}

        if group == "tools":
            path = self.tools_yaml
            root = _load_yaml_dict(path)
            written = {}
            if "tcp_offsets_m" in updates and isinstance(updates["tcp_offsets_m"], dict):
                tcp_map = root.setdefault("tcp_offsets_m", {})
                for profile, vec in updates["tcp_offsets_m"].items():
                    if isinstance(vec, list) and len(vec) == 3:
                        tcp_map[str(profile)] = [float(vec[0]), float(vec[1]), float(vec[2])]
                        written[f"tcp_offsets_m.{profile}"] = tcp_map[str(profile)]
            if "screwdriver_max_run_duration_s" in updates:
                sd = root.setdefault("screwdriver", {})
                sd["max_run_duration_s"] = float(updates["screwdriver_max_run_duration_s"])
                written["screwdriver.max_run_duration_s"] = sd["max_run_duration_s"]
            if not written:
                return {"ok": False, "message": "无有效工具配置参数可保存"}
            _atomic_yaml_write(path, root)
            return {"ok": True, "path": str(path), "written": written, "message": f"已写回 {path.name}"}

        return {"ok": False, "message": f"未知参数分组: {group}"}

    def read_gravity_profiles(self) -> List[Dict[str, Any]]:
        raw = _load_yaml_dict(self.gravity_yaml)
        profiles = raw.get("profiles", {})
        result = []
        for name in ("empty_quicklink", "suction_evs01", "gripper_90d", "screwdriver"):
            p = profiles.get(name, {}) if isinstance(profiles, dict) else {}
            result.append(
                {
                    "name": name,
                    "calibrated": bool(p.get("calibrated", False)),
                    "residual_force_rms": float(p.get("residual_force_rms", 0.0)),
                    "residual_torque_rms": float(p.get("residual_torque_rms", 0.0)),
                    "calibrated_at": str(p.get("calibrated_at", "")),
                }
            )
        return result

    def list_trajectories(self) -> List[Dict[str, Any]]:
        if not self.trajectories_root.is_dir():
            return []
        entries = []
        for child in sorted(self.trajectories_root.iterdir(), reverse=True):
            if not child.is_dir():
                continue
            wp_file = child / "waypoints.yaml"
            meta_file = child / "meta.yaml"
            wp_count = None
            if wp_file.is_file():
                obj = _load_yaml_dict(wp_file)
                wps = obj.get("waypoints", [])
                wp_count = len(wps) if isinstance(wps, list) else 0
            entries.append(
                {
                    "name": child.name,
                    "path": str(child),
                    "has_waypoints": wp_file.is_file(),
                    "has_meta": meta_file.is_file(),
                    "waypoint_count": wp_count,
                }
            )
        return entries

    def list_recordings(self) -> List[Dict[str, Any]]:
        if not self.recordings_root.is_dir():
            return []
        entries = []
        for child in sorted(self.recordings_root.iterdir(), reverse=True):
            if not child.is_dir():
                continue
            entries.append(
                {
                    "name": child.name,
                    "path": str(child),
                    "has_meta": (child / "session_meta.yaml").is_file(),
                }
            )
        return entries[:20]

    def disk_free_gib(self) -> float:
        target = self.recordings_root if self.recordings_root.exists() else Path.home()
        usage = shutil.disk_usage(str(target))
        return round(usage.free / (1024.0 ** 3), 1)
