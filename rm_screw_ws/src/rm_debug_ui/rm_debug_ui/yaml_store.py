"""Atomic YAML parameter persistence and session directory scanner."""

import csv
import json
import math
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
import time
from typing import Any, Callable, Dict, List, Optional, Tuple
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


def _atomic_json_write(path: Path, data: Dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp_name = tempfile.mkstemp(prefix=path.name + ".", suffix=".tmp", dir=str(path.parent))
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as fh:
            json.dump(data, fh, ensure_ascii=False, indent=2)
            fh.write("\n")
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


VALID_CP_TASKS = ("none", "pick", "place", "screw", "change_tool", "wait")
VALID_CP_TOOLS = ("any", "empty_quicklink", "suction_evs01", "gripper_90d", "screwdriver")
VALID_CP_ACTIONS = (
    "none", "wait",
    "suck", "release", "stop",
    "grasp", "open", "move", "close",
    "next", "feed", "rotate", "wait_torque",
    "mount_auto", "unmount",
)
VALID_CP_HOLD_MONITORS = ("none", "suction_attached", "gripper_grasped")
VALID_CP_ON_FAIL = ("return_start_abort", "pause", "continue")


def _sanitize_tool_params(raw: Any) -> Dict[str, Any]:
    if not isinstance(raw, dict):
        return {}
    out: Dict[str, Any] = {}
    for k, v in raw.items():
        ks = str(k).strip()
        if not ks:
            continue
        if isinstance(v, bool):
            out[ks] = v
        elif isinstance(v, int):
            out[ks] = v
        elif isinstance(v, float):
            if math.isfinite(v):
                out[ks] = round(v, 4)
        elif isinstance(v, str):
            out[ks] = v.strip()[:64]
    if "target_vacuum_pct" in out:
        try:
            out["target_vacuum_pct"] = max(1, min(70, int(round(float(out["target_vacuum_pct"])))))
        except (TypeError, ValueError):
            out.pop("target_vacuum_pct", None)
    if "min_vacuum_pct" in out:
        try:
            out["min_vacuum_pct"] = max(0, min(70, int(round(float(out["min_vacuum_pct"])))))
        except (TypeError, ValueError):
            out.pop("min_vacuum_pct", None)
    if "target_vacuum_pct" in out and "min_vacuum_pct" in out:
        if out["min_vacuum_pct"] > out["target_vacuum_pct"]:
            out["min_vacuum_pct"] = out["target_vacuum_pct"]
    if "timeout_s" in out:
        try:
            out["timeout_s"] = round(max(0.1, min(25.5, float(out["timeout_s"]))), 2)
        except (TypeError, ValueError):
            out.pop("timeout_s", None)
    if "force_pct" in out:
        try:
            out["force_pct"] = max(1, min(100, int(round(float(out["force_pct"])))))
        except (TypeError, ValueError):
            out.pop("force_pct", None)
    if "speed_pct" in out:
        try:
            out["speed_pct"] = max(1, min(100, int(round(float(out["speed_pct"])))))
        except (TypeError, ValueError):
            out.pop("speed_pct", None)
    if "position_mm" in out:
        try:
            out["position_mm"] = round(max(0.0, min(90.0, float(out["position_mm"]))), 2)
        except (TypeError, ValueError):
            out.pop("position_mm", None)
    if "wait_s" in out:
        try:
            out["wait_s"] = round(max(0.0, min(60.0, float(out["wait_s"]))), 2)
        except (TypeError, ValueError):
            out.pop("wait_s", None)
    return out


def normalize_checkpoint_tool_fields(wp: Dict[str, Any]) -> Dict[str, Any]:
    """Ensure a checkpoint dict carries validated, flat task & tool metadata."""
    out = dict(wp)
    task = str(out.get("task") or "none").strip()
    out["task"] = task if task in VALID_CP_TASKS else "none"

    tool = str(out.get("tool") or "any").strip()
    out["tool"] = tool if tool in VALID_CP_TOOLS else "any"

    action = str(out.get("tool_action") or "none").strip()
    out["tool_action"] = action if action in VALID_CP_ACTIONS else "none"

    out["tool_params"] = _sanitize_tool_params(out.get("tool_params"))

    hold = str(out.get("hold_monitor") or "none").strip()
    out["hold_monitor"] = hold if hold in VALID_CP_HOLD_MONITORS else "none"

    on_fail = str(out.get("on_fail") or "return_start_abort").strip()
    out["on_fail"] = on_fail if on_fail in VALID_CP_ON_FAIL else "return_start_abort"

    try:
        dwell = float(out.get("dwell_s", 0.0))
        if not math.isfinite(dwell):
            dwell = 0.0
    except (TypeError, ValueError):
        dwell = 0.0
    out["dwell_s"] = round(max(0.0, min(60.0, dwell)), 2)

    role = str(out.get("role") or "checkpoint")
    if "stop_at_point" in wp:
        out["stop_at_point"] = bool(wp.get("stop_at_point") or role == "end")
    else:
        out["stop_at_point"] = bool(role in ("start", "end") or out["tool_action"] != "none")

    snap = out.get("tool_snapshot")
    if isinstance(snap, dict):
        clean_snap: Dict[str, Any] = {}
        for sk, sv in snap.items():
            if isinstance(sv, float) and not math.isfinite(sv):
                clean_snap[str(sk)] = None
            else:
                clean_snap[str(sk)] = sv
        out["tool_snapshot"] = clean_snap
    elif "tool_snapshot" in out:
        out.pop("tool_snapshot", None)
    return out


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
            # [TEMP_BENCH_BYPASS] Remove after bench testing.
            "tool_manager": {
                "bench_bypass_interlocks": False,
                "screwdriver_bench_mode": False,
            },
            "tools": {
                "tcp_offsets_m": tl_raw.get("tcp_offsets_m", {}),
                "screwdriver_max_run_duration_s": (
                    tl_raw.get("screwdriver", {}).get("max_run_duration_s", 6.0)
                ),
                "screwdriver": {
                    "backend": str(tl_raw.get("screwdriver", {}).get("backend", "auto")),
                    "serial_port": str(tl_raw.get("screwdriver", {}).get("serial_port", "/dev/ttyUSB0")),
                    "baudrate": int(tl_raw.get("screwdriver", {}).get("baudrate", 115200)),
                    "feed_to_rotate_delay_s": float(tl_raw.get("screwdriver", {}).get("feed_to_rotate_delay_s", 1.0)),
                    "pulse_on_ms": int(tl_raw.get("screwdriver", {}).get("pulse_on_ms", 35)),
                    "pulse_gap_ms": int(tl_raw.get("screwdriver", {}).get("pulse_gap_ms", 100)),
                    "command_timeout_ms": int(tl_raw.get("screwdriver", {}).get("command_timeout_ms", 300)),
                    "command_retries": int(tl_raw.get("screwdriver", {}).get("command_retries", 2)),
                    "link_timeout_ms": int(tl_raw.get("screwdriver", {}).get("link_timeout_ms", 500)),
                    "heartbeat_hz": float(tl_raw.get("screwdriver", {}).get("heartbeat_hz", 8.0)),
                    "supports_reverse": bool(tl_raw.get("screwdriver", {}).get("supports_reverse", False)),
                    "max_run_duration_s": float(tl_raw.get("screwdriver", {}).get("max_run_duration_s", 6.0)),
                    "default_run_duration_s": float(tl_raw.get("screwdriver", {}).get("default_run_duration_s", 2.5)),
                },
                "suction_evs01": {
                    "default_target_vacuum_pct": int(tl_raw.get("suction_evs01", {}).get("default_target_vacuum_pct", 60)),
                    "default_min_vacuum_pct": int(tl_raw.get("suction_evs01", {}).get("default_min_vacuum_pct", 30)),
                    "default_timeout_100ms": int(tl_raw.get("suction_evs01", {}).get("default_timeout_100ms", 30)),
                    "max_vacuum_pct": int(tl_raw.get("suction_evs01", {}).get("max_vacuum_pct", 70)),
                },
                "gripper_90d": {
                    "default_speed_pct": int(tl_raw.get("gripper_90d", {}).get("default_speed_pct", 40)),
                    "default_force_pct": int(tl_raw.get("gripper_90d", {}).get("default_force_pct", 40)),
                    "empty_close_margin_mm": float(tl_raw.get("gripper_90d", {}).get("empty_close_margin_mm", 2.0)),
                    "max_stroke_mm": float(tl_raw.get("gripper_90d", {}).get("max_stroke_mm", 90.0)),
                    "open_position_mm": float(tl_raw.get("gripper_90d", {}).get("open_position_mm", 0.0)),
                    "close_position_mm": float(tl_raw.get("gripper_90d", {}).get("close_position_mm", 90.0)),
                },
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
            if "screwdriver" in updates and isinstance(updates["screwdriver"], dict):
                sd_in = updates["screwdriver"]
                sd = root.setdefault("screwdriver", {})
                if "backend" in sd_in:
                    be = str(sd_in["backend"]).strip()
                    if be not in ("auto", "esp32_serial", "modbus_relay"):
                        return {"ok": False, "message": f"非法 screwdriver.backend: {be}"}
                    sd["backend"] = be
                    written["screwdriver.backend"] = be
                if "serial_port" in sd_in:
                    sp = str(sd_in["serial_port"]).strip()
                    if not sp:
                        return {"ok": False, "message": "screwdriver.serial_port 不能为空"}
                    sd["serial_port"] = sp
                    written["screwdriver.serial_port"] = sp
                int_bounds = {
                    "baudrate": (1200, 2000000),
                    "pulse_on_ms": (5, 1000),
                    "pulse_gap_ms": (10, 5000),
                    "command_timeout_ms": (50, 5000),
                    "command_retries": (0, 10),
                    "link_timeout_ms": (100, 10000),
                }
                for key, (lo, hi) in int_bounds.items():
                    if key in sd_in:
                        val_i = int(sd_in[key])
                        if not (lo <= val_i <= hi):
                            return {"ok": False, "message": f"screwdriver.{key}={val_i} 超出范围 [{lo}, {hi}]"}
                        sd[key] = val_i
                        written[f"screwdriver.{key}"] = val_i
                flt_bounds = {
                    "feed_to_rotate_delay_s": (0.0, 10.0),
                    "heartbeat_hz": (0.5, 50.0),
                    "max_run_duration_s": (0.1, 60.0),
                    "default_run_duration_s": (0.1, 60.0),
                }
                for key, (lo, hi) in flt_bounds.items():
                    if key in sd_in:
                        val_f = float(sd_in[key])
                        if not math.isfinite(val_f) or not (lo <= val_f <= hi):
                            return {"ok": False, "message": f"screwdriver.{key}={val_f} 超出范围 [{lo}, {hi}]"}
                        sd[key] = val_f
                        written[f"screwdriver.{key}"] = val_f
                if "supports_reverse" in sd_in:
                    sd["supports_reverse"] = bool(sd_in["supports_reverse"])
                    written["screwdriver.supports_reverse"] = sd["supports_reverse"]
            if "suction_evs01" in updates and isinstance(updates["suction_evs01"], dict):
                suc_in = updates["suction_evs01"]
                suc = root.setdefault("suction_evs01", {})
                max_vac = int(suc.get("max_vacuum_pct", 70))
                if "max_vacuum_pct" in suc_in:
                    mv = int(suc_in["max_vacuum_pct"])
                    if not (10 <= mv <= 90):
                        return {"ok": False, "message": f"suction_evs01.max_vacuum_pct={mv} 超出范围 [10, 90]"}
                    max_vac = mv
                    suc["max_vacuum_pct"] = mv
                    written["suction_evs01.max_vacuum_pct"] = mv
                target_vac = int(suc.get("default_target_vacuum_pct", 60))
                min_vac = int(suc.get("default_min_vacuum_pct", 30))
                if "default_target_vacuum_pct" in suc_in:
                    tv = int(suc_in["default_target_vacuum_pct"])
                    if not (1 <= tv <= max_vac):
                        return {"ok": False, "message": f"suction_evs01.default_target_vacuum_pct={tv} 超出范围 [1, {max_vac}]"}
                    target_vac = tv
                if "default_min_vacuum_pct" in suc_in:
                    mn = int(suc_in["default_min_vacuum_pct"])
                    if not (0 <= mn <= max_vac):
                        return {"ok": False, "message": f"suction_evs01.default_min_vacuum_pct={mn} 超出范围 [0, {max_vac}]"}
                    min_vac = mn
                if min_vac > target_vac:
                    return {"ok": False, "message": f"suction_evs01 最小保压({min_vac}%) 不能大于目标真空度({target_vac}%)"}
                if "default_target_vacuum_pct" in suc_in:
                    suc["default_target_vacuum_pct"] = target_vac
                    written["suction_evs01.default_target_vacuum_pct"] = target_vac
                if "default_min_vacuum_pct" in suc_in:
                    suc["default_min_vacuum_pct"] = min_vac
                    written["suction_evs01.default_min_vacuum_pct"] = min_vac
                if "default_timeout_100ms" in suc_in:
                    to_i = int(suc_in["default_timeout_100ms"])
                    if not (1 <= to_i <= 255):
                        return {"ok": False, "message": f"suction_evs01.default_timeout_100ms={to_i} 超出范围 [1, 255]"}
                    suc["default_timeout_100ms"] = to_i
                    written["suction_evs01.default_timeout_100ms"] = to_i
            if "gripper_90d" in updates and isinstance(updates["gripper_90d"], dict):
                grp_in = updates["gripper_90d"]
                grp = root.setdefault("gripper_90d", {})
                for key, (lo, hi) in {
                    "default_speed_pct": (1, 100),
                    "default_force_pct": (1, 100),
                }.items():
                    if key in grp_in:
                        val_i = int(grp_in[key])
                        if not (lo <= val_i <= hi):
                            return {"ok": False, "message": f"gripper_90d.{key}={val_i} 超出范围 [{lo}, {hi}]"}
                        grp[key] = val_i
                        written[f"gripper_90d.{key}"] = val_i
                if "empty_close_margin_mm" in grp_in:
                    val_f = float(grp_in["empty_close_margin_mm"])
                    if not math.isfinite(val_f) or not (0.2 <= val_f <= 20.0):
                        return {"ok": False, "message": f"gripper_90d.empty_close_margin_mm={val_f} 超出范围 [0.2, 20.0]"}
                    grp["empty_close_margin_mm"] = val_f
                    written["gripper_90d.empty_close_margin_mm"] = val_f
            if not written:
                return {"ok": False, "message": "无有效工具配置参数可保存"}
            _atomic_yaml_write(path, root)
            install_path = (
                self.ws_src.parent
                / "install"
                / "rm_tool_manager"
                / "share"
                / "rm_tool_manager"
                / "config"
                / "tools_modbus.yaml"
            )
            synced_install = False
            if install_path.parent.is_dir():
                _atomic_yaml_write(install_path, root)
                synced_install = True
            msg = f"已写回 {path.name}" + ("（已同步 install/，重启 tool_manager 生效）" if synced_install else "")
            return {"ok": True, "path": str(path), "written": written, "synced_install": synced_install, "message": msg}

    @staticmethod
    def list_serial_ports() -> List[Dict[str, str]]:
        """Read-only scan of USB serial device paths without opening them."""
        found: List[Dict[str, str]] = []
        seen_paths = set()
        for pattern_dir in ("/dev/serial/by-id", "/dev"):
            d = Path(pattern_dir)
            if not d.is_dir():
                continue
            try:
                entries = sorted(d.iterdir())
            except OSError:
                continue
            for p in entries:
                name = p.name
                if pattern_dir == "/dev" and not (name.startswith("ttyUSB") or name.startswith("ttyACM")):
                    continue
                p_str = str(p)
                if p_str in seen_paths:
                    continue
                seen_paths.add(p_str)
                try:
                    target = str(p.resolve()) if p.is_symlink() else p_str
                except OSError:
                    target = p_str
                found.append({"path": p_str, "target": target, "kind": "by-id" if pattern_dir.endswith("by-id") else "tty"})
        return found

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
            wp_csv = child / "waypoints_data.csv"
            wp_yaml = child / "waypoints.yaml"
            taught_json = child / "taught_waypoints.json"
            planned_csv = child / "planned_trajectory_data.csv"
            meta_file = child / "trajectory_meta.yaml"
            if not meta_file.is_file():
                meta_file = child / "meta.yaml"
            wp_count = None
            if wp_csv.is_file():
                try:
                    with open(wp_csv, "r", encoding="utf-8") as fh:
                        lines = [ln for ln in fh if ln.strip()]
                    wp_count = max(0, len(lines) - 1)
                except Exception:
                    wp_count = None
            elif wp_yaml.is_file():
                obj = _load_yaml_dict(wp_yaml)
                wps = obj.get("waypoints", [])
                wp_count = len(wps) if isinstance(wps, list) else 0

            duration_sec = None
            num_samples = None
            saved_at = ""
            if meta_file.is_file():
                mobj = _load_yaml_dict(meta_file)
                for dk in ("duration_sec", "duration_s"):
                    if dk in mobj:
                        try:
                            duration_sec = float(mobj[dk])
                            break
                        except (TypeError, ValueError):
                            pass
                if "num_samples" in mobj:
                    try:
                        num_samples = int(mobj["num_samples"])
                    except (TypeError, ValueError):
                        pass
            if taught_json.is_file():
                try:
                    tobj = json.loads(taught_json.read_text(encoding="utf-8"))
                    saved_at = str(tobj.get("saved_at", ""))
                    pm = tobj.get("plan_metrics") or {}
                    if duration_sec is None and "duration_sec" in pm:
                        duration_sec = float(pm["duration_sec"])
                    if num_samples is None and "num_samples" in pm:
                        num_samples = int(pm["num_samples"])
                    if wp_count is None:
                        cps = tobj.get("checkpoints") or []
                        wp_count = len(cps) + (1 if isinstance(tobj.get("endpoint"), dict) else 0)
                except Exception:
                    pass

            entries.append(
                {
                    "name": child.name,
                    "path": str(child),
                    "has_waypoints": wp_csv.is_file() or wp_yaml.is_file() or taught_json.is_file(),
                    "has_planned": planned_csv.is_file(),
                    "has_meta": meta_file.is_file(),
                    "waypoint_count": wp_count,
                    "duration_sec": round(duration_sec, 2) if duration_sec is not None and math.isfinite(duration_sec) else None,
                    "num_samples": num_samples,
                    "saved_at": saved_at,
                }
            )
        return entries

    @staticmethod
    def _extract_q6(row: Dict[str, Any]) -> Any:
        key_sets = (
            [f"j{i}_rad" for i in range(1, 7)],
            [f"q{i}" for i in range(1, 7)],
            [f"j{i}" for i in range(1, 7)],
            [f"joint{i}" for i in range(1, 7)],
        )
        for keys in key_sets:
            if all(k in row and str(row[k]).strip() != "" for k in keys):
                try:
                    vals = [float(row[k]) for k in keys]
                    if all(math.isfinite(v) for v in vals):
                        return vals
                except (TypeError, ValueError):
                    return None
        return None

    def _find_planner_cli_and_urdf(self) -> Tuple[Optional[Path], Optional[Path]]:
        cli_path: Optional[Path] = None
        urdf_path: Optional[Path] = None
        try:
            from ament_index_python.packages import get_package_prefix, get_package_share_directory
            cand_cli = Path(get_package_prefix("rm_task_orchestrator")) / "lib" / "rm_task_orchestrator" / "plan_waypoints_cli"
            if cand_cli.is_file():
                cli_path = cand_cli
            cand_urdf = Path(get_package_share_directory("rm_description")) / "urdf" / "rm_65_6fb.urdf"
            if cand_urdf.is_file():
                urdf_path = cand_urdf
        except Exception:
            pass

        ws_root = self.ws_src.parent
        if cli_path is None:
            cand_cli = ws_root / "install" / "rm_task_orchestrator" / "lib" / "rm_task_orchestrator" / "plan_waypoints_cli"
            if cand_cli.is_file():
                cli_path = cand_cli
        if urdf_path is None:
            cand_urdf = ws_root / "install" / "rm_description" / "share" / "rm_description" / "urdf" / "rm_65_6fb.urdf"
            if cand_urdf.is_file():
                urdf_path = cand_urdf
        return cli_path, urdf_path

    def plan_trajectory_dir(
        self,
        traj_dir: str,
        planner_runner: Optional[Callable[[List[str]], Tuple[int, str, str]]] = None,
    ) -> Dict[str, Any]:
        if not traj_dir:
            return {"ok": False, "planned": False, "message": "未指定轨迹目录"}
        root_resolved = self.trajectories_root.resolve()
        target = Path(os.path.expanduser(traj_dir)).resolve()
        try:
            target.relative_to(root_resolved)
        except ValueError:
            return {"ok": False, "planned": False, "message": "轨迹目录超出允许范围"}
        if not target.is_dir():
            return {"ok": False, "planned": False, "message": f"轨迹目录不存在: {target.name}"}

        taught_json = target / "taught_waypoints.json"
        wp_csv = target / "waypoints_data.csv"
        temp_input: Optional[Path] = None
        try:
            if taught_json.is_file():
                input_path = taught_json
            elif wp_csv.is_file():
                synth_wps: List[Dict[str, Any]] = []
                with open(wp_csv, "r", encoding="utf-8") as fh:
                    reader = csv.DictReader(fh)
                    for i, row in enumerate(reader):
                        q = self._extract_q6(row)
                        if q is None:
                            continue
                        synth_wps.append(
                            {
                                "name": str(row.get("name") or f"wp{i + 1}"),
                                "role": str(row.get("role") or "checkpoint"),
                                "motion_type": str(row.get("motion_type") or "joint_scurve"),
                                "stop_at_point": str(row.get("stop_at_point", "0")) in ("1", "true", "True"),
                                "tool_action": str(row.get("tool_action") or "none"),
                                "joints_rad": q,
                            }
                        )
                if len(synth_wps) < 2:
                    return {"ok": False, "planned": False, "message": "标定点不足 2 个，无法规划 S 曲线轨迹"}
                fd, tmp_name = tempfile.mkstemp(prefix="wp_input_", suffix=".json", dir=str(target))
                with os.fdopen(fd, "w", encoding="utf-8") as tfh:
                    json.dump({"waypoints": synth_wps}, tfh, ensure_ascii=False)
                temp_input = Path(tmp_name)
                input_path = temp_input
            else:
                return {"ok": False, "planned": False, "message": "目录内未找到 taught_waypoints.json 或 waypoints_data.csv"}

            cfg_yaml = self.orchestrator_yaml
            if planner_runner is not None:
                cmd = ["plan_waypoints_cli", str(input_path), str(target), target.name, "rm_65_6fb.urdf", str(cfg_yaml)]
                rc, stdout_txt, stderr_txt = planner_runner(cmd)
            else:
                cli_path, urdf_path = self._find_planner_cli_and_urdf()
                if cli_path is None or urdf_path is None:
                    return {
                        "ok": False,
                        "planned": False,
                        "message": "未找到 plan_waypoints_cli 或 rm_65_6fb.urdf，请先编译 rm_task_orchestrator",
                    }
                cmd = [str(cli_path), str(input_path), str(target), target.name, str(urdf_path)]
                if cfg_yaml.is_file():
                    cmd.append(str(cfg_yaml))
                proc = subprocess.run(cmd, capture_output=True, text=True, timeout=15.0)
                rc, stdout_txt, stderr_txt = proc.returncode, proc.stdout, proc.stderr

            parsed: Dict[str, Any] = {}
            for line in reversed((stdout_txt or "").splitlines()):
                line_s = line.strip()
                if line_s.startswith("{") and line_s.endswith("}"):
                    try:
                        parsed = json.loads(line_s)
                        break
                    except Exception:
                        pass
            if rc != 0 or not parsed.get("ok"):
                err_msg = parsed.get("message") or (stderr_txt or stdout_txt or f"exit code {rc}").strip()
                return {
                    "ok": False,
                    "planned": False,
                    "dir": str(target),
                    "name": target.name,
                    "message": f"S 曲线规划失败: {err_msg}",
                }

            plan_metrics = {k: v for k, v in parsed.items() if k != "ok"}
            if taught_json.is_file():
                try:
                    meta = json.loads(taught_json.read_text(encoding="utf-8"))
                    meta["plan_metrics"] = plan_metrics
                    meta["planned_at"] = time.strftime("%Y-%m-%d %H:%M:%S")
                    taught_json.write_text(json.dumps(meta, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
                except Exception:
                    pass

            dur = plan_metrics.get("duration_sec", 0.0)
            nsamp = plan_metrics.get("num_samples", 0)
            return {
                "ok": True,
                "planned": True,
                "dir": str(target),
                "name": target.name,
                "plan_metrics": plan_metrics,
                "message": f"已生成规划轨迹 {target.name}（{nsamp} 帧 / {float(dur):.2f}s）",
            }
        except subprocess.TimeoutExpired:
            return {"ok": False, "planned": False, "dir": str(target), "name": target.name, "message": "S 曲线规划超时 (>15s)"}
        except Exception as exc:
            return {"ok": False, "planned": False, "dir": str(target), "name": target.name, "message": f"规划异常: {exc}"}
        finally:
            if temp_input is not None and temp_input.exists():
                try:
                    temp_input.unlink()
                except Exception:
                    pass

    def read_trajectory_preview(self, traj_dir: str, max_frames: int = 160) -> Dict[str, Any]:
        if not traj_dir:
            return {"ok": False, "message": "未指定轨迹目录"}
        root_resolved = self.trajectories_root.resolve()
        target = Path(os.path.expanduser(traj_dir)).resolve()
        try:
            target.relative_to(root_resolved)
        except ValueError:
            return {"ok": False, "message": "轨迹目录超出允许范围"}
        if not target.is_dir():
            return {"ok": False, "message": f"轨迹目录不存在: {target.name}"}

        max_frames = max(2, int(max_frames))
        frames: List[Dict[str, Any]] = []
        total_frames = 0
        duration_sec: Optional[float] = None
        planned_csv = target / "planned_trajectory_data.csv"
        if planned_csv.is_file():
            raw_frames: List[Dict[str, Any]] = []
            with open(planned_csv, "r", encoding="utf-8") as fh:
                reader = csv.DictReader(fh)
                for row in reader:
                    q = self._extract_q6(row)
                    if q is None:
                        continue
                    item: Dict[str, Any] = {"q": q}
                    for tk in ("t_s", "time_s", "t"):
                        if tk in row and str(row[tk]).strip() != "":
                            try:
                                item["t_s"] = float(row[tk])
                                break
                            except ValueError:
                                pass
                    if all(k in row and str(row[k]).strip() != "" for k in ("x_m", "y_m", "z_m")):
                        try:
                            item["xyz"] = [float(row["x_m"]), float(row["y_m"]), float(row["z_m"])]
                        except ValueError:
                            pass
                    elif all(k in row and str(row[k]).strip() != "" for k in ("x", "y", "z")):
                        try:
                            item["xyz"] = [float(row["x"]), float(row["y"]), float(row["z"])]
                        except ValueError:
                            pass
                    if "segment_idx" in row and str(row["segment_idx"]).strip() != "":
                        try:
                            item["segment_idx"] = int(row["segment_idx"])
                        except ValueError:
                            pass
                    if "motion_type" in row and str(row["motion_type"]).strip() != "":
                        item["motion_type"] = str(row["motion_type"]).strip()
                    raw_frames.append(item)
            total_frames = len(raw_frames)
            if raw_frames and "t_s" in raw_frames[-1]:
                duration_sec = float(raw_frames[-1]["t_s"])
            if total_frames <= max_frames:
                frames = raw_frames
            else:
                idxs = [round(i * (total_frames - 1) / (max_frames - 1)) for i in range(max_frames)]
                seen = set()
                for idx in idxs:
                    if idx not in seen:
                        seen.add(idx)
                        frames.append(raw_frames[idx])

        waypoints: List[Dict[str, Any]] = []
        wp_csv = target / "waypoints_data.csv"
        wp_yaml = target / "waypoints.yaml"
        taught_json = target / "taught_waypoints.json"
        rich_wps: List[Dict[str, Any]] = []
        meta: Dict[str, Any] = {}
        meta_file = target / "trajectory_meta.yaml"
        if meta_file.is_file():
            meta.update(_load_yaml_dict(meta_file))
        if taught_json.is_file():
            try:
                tobj = json.loads(taught_json.read_text(encoding="utf-8"))
                if isinstance(tobj, dict):
                    if tobj.get("saved_at"):
                        meta["saved_at"] = tobj["saved_at"]
                    if isinstance(tobj.get("plan_metrics"), dict):
                        meta["plan_metrics"] = tobj["plan_metrics"]
                        if duration_sec is None and "duration_sec" in tobj["plan_metrics"]:
                            duration_sec = float(tobj["plan_metrics"]["duration_sec"])
                    for item in (tobj.get("checkpoints") or []):
                        if isinstance(item, dict):
                            rich_wps.append(item)
                    if isinstance(tobj.get("endpoint"), dict):
                        rich_wps.append(tobj["endpoint"])
            except Exception:
                pass

        if wp_csv.is_file():
            with open(wp_csv, "r", encoding="utf-8") as fh:
                reader = csv.DictReader(fh)
                for i, row in enumerate(reader):
                    q = self._extract_q6(row)
                    if q is None:
                        continue
                    tcp_mm = None
                    if all(k in row and str(row[k]).strip() != "" for k in ("x_m", "y_m", "z_m")):
                        try:
                            tcp_mm = [round(float(row["x_m"]) * 1000.0, 2), round(float(row["y_m"]) * 1000.0, 2), round(float(row["z_m"]) * 1000.0, 2)]
                        except ValueError:
                            pass
                    elif all(k in row and str(row[k]).strip() != "" for k in ("x", "y", "z")):
                        try:
                            tcp_mm = [round(float(row["x"]) * 1000.0, 2), round(float(row["y"]) * 1000.0, 2), round(float(row["z"]) * 1000.0, 2)]
                        except ValueError:
                            pass
                    base_wp: Dict[str, Any] = {
                        "name": str(row.get("name") or row.get("waypoint_name") or f"wp{i + 1}"),
                        "role": str(row.get("role") or "checkpoint"),
                        "motion_type": str(row.get("motion_type") or "joint_scurve"),
                        "stop_at_point": str(row.get("stop_at_point", "0")) in ("1", "true", "True"),
                        "tool_action": str(row.get("tool_action") or "none"),
                        "q": q,
                        "joints_deg": [round(math.degrees(v), 2) for v in q],
                        "tcp_mm": tcp_mm,
                    }
                    if i < len(rich_wps):
                        rw = rich_wps[i]
                        for rk in ("name", "motion_type", "stop_at_point", "task", "tool", "tool_action", "tool_params", "hold_monitor", "on_fail", "dwell_s", "tool_snapshot"):
                            if rk in rw:
                                base_wp[rk] = rw[rk]
                    waypoints.append(normalize_checkpoint_tool_fields(base_wp))
        elif taught_json.is_file():
            for i, wp in enumerate(rich_wps):
                q_raw = wp.get("joints_rad") or wp.get("q")
                if isinstance(q_raw, list) and len(q_raw) >= 6:
                    q = [float(v) for v in q_raw[:6]]
                    base_wp = dict(wp)
                    base_wp["name"] = str(wp.get("name") or f"wp{i + 1}")
                    base_wp["role"] = str(wp.get("role") or "checkpoint")
                    base_wp["motion_type"] = str(wp.get("motion_type") or "joint_scurve")
                    base_wp["q"] = q
                    base_wp["joints_deg"] = [round(math.degrees(v), 2) for v in q]
                    base_wp["tcp_mm"] = wp.get("tcp_mm")
                    waypoints.append(normalize_checkpoint_tool_fields(base_wp))
        elif wp_yaml.is_file():
            obj = _load_yaml_dict(wp_yaml)
            for i, wp in enumerate(obj.get("waypoints", []) if isinstance(obj.get("waypoints"), list) else []):
                if not isinstance(wp, dict):
                    continue
                q_raw = wp.get("q") or wp.get("joints_rad") or wp.get("joint_positions")
                if isinstance(q_raw, list) and len(q_raw) >= 6:
                    try:
                        q = [float(v) for v in q_raw[:6]]
                        if all(math.isfinite(v) for v in q):
                            waypoints.append(
                                {
                                    "name": str(wp.get("name") or f"wp{i + 1}"),
                                    "role": str(wp.get("role") or "checkpoint"),
                                    "motion_type": str(wp.get("motion_type") or "joint_scurve"),
                                    "tool_action": str(wp.get("tool_action") or "none"),
                                    "q": q,
                                    "joints_deg": [round(math.degrees(v), 2) for v in q],
                                    "tcp_mm": None,
                                }
                            )
                    except (TypeError, ValueError):
                        pass

        return {
            "ok": True,
            "name": target.name,
            "path": str(target),
            "has_planned": planned_csv.is_file(),
            "duration_sec": round(duration_sec, 2) if duration_sec is not None and math.isfinite(duration_sec) else None,
            "frames": frames,
            "waypoints": waypoints,
            "total_frames": total_frames,
            "meta": meta,
        }

    def save_taught_waypoints(
        self,
        session_name: str,
        checkpoints: List[Dict[str, Any]],
        endpoint: Optional[Dict[str, Any]],
        auto_plan: bool = True,
        planner_runner: Optional[Callable[[List[str]], Tuple[int, str, str]]] = None,
    ) -> Dict[str, Any]:
        all_wps: List[Dict[str, Any]] = [wp for wp in (checkpoints or []) if isinstance(wp, dict)]
        if isinstance(endpoint, dict):
            all_wps.append(endpoint)
        if not all_wps:
            return {"ok": False, "planned": False, "message": "当前没有已标定的检查点或终点可保存"}

        raw_name = str(session_name or "").strip()
        safe_name = re.sub(r"[^A-Za-z0-9._-]+", "_", raw_name).strip("._-")
        if not safe_name:
            safe_name = time.strftime("teach_%Y%m%d_%H%M%S")

        root = self.trajectories_root.resolve()
        root.mkdir(parents=True, exist_ok=True)
        out_dir = (root / safe_name).resolve()
        try:
            common = os.path.commonpath([str(root), str(out_dir)])
        except ValueError:
            return {"ok": False, "planned": False, "message": "非法轨迹目录名"}
        if common != str(root) or out_dir == root:
            return {"ok": False, "planned": False, "message": "非法轨迹目录名（禁止路径穿越）"}

        out_dir.mkdir(parents=True, exist_ok=True)

        csv_lines = ["name,role,q1,q2,q3,q4,q5,q6,x,y,z"]
        for wp in all_wps:
            q_rad = wp.get("joints_rad") or [0.0] * 6
            tcp_mm = wp.get("tcp_mm") or [0.0, 0.0, 0.0]
            name = str(wp.get("name") or "wp").replace(",", "_")
            role = str(wp.get("role") or "checkpoint").replace(",", "_")
            row = (
                [name, role]
                + [f"{float(v):.8f}" for v in q_rad[:6]]
                + [f"{float(tcp_mm[i]) / 1000.0:.6f}" for i in range(3)]
            )
            csv_lines.append(",".join(row))
        (out_dir / "waypoints_data.csv").write_text("\n".join(csv_lines) + "\n", encoding="utf-8")

        norm_cps = [normalize_checkpoint_tool_fields(cp) for cp in (checkpoints or []) if isinstance(cp, dict)]
        norm_ep = normalize_checkpoint_tool_fields(endpoint) if isinstance(endpoint, dict) else None
        meta = {
            "session_name": safe_name,
            "saved_at": time.strftime("%Y-%m-%d %H:%M:%S"),
            "checkpoints": norm_cps,
            "endpoint": norm_ep,
        }
        _atomic_json_write(out_dir / "taught_waypoints.json", meta)

        planned = False
        plan_metrics: Optional[Dict[str, Any]] = None
        msg = f"已保存 {len(all_wps)} 个标定点到 {out_dir.name}"
        if auto_plan and len(all_wps) >= 2:
            pres = self.plan_trajectory_dir(str(out_dir), planner_runner=planner_runner)
            if pres.get("ok"):
                planned = True
                plan_metrics = pres.get("plan_metrics")
                dur = (plan_metrics or {}).get("duration_sec", 0.0)
                nsamp = (plan_metrics or {}).get("num_samples", 0)
                msg = f"已保存并完成规划：{out_dir.name}（{len(all_wps)} 点 / {nsamp} 帧 / {float(dur):.2f}s）"
            else:
                msg = f"已保存 {len(all_wps)} 个点位到 {out_dir.name}（但规划未完成: {pres.get('message', '')}）"
        elif auto_plan and len(all_wps) < 2:
            msg = f"已保存 1 个点位到 {out_dir.name}（至少需要 2 个点才能生成规划轨迹 CSV）"

        return {
            "ok": True,
            "planned": planned,
            "plan_metrics": plan_metrics,
            "dir": str(out_dir),
            "name": safe_name,
            "count": len(all_wps),
            "message": msg,
        }

    def update_trajectory_waypoint(
        self,
        traj_dir: str,
        index: int,
        updates: Dict[str, Any],
    ) -> Dict[str, Any]:
        if not traj_dir:
            return {"ok": False, "message": "未指定轨迹目录"}
        root_resolved = self.trajectories_root.resolve()
        target = Path(os.path.expanduser(traj_dir)).resolve()
        try:
            target.relative_to(root_resolved)
        except ValueError:
            return {"ok": False, "message": "轨迹目录超出允许范围"}
        if not target.is_dir():
            return {"ok": False, "message": f"轨迹目录不存在: {target.name}"}

        taught_json = target / "taught_waypoints.json"
        wp_csv = target / "waypoints_data.csv"
        doc: Dict[str, Any]
        if taught_json.is_file():
            doc = json.loads(taught_json.read_text(encoding="utf-8"))
            if not isinstance(doc, dict):
                doc = {}
        else:
            doc = {
                "session_name": target.name,
                "saved_at": time.strftime("%Y-%m-%d %H:%M:%S"),
                "checkpoints": [],
                "endpoint": None,
            }
            if wp_csv.is_file():
                synth: List[Dict[str, Any]] = []
                with open(wp_csv, "r", encoding="utf-8") as fh:
                    reader = csv.DictReader(fh)
                    for i, row in enumerate(reader):
                        q = self._extract_q6(row)
                        if q is None:
                            continue
                        tcp_mm = [0.0, 0.0, 0.0]
                        if all(k in row and str(row[k]).strip() != "" for k in ("x_m", "y_m", "z_m")):
                            try:
                                tcp_mm = [round(float(row["x_m"]) * 1000.0, 2), round(float(row["y_m"]) * 1000.0, 2), round(float(row["z_m"]) * 1000.0, 2)]
                            except ValueError:
                                pass
                        elif all(k in row and str(row[k]).strip() != "" for k in ("x", "y", "z")):
                            try:
                                tcp_mm = [round(float(row["x"]) * 1000.0, 2), round(float(row["y"]) * 1000.0, 2), round(float(row["z"]) * 1000.0, 2)]
                            except ValueError:
                                pass
                        synth.append(normalize_checkpoint_tool_fields({
                            "name": str(row.get("name") or f"wp{i + 1}"),
                            "role": str(row.get("role") or "checkpoint"),
                            "motion_type": str(row.get("motion_type") or "joint_scurve"),
                            "stop_at_point": str(row.get("stop_at_point", "0")) in ("1", "true", "True"),
                            "tool_action": str(row.get("tool_action") or "none"),
                            "joints_rad": q,
                            "joints_deg": [round(math.degrees(v), 3) for v in q],
                            "tcp_mm": tcp_mm,
                        }))
                if synth and synth[-1].get("role") == "end":
                    doc["endpoint"] = synth[-1]
                    doc["checkpoints"] = synth[:-1]
                else:
                    doc["checkpoints"] = synth

        cps = [cp for cp in (doc.get("checkpoints") or []) if isinstance(cp, dict)]
        ep = doc.get("endpoint") if isinstance(doc.get("endpoint"), dict) else None
        total = len(cps) + (1 if ep is not None else 0)
        idx = int(index)
        if idx < 0 or idx >= total:
            return {"ok": False, "message": f"检查点索引越界: {idx}"}

        allowed = ("name", "motion_type", "stop_at_point", "task", "tool", "tool_action", "tool_params", "hold_monitor", "on_fail", "dwell_s", "tool_snapshot")
        is_end = (ep is not None and idx == len(cps))
        cur = dict(ep if is_end else cps[idx])
        for k in allowed:
            if k in updates:
                cur[k] = updates[k]
        if "tool_action" in updates and "stop_at_point" not in updates and cur.get("tool_action") != "none":
            cur["stop_at_point"] = True
        norm_wp = normalize_checkpoint_tool_fields(cur)
        if is_end:
            doc["endpoint"] = norm_wp
        else:
            cps[idx] = norm_wp
            doc["checkpoints"] = cps
        _atomic_json_write(taught_json, doc)

        # Keep waypoints_data.csv tool_action / stop_at_point / name in sync if present
        if wp_csv.is_file():
            try:
                with open(wp_csv, "r", encoding="utf-8", newline="") as fh:
                    reader = csv.DictReader(fh)
                    fieldnames = list(reader.fieldnames or [])
                    rows = list(reader)
                if idx < len(rows) and fieldnames:
                    if "name" in fieldnames:
                        rows[idx]["name"] = str(norm_wp.get("name", rows[idx].get("name", "")))
                    if "tool_action" in fieldnames:
                        rows[idx]["tool_action"] = str(norm_wp.get("tool_action", "none"))
                    if "stop_at_point" in fieldnames:
                        rows[idx]["stop_at_point"] = "1" if norm_wp.get("stop_at_point") else "0"
                    if "motion_type" in fieldnames:
                        rows[idx]["motion_type"] = str(norm_wp.get("motion_type", "joint_scurve"))
                    fd, tmp_name = tempfile.mkstemp(prefix=wp_csv.name + ".", suffix=".tmp", dir=str(wp_csv.parent))
                    with os.fdopen(fd, "w", encoding="utf-8", newline="") as out_fh:
                        writer = csv.DictWriter(out_fh, fieldnames=fieldnames)
                        writer.writeheader()
                        writer.writerows(rows)
                        out_fh.flush()
                        os.fsync(out_fh.fileno())
                    os.replace(tmp_name, str(wp_csv))
            except Exception:
                pass

        return {
            "ok": True,
            "index": idx,
            "waypoint": norm_wp,
            "message": f"已更新 {target.name} 中 {norm_wp.get('name', f'wp{idx + 1}')} 的任务/工具状态",
        }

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
