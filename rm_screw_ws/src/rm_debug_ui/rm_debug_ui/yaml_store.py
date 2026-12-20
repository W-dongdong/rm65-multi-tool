"""Atomic YAML parameter persistence, v2 step-sequence store, and session scanner."""

import csv
import json
import math
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
import threading
import time
from typing import Any, Callable, Dict, List, Optional, Tuple
import uuid
import yaml


DEFAULT_TCP_OFFSETS_M: Dict[str, List[float]] = {
    "none": [0.0, 0.0, 0.0],
    "empty_quicklink": [0.0, 0.0, 0.073],
    "suction_evs01": [0.0, 0.0, 0.258],
    "gripper_90d": [0.0, 0.0, 0.318],
    "screwdriver": [0.0, 0.0, 0.253],
}


def resolve_repo_root(explicit_path: str = "", ws_src_hint: str = "") -> Path:
    """Resolve repository root dynamically with strict priority order.

    Priority:
      1. Explicit non-empty path (if provided)
      2. Environment variable RM_REPO_ROOT (if set and exists)
      3. Walk up from ament_index package share dir (or ws_src_hint)
      4. Fallback to ~/Desktop/robot_arm_dev if it exists else ~/Desktop/robot_arm
    """
    if explicit_path and str(explicit_path).strip():
        return Path(os.path.expanduser(str(explicit_path).strip()))

    env_root = os.environ.get("RM_REPO_ROOT", "").strip()
    if env_root:
        cand = Path(os.path.expanduser(env_root))
        if cand.is_dir():
            return cand

    if ws_src_hint and str(ws_src_hint).strip():
        ws_p = Path(os.path.expanduser(str(ws_src_hint).strip())).resolve()
        if ws_p.name == "src" and ws_p.parent.name == "rm_screw_ws":
            return ws_p.parent.parent
        for parent in ws_p.parents:
            if (parent / "rm_screw_ws").is_dir():
                return parent

    try:
        from ament_index_python.packages import get_package_share_directory

        share_dir = Path(get_package_share_directory("rm_debug_ui")).resolve()
        for parent in share_dir.parents:
            if (parent / "rm_screw_ws").is_dir():
                return parent
        if len(share_dir.parents) >= 5:
            cand = share_dir.parents[4]
            if cand.is_dir():
                return cand
    except Exception:
        pass

    dev_root = Path(os.path.expanduser("~/Desktop/robot_arm_dev"))
    if dev_root.is_dir():
        return dev_root
    return Path(os.path.expanduser("~/Desktop/robot_arm"))


def _atomic_text_write(path: Path, text: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp_name = tempfile.mkstemp(prefix=path.name + ".", suffix=".tmp", dir=str(path.parent))
    try:
        with os.fdopen(fd, "w", encoding="utf-8", newline="") as fh:
            fh.write(text)
            fh.flush()
            os.fsync(fh.fileno())
        os.replace(tmp_name, str(path))
    except Exception:
        if os.path.exists(tmp_name):
            os.unlink(tmp_name)
        raise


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


def _atomic_csv_write(path: Path, fieldnames: List[str], rows: List[Dict[str, Any]]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp_name = tempfile.mkstemp(prefix=path.name + ".", suffix=".tmp", dir=str(path.parent))
    try:
        with os.fdopen(fd, "w", encoding="utf-8", newline="") as out_fh:
            writer = csv.DictWriter(out_fh, fieldnames=fieldnames)
            writer.writeheader()
            writer.writerows(rows)
            out_fh.flush()
            os.fsync(out_fh.fileno())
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
VALID_CP_ON_FAIL = ("pause", "continue", "return_start_abort")
VALID_STEP_SKILLS = (
    "transit",
    "suction_pick",
    "suction_place",
    "suction_stop",
    "gripper_grasp",
    "gripper_release",
    "gripper_move",
    "screw_hole",
    "screwdriver_stop",
    "tool_change",
    "wait",
)


def _can_plan_steps(norm_steps: List[Dict[str, Any]], posed_wps: List[Dict[str, Any]]) -> bool:
    if len(posed_wps) >= 2:
        return True
    return any(
        s.get("skill") == "screw_hole"
        and not s.get("placeholder")
        and s.get("has_pose") is not False
        and isinstance(s.get("joints_rad"), list)
        and len(s.get("joints_rad")) == 6
        for s in norm_steps
    )


def _new_step_id() -> str:
    return f"st_{uuid.uuid4().hex[:8]}"


def _extract_valid_q6(raw: Any) -> Optional[List[float]]:
    if not isinstance(raw, (list, tuple)) or len(raw) < 6:
        return None
    try:
        vals = [float(v) for v in raw[:6]]
    except (TypeError, ValueError):
        return None
    if not all(math.isfinite(v) for v in vals):
        return None
    return [round(v, 8) for v in vals]


def _infer_step_skill(step: Dict[str, Any]) -> str:
    tool = str(step.get("tool") or "any").strip()
    action = str(step.get("tool_action") or "none").strip()
    task = str(step.get("task") or "none").strip()
    if action in ("mount_auto", "unmount", "mount") or task == "change_tool" or step.get("kind") == "tool_change":
        return "tool_change"
    if action == "suck":
        return "suction_pick"
    if action == "release":
        return "suction_place"
    if action == "stop" and tool == "suction_evs01":
        return "suction_stop"
    if action in ("grasp", "close"):
        return "gripper_grasp"
    if action == "open":
        return "gripper_release"
    if action == "move" and tool == "gripper_90d":
        return "gripper_move"
    if action == "stop" and tool == "screwdriver":
        return "screwdriver_stop"
    if step.get("kind") == "screw_hole":
        return "screw_hole"
    if action in ("next", "feed", "rotate", "wait_torque") or tool == "screwdriver":
        return "screw_hole" if action != "none" else "transit"
    if action in ("mount_auto", "unmount") or task == "change_tool":
        return "tool_change"
    if action == "wait" or task == "wait" or (not step.get("has_pose", True) and float(step.get("dwell_s", 0.0) or 0.0) > 0.0):
        return "wait"
    return "transit"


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
    if "approach_offset_mm" in out:
        try:
            out["approach_offset_mm"] = round(max(10.0, min(200.0, float(out["approach_offset_mm"]))), 1)
        except (TypeError, ValueError):
            out.pop("approach_offset_mm", None)
    if "torque_timeout_s" in out:
        try:
            out["torque_timeout_s"] = round(max(1.0, min(60.0, float(out["torque_timeout_s"]))), 1)
        except (TypeError, ValueError):
            out.pop("torque_timeout_s", None)
    if "stop_after" in out:
        out["stop_after"] = bool(out["stop_after"])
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

    on_fail = str(out.get("on_fail") or "pause").strip()
    out["on_fail"] = on_fail if on_fail in VALID_CP_ON_FAIL else "pause"

    try:
        dwell = float(out.get("dwell_s", 0.0))
        if not math.isfinite(dwell):
            dwell = 0.0
    except (TypeError, ValueError):
        dwell = 0.0
    out["dwell_s"] = round(max(0.0, min(60.0, dwell)), 2)

    role = str(out.get("role") or "checkpoint").strip()
    must_stop = (out["tool_action"] != "none") or (out["dwell_s"] > 0.0) or (role in ("start", "end"))
    if must_stop:
        out["stop_at_point"] = True
    elif "stop_at_point" in wp:
        out["stop_at_point"] = bool(wp.get("stop_at_point"))
    else:
        out["stop_at_point"] = False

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


def normalize_step_fields(step: Dict[str, Any], default_index: int = 0) -> Dict[str, Any]:
    """Normalize a v2 step dict (posed or non-posed) with full Contract #3 schema."""
    raw = dict(step or {})
    norm = normalize_checkpoint_tool_fields(raw)

    sid = str(raw.get("id") or "").strip()
    if not sid or not re.match(r"^[A-Za-z0-9_-]{1,64}$", sid):
        sid = _new_step_id()
    norm["id"] = sid

    name = str(raw.get("name") or f"Step{default_index + 1}").strip()
    norm["name"] = name or f"Step{default_index + 1}"

    role = str(raw.get("role") or "checkpoint").strip()
    norm["role"] = "end" if role == "end" else "checkpoint"

    mt = str(raw.get("motion_type") or "joint_scurve").strip()
    norm["motion_type"] = mt if mt in ("joint_scurve", "linear_scurve") else "joint_scurve"

    try:
        approach = float(raw.get("approach_offset_mm", 0.0))
        if not math.isfinite(approach):
            approach = 0.0
    except (TypeError, ValueError):
        approach = 0.0
    norm["approach_offset_mm"] = round(max(0.0, min(200.0, approach)), 2)

    q_rad = _extract_valid_q6(raw.get("joints_rad"))
    if q_rad is None:
        q_rad = _extract_valid_q6(raw.get("q"))

    if "has_pose" in raw:
        has_pose = bool(raw.get("has_pose")) and (q_rad is not None)
    else:
        has_pose = q_rad is not None
    norm["has_pose"] = has_pose

    if has_pose and q_rad is not None:
        norm["joints_rad"] = q_rad
        j_deg = raw.get("joints_deg")
        if isinstance(j_deg, list) and len(j_deg) >= 6:
            try:
                norm["joints_deg"] = [round(float(v), 3) for v in j_deg[:6]]
            except (TypeError, ValueError):
                norm["joints_deg"] = [round(math.degrees(v), 3) for v in q_rad]
        else:
            norm["joints_deg"] = [round(math.degrees(v), 3) for v in q_rad]

        tcp = raw.get("tcp_mm")
        if isinstance(tcp, (list, tuple)) and len(tcp) >= 3:
            try:
                tv = [float(tcp[i]) for i in range(3)]
                if all(math.isfinite(v) for v in tv):
                    norm["tcp_mm"] = [round(v, 2) for v in tv]
                else:
                    norm.pop("tcp_mm", None)
            except (TypeError, ValueError):
                norm.pop("tcp_mm", None)
        else:
            norm.pop("tcp_mm", None)

        quat = raw.get("quat")
        if isinstance(quat, (list, tuple)) and len(quat) >= 4:
            try:
                qv = [float(quat[i]) for i in range(4)]
                if all(math.isfinite(v) for v in qv):
                    norm["quat"] = [round(v, 6) for v in qv]
                else:
                    norm.pop("quat", None)
            except (TypeError, ValueError):
                norm.pop("quat", None)
        else:
            norm.pop("quat", None)
    else:
        norm.pop("joints_rad", None)
        norm.pop("joints_deg", None)
        norm.pop("q", None)
        norm.pop("tcp_mm", None)
        norm.pop("quat", None)
        norm.pop("tool_snapshot", None)

    raw_skill = str(raw.get("skill") or "").strip()
    if (
        norm["tool_action"] in ("mount_auto", "unmount")
        or norm["task"] == "change_tool"
        or raw.get("kind") == "tool_change"
    ):
        norm["skill"] = "tool_change"
    else:
        norm["skill"] = raw_skill if raw_skill in VALID_STEP_SKILLS else _infer_step_skill(norm)

    if raw.get("placeholder") is True:
        norm["placeholder"] = True
    if norm["skill"] == "screw_hole" and not norm.get("placeholder"):
        if norm["approach_offset_mm"] <= 0.0:
            tp_app = norm.get("tool_params", {}).get("approach_offset_mm", 50.0)
            try:
                norm["approach_offset_mm"] = round(max(10.0, min(200.0, float(tp_app))), 1)
            except (TypeError, ValueError):
                norm["approach_offset_mm"] = 50.0
        else:
            norm["approach_offset_mm"] = round(max(10.0, min(200.0, norm["approach_offset_mm"])), 1)
        norm["tool_params"]["approach_offset_mm"] = norm["approach_offset_mm"]
        norm["tool_params"].setdefault("torque_timeout_s", 8.0)
        norm["tool_params"].setdefault("stop_after", False)
        norm["stop_at_point"] = True

    # Re-apply stop_at_point enforcement after role normalization
    if norm["tool_action"] != "none" or norm["dwell_s"] > 0.0 or norm["role"] == "end":
        norm["stop_at_point"] = True

    return norm


def derive_checkpoints_and_endpoint(
    steps: List[Dict[str, Any]],
) -> Tuple[List[Dict[str, Any]], Optional[Dict[str, Any]]]:
    """Derive legacy v1 checkpoints[] and endpoint from v2 steps[]."""
    cps: List[Dict[str, Any]] = []
    ep: Optional[Dict[str, Any]] = None
    for st in steps:
        if not isinstance(st, dict) or not st.get("has_pose"):
            continue
        if st.get("role") == "end":
            if ep is not None:
                prev = dict(ep)
                prev["role"] = "checkpoint"
                cps.append(prev)
            ep = dict(st)
        else:
            cps.append(dict(st))
    return cps, ep


def steps_from_v1_doc(doc: Dict[str, Any]) -> List[Dict[str, Any]]:
    """Upgrade a v1 taught_waypoints.json document (or pass through v2 steps)."""
    raw_steps = doc.get("steps")
    if isinstance(raw_steps, list) and len(raw_steps) > 0:
        return [normalize_step_fields(s, idx) for idx, s in enumerate(raw_steps) if isinstance(s, dict)]
    out: List[Dict[str, Any]] = []
    for idx, cp in enumerate(doc.get("checkpoints") or []):
        if isinstance(cp, dict):
            item = dict(cp)
            item.setdefault("role", "checkpoint")
            out.append(normalize_step_fields(item, idx))
    ep = doc.get("endpoint")
    if isinstance(ep, dict):
        item = dict(ep)
        item["role"] = "end"
        out.append(normalize_step_fields(item, len(out)))
    return out


class YamlConfigStore:
    """Read/write workspace config YAMLs and scan recording/trajectory sessions."""

    def __init__(
        self,
        workspace_src_dir: str = "",
        trajectories_root: str = "",
        recordings_root: str = "",
    ):
        repo_root = resolve_repo_root(ws_src_hint=workspace_src_dir)
        self.ws_src = (
            Path(os.path.expanduser(workspace_src_dir))
            if workspace_src_dir and str(workspace_src_dir).strip()
            else repo_root / "rm_screw_ws" / "src"
        )
        self.trajectories_root = (
            Path(os.path.expanduser(trajectories_root))
            if trajectories_root and str(trajectories_root).strip()
            else repo_root / "trajectories_recording"
        )
        self.recordings_root = (
            Path(os.path.expanduser(recordings_root))
            if recordings_root and str(recordings_root).strip()
            else repo_root / "data_recording"
        )
        self._cache_lock = threading.Lock()
        self._version = 0

    def invalidate_cache(self) -> None:
        with self._cache_lock:
            self._version += 1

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

    def _sync_install_yaml(self, package_name: str, filename: str, root: Dict[str, Any]) -> bool:
        install_path = (
            self.ws_src.parent
            / "install"
            / package_name
            / "share"
            / package_name
            / "config"
            / filename
        )
        if install_path.parent.is_dir():
            _atomic_yaml_write(install_path, root)
            return True
        return False

    def get_tcp_offset_for_profile(self, tool_profile: str) -> Optional[List[float]]:
        """Lookup measured TCP offset [x, y, z] in meters for a tool profile."""
        prof = str(tool_profile or "").strip()
        if not prof:
            return None
        tl_raw = _load_yaml_dict(self.tools_yaml)
        offsets = tl_raw.get("tcp_offsets_m", {})
        if isinstance(offsets, dict) and prof in offsets:
            vec = offsets[prof]
            if isinstance(vec, (list, tuple)) and len(vec) == 3:
                try:
                    out = [float(vec[0]), float(vec[1]), float(vec[2])]
                    if all(math.isfinite(x) for x in out):
                        return out
                except (TypeError, ValueError):
                    pass
        if prof in DEFAULT_TCP_OFFSETS_M:
            return list(DEFAULT_TCP_OFFSETS_M[prof])
        return None

    def read_all_defaults(self) -> Dict[str, Any]:
        sm_raw = _load_yaml_dict(self.spacemouse_yaml)
        or_raw = _load_yaml_dict(self.orchestrator_yaml)
        tl_raw = _load_yaml_dict(self.tools_yaml)
        tcp_offsets = dict(DEFAULT_TCP_OFFSETS_M)
        if isinstance(tl_raw.get("tcp_offsets_m"), dict):
            for k, v in tl_raw["tcp_offsets_m"].items():
                tcp_offsets[str(k)] = v
        return {
            "spacemouse": sm_raw.get("spacemouse_teleop_node", {}).get("ros__parameters", {}),
            "orchestrator": or_raw.get("trajectory_recorder_replayer_node", {}).get("ros__parameters", {}),
            # [TEMP_BENCH_BYPASS] Remove after bench testing.
            "tool_manager": {
                "bench_bypass_interlocks": False,
                "screwdriver_bench_mode": False,
            },
            "tools": {
                "tcp_offsets_m": tcp_offsets,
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

    @staticmethod
    def _coerce_finite_float(val: Any, key: str) -> float:
        try:
            f = float(val)
        except (TypeError, ValueError) as exc:
            raise ValueError(f"{key} 必须是数字: {val}") from exc
        if not math.isfinite(f):
            raise ValueError(f"{key} 必须是有限数值")
        return f

    @staticmethod
    def _coerce_float_list(val: Any, key: str, expected_len: int) -> List[float]:
        if not isinstance(val, (list, tuple)) or len(val) != expected_len:
            raise ValueError(f"{key} 必须是长度为 {expected_len} 的数字数组")
        out: List[float] = []
        for item in val:
            try:
                f = float(item)
            except (TypeError, ValueError) as exc:
                raise ValueError(f"{key} 元素必须是数字: {item}") from exc
            if not math.isfinite(f):
                raise ValueError(f"{key} 包含非有限数值")
            out.append(f)
        return out

    @staticmethod
    def _coerce_bool(val: Any) -> bool:
        if isinstance(val, str):
            return val.strip().lower() in ("true", "1", "yes", "on")
        return bool(val)

    def save_params(self, group: str, updates: Dict[str, Any]) -> Dict[str, Any]:
        if not isinstance(updates, dict) or not updates:
            return {"ok": False, "message": "未提供需要保存的参数"}

        if group == "orchestrator":
            path = self.orchestrator_yaml
            root = _load_yaml_dict(path)
            root.setdefault("trajectory_recorder_replayer_node", {})
            params = root["trajectory_recorder_replayer_node"].setdefault("ros__parameters", {})
            double_keys = {"min_safe_z_m", "safe_arch_z_m", "max_linear_vel_m_s"}
            bool_keys = {"enable_safety_height_guard", "enable_auto_arch_replan"}
            written: Dict[str, Any] = {}
            try:
                for k, v in updates.items():
                    if k in double_keys:
                        coerced = self._coerce_finite_float(v, k)
                        params[k] = coerced
                        written[k] = coerced
                    elif k in bool_keys:
                        coerced = self._coerce_bool(v)
                        params[k] = coerced
                        written[k] = coerced
                    elif k == "tool_profile":
                        coerced = str(v).strip()
                        params[k] = coerced
                        written[k] = coerced
                    elif k == "tcp_offset_xyz":
                        coerced = self._coerce_float_list(v, k, 3)
                        params[k] = coerced
                        written[k] = coerced
            except ValueError as exc:
                return {"ok": False, "message": str(exc)}
            if not written:
                return {"ok": False, "message": "无有效轨迹规划参数可保存"}
            _atomic_yaml_write(path, root)
            synced_install = self._sync_install_yaml("rm_task_orchestrator", path.name, root)
            self.invalidate_cache()
            msg = f"已写回 {path.name}" + ("（已同步 install/）" if synced_install else "")
            return {"ok": True, "path": str(path), "written": written, "synced_install": synced_install, "message": msg}

        if group == "spacemouse":
            path = self.spacemouse_yaml
            root = _load_yaml_dict(path)
            root.setdefault("spacemouse_teleop_node", {})
            params = root["spacemouse_teleop_node"].setdefault("ros__parameters", {})
            double_keys = {
                "speed_scale",
                "max_linear_vel_m_s",
                "max_angular_vel_rad_s",
                "deadzone",
                "curve_exponent",
                "alpha_up",
                "alpha_down",
                "min_z_m",
                "watchdog_timeout_ms",
            }
            written = {}
            try:
                for k, v in updates.items():
                    if k in double_keys:
                        coerced = self._coerce_finite_float(v, k)
                        params[k] = coerced
                        written[k] = coerced
                    elif k == "control_frame":
                        coerced = str(v).strip()
                        params[k] = coerced
                        written[k] = coerced
                    elif k == "require_deadman":
                        coerced = self._coerce_bool(v)
                        params[k] = coerced
                        written[k] = coerced
                    elif k == "axis_signs":
                        coerced = self._coerce_float_list(v, k, 6)
                        params[k] = coerced
                        written[k] = coerced
                    elif k == "tcp_offset_xyz":
                        coerced = self._coerce_float_list(v, k, 3)
                        params[k] = coerced
                        written[k] = coerced
            except ValueError as exc:
                return {"ok": False, "message": str(exc)}
            if not written:
                return {"ok": False, "message": "无有效 SpaceMouse 参数可保存"}
            _atomic_yaml_write(path, root)
            synced_install = self._sync_install_yaml("rm_spacemouse_teleop", path.name, root)
            self.invalidate_cache()
            msg = f"已写回 {path.name}" + ("（已同步 install/）" if synced_install else "")
            return {"ok": True, "path": str(path), "written": written, "synced_install": synced_install, "message": msg}

        if group == "tools":
            path = self.tools_yaml
            root = _load_yaml_dict(path)
            written = {}
            try:
                if "tcp_offsets_m" in updates and isinstance(updates["tcp_offsets_m"], dict):
                    tcp_map = root.setdefault("tcp_offsets_m", {})
                    for profile, vec in updates["tcp_offsets_m"].items():
                        coerced_vec = self._coerce_float_list(vec, f"tcp_offsets_m.{profile}", 3)
                        tcp_map[str(profile)] = coerced_vec
                        written[f"tcp_offsets_m.{profile}"] = coerced_vec
                if "screwdriver_max_run_duration_s" in updates:
                    sd = root.setdefault("screwdriver", {})
                    val_f = self._coerce_finite_float(updates["screwdriver_max_run_duration_s"], "screwdriver_max_run_duration_s")
                    if not (0.1 <= val_f <= 60.0):
                        return {"ok": False, "message": f"screwdriver.max_run_duration_s={val_f} 超出范围 [0.1, 60.0]"}
                    sd["max_run_duration_s"] = val_f
                    written["screwdriver.max_run_duration_s"] = val_f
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
                    valid_baudrates = {1200, 2400, 4800, 9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600}
                    for key, (lo, hi) in int_bounds.items():
                        if key in sd_in:
                            val_i = int(sd_in[key])
                            if not (lo <= val_i <= hi):
                                return {"ok": False, "message": f"screwdriver.{key}={val_i} 超出范围 [{lo}, {hi}]"}
                            if key == "baudrate" and val_i not in valid_baudrates:
                                return {"ok": False, "message": f"不支持的波特率 screwdriver.baudrate={val_i}"}
                            sd[key] = val_i
                            written[f"screwdriver.{key}"] = val_i
                    flt_bounds = {
                        "feed_to_rotate_delay_s": (0.0, 10.0),
                        "heartbeat_hz": (2.0, 50.0),
                        "max_run_duration_s": (0.1, 60.0),
                        "default_run_duration_s": (0.1, 60.0),
                    }
                    for key, (lo, hi) in flt_bounds.items():
                        if key in sd_in:
                            val_f = self._coerce_finite_float(sd_in[key], f"screwdriver.{key}")
                            if not (lo <= val_f <= hi):
                                return {"ok": False, "message": f"screwdriver.{key}={val_f} 超出范围 [{lo}, {hi}]"}
                            sd[key] = val_f
                            written[f"screwdriver.{key}"] = val_f
                    if "supports_reverse" in sd_in:
                        sd["supports_reverse"] = self._coerce_bool(sd_in["supports_reverse"])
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
                        val_f = self._coerce_finite_float(grp_in["empty_close_margin_mm"], "gripper_90d.empty_close_margin_mm")
                        if not (0.2 <= val_f <= 20.0):
                            return {"ok": False, "message": f"gripper_90d.empty_close_margin_mm={val_f} 超出范围 [0.2, 20.0]"}
                        grp["empty_close_margin_mm"] = val_f
                        written["gripper_90d.empty_close_margin_mm"] = val_f
            except (TypeError, ValueError) as exc:
                return {"ok": False, "message": f"参数格式非法: {exc}"}
            if not written:
                return {"ok": False, "message": "无有效工具配置参数可保存"}
            _atomic_yaml_write(path, root)
            synced_install = self._sync_install_yaml("rm_tool_manager", path.name, root)
            self.invalidate_cache()
            msg = f"已写回 {path.name}" + ("（已同步 install/，重启 tool_manager 生效）" if synced_install else "")
            return {"ok": True, "path": str(path), "written": written, "synced_install": synced_install, "message": msg}

        return {"ok": False, "message": f"未知参数分组: {group}"}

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

    def read_gravity_profiles(self) -> List[Dict[str, Any]]:
        raw = _load_yaml_dict(self.gravity_yaml)
        profiles = raw.get("profiles", {})
        if not isinstance(profiles, dict):
            profiles = {}
        # Preserve well-known order when present, plus any additional profiles in YAML
        ordered_names: List[str] = []
        for canonical in ("empty_quicklink", "suction_evs01", "gripper_90d", "screwdriver"):
            ordered_names.append(canonical)
        for key in profiles.keys():
            ks = str(key)
            if ks not in ordered_names:
                ordered_names.append(ks)
        result = []
        for name in ordered_names:
            p = profiles.get(name, {}) if isinstance(profiles.get(name), dict) else {}
            result.append(
                {
                    "name": name,
                    "calibrated": bool(p.get("calibrated", False)),
                    "residual_force_rms": float(p.get("residual_force_rms", 0.0)),
                    "residual_torque_rms": float(p.get("residual_torque_rms", 0.0)),
                    "estimated_mass_kg": float(p["estimated_mass_kg"]) if "estimated_mass_kg" in p else None,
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
                        reader = csv.DictReader(fh)
                        cnt = 0
                        for row in reader:
                            if str(row.get("role") or "").strip() == "auto_arch":
                                continue
                            if self._extract_q6(row) is not None or str(row.get("name") or "").strip():
                                cnt += 1
                        wp_count = cnt
                except Exception:
                    wp_count = None
            elif wp_yaml.is_file():
                obj = _load_yaml_dict(wp_yaml)
                wps = obj.get("waypoints", [])
                wp_count = len(wps) if isinstance(wps, list) else 0

            duration_sec = None
            num_samples = None
            saved_at = ""
            plan_stale = False
            schema_version = 1
            step_count = None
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
                    plan_stale = bool(tobj.get("plan_stale", False))
                    schema_version = int(tobj.get("schema_version", 1))
                    if isinstance(tobj.get("steps"), list):
                        step_count = len(tobj["steps"])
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
                    "plan_stale": plan_stale,
                    "schema_version": schema_version,
                    "step_count": step_count if step_count is not None else wp_count,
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

    def _validate_traj_dir(self, traj_dir: str) -> Tuple[Optional[Path], Optional[str]]:
        if not traj_dir:
            return None, "未指定轨迹目录"
        root_resolved = self.trajectories_root.resolve()
        target = Path(os.path.expanduser(traj_dir)).resolve()
        try:
            target.relative_to(root_resolved)
        except ValueError:
            return None, "轨迹目录超出允许范围"
        if not target.is_dir():
            return None, f"轨迹目录不存在: {target.name}"
        return target, None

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

    def _write_waypoints_csv_atomic(self, csv_path: Path, posed_wps: List[Dict[str, Any]]) -> None:
        fieldnames = [
            "name", "role",
            "q1", "q2", "q3", "q4", "q5", "q6",
            "x", "y", "z",
            "motion_type", "stop_at_point", "tool_action",
        ]
        rows: List[Dict[str, Any]] = []
        for wp in posed_wps:
            q_rad = wp.get("joints_rad") or wp.get("q") or [0.0] * 6
            tcp_mm = wp.get("tcp_mm") or [0.0, 0.0, 0.0]
            rows.append(
                {
                    "name": str(wp.get("name") or "wp").replace(",", "_"),
                    "role": str(wp.get("role") or "checkpoint").replace(",", "_"),
                    "q1": f"{float(q_rad[0]):.8f}",
                    "q2": f"{float(q_rad[1]):.8f}",
                    "q3": f"{float(q_rad[2]):.8f}",
                    "q4": f"{float(q_rad[3]):.8f}",
                    "q5": f"{float(q_rad[4]):.8f}",
                    "q6": f"{float(q_rad[5]):.8f}",
                    "x": f"{float(tcp_mm[0]) / 1000.0:.6f}",
                    "y": f"{float(tcp_mm[1]) / 1000.0:.6f}",
                    "z": f"{float(tcp_mm[2]) / 1000.0:.6f}",
                    "motion_type": str(wp.get("motion_type") or "joint_scurve"),
                    "stop_at_point": "1" if wp.get("stop_at_point") else "0",
                    "tool_action": str(wp.get("tool_action") or "none"),
                }
            )
        _atomic_csv_write(csv_path, fieldnames, rows)

    def plan_trajectory_dir(
        self,
        traj_dir: str,
        planner_runner: Optional[Callable[[List[str]], Tuple[int, str, str]]] = None,
        tool_profile: Optional[str] = None,
        tcp_offset_xyz: Optional[List[float]] = None,
    ) -> Dict[str, Any]:
        target, err = self._validate_traj_dir(traj_dir)
        if target is None:
            return {"ok": False, "planned": False, "message": err or "轨迹目录无效"}

        eff_profile = str(tool_profile or "").strip()
        eff_tcp: Optional[List[float]] = None
        if isinstance(tcp_offset_xyz, (list, tuple)) and len(tcp_offset_xyz) == 3:
            try:
                cand = [float(tcp_offset_xyz[i]) for i in range(3)]
                if all(math.isfinite(x) for x in cand):
                    eff_tcp = cand
            except (TypeError, ValueError):
                eff_tcp = None
        if eff_tcp is None and eff_profile:
            eff_tcp = self.get_tcp_offset_for_profile(eff_profile)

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
                        if str(row.get("role") or "").strip() == "auto_arch":
                            continue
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
            extra_args: List[str] = []
            if eff_profile:
                extra_args.extend(["--tool-profile", eff_profile])
            if eff_tcp is not None:
                extra_args.extend(["--tcp-offset", f"{eff_tcp[0]:.6f},{eff_tcp[1]:.6f},{eff_tcp[2]:.6f}"])

            if planner_runner is not None:
                cmd = ["plan_waypoints_cli", str(input_path), str(target), target.name, "rm_65_6fb.urdf", str(cfg_yaml)] + extra_args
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
                cmd.extend(extra_args)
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
                    if isinstance(meta, dict):
                        meta["plan_metrics"] = plan_metrics
                        meta["planned_at"] = time.strftime("%Y-%m-%d %H:%M:%S")
                        meta["plan_stale"] = False
                        if eff_profile:
                            meta["plan_tool_profile"] = eff_profile
                        if eff_tcp is not None:
                            meta["plan_tcp_offset_xyz"] = eff_tcp
                        _atomic_json_write(taught_json, meta)
                except Exception:
                    pass

            self.invalidate_cache()
            dur = plan_metrics.get("duration_sec", 0.0)
            nsamp = plan_metrics.get("num_samples", 0)
            return {
                "ok": True,
                "planned": True,
                "plan_stale": False,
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
        target, err = self._validate_traj_dir(traj_dir)
        if target is None:
            return {"ok": False, "message": err or "轨迹目录无效"}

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
        steps: List[Dict[str, Any]] = []
        blockly_state: Optional[Dict[str, Any]] = None
        plan_stale = False
        schema_version = 1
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
                    schema_version = int(tobj.get("schema_version", 1))
                    plan_stale = bool(tobj.get("plan_stale", False))
                    if isinstance(tobj.get("blockly_state"), dict):
                        blockly_state = tobj["blockly_state"]
                    if tobj.get("saved_at"):
                        meta["saved_at"] = tobj["saved_at"]
                    if tobj.get("planned_at"):
                        meta["planned_at"] = tobj["planned_at"]
                    if isinstance(tobj.get("plan_metrics"), dict):
                        meta["plan_metrics"] = tobj["plan_metrics"]
                        if duration_sec is None and "duration_sec" in tobj["plan_metrics"]:
                            duration_sec = float(tobj["plan_metrics"]["duration_sec"])
                    steps = steps_from_v1_doc(tobj)
                    cps_d, ep_d = derive_checkpoints_and_endpoint(steps)
                    rich_wps = list(cps_d)
                    if ep_d is not None:
                        rich_wps.append(ep_d)
            except Exception:
                pass

        if wp_csv.is_file():
            with open(wp_csv, "r", encoding="utf-8") as fh:
                reader = csv.DictReader(fh)
                wp_idx = 0
                for row in reader:
                    # Skip planner-inserted auto_arch rows when merging with taught waypoints
                    if str(row.get("role") or "").strip() == "auto_arch":
                        continue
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
                        "name": str(row.get("name") or row.get("waypoint_name") or f"wp{wp_idx + 1}"),
                        "role": str(row.get("role") or "checkpoint"),
                        "motion_type": str(row.get("motion_type") or "joint_scurve"),
                        "stop_at_point": str(row.get("stop_at_point", "0")) in ("1", "true", "True"),
                        "tool_action": str(row.get("tool_action") or "none"),
                        "q": q,
                        "joints_rad": [round(v, 8) for v in q],
                        "joints_deg": [round(math.degrees(v), 2) for v in q],
                        "tcp_mm": tcp_mm,
                    }
                    if wp_idx < len(rich_wps):
                        rw = rich_wps[wp_idx]
                        for rk in (
                            "id", "name", "skill", "motion_type", "stop_at_point",
                            "task", "tool", "tool_action", "tool_params",
                            "hold_monitor", "on_fail", "dwell_s", "approach_offset_mm",
                            "tool_snapshot",
                        ):
                            if rk in rw:
                                base_wp[rk] = rw[rk]
                    waypoints.append(normalize_checkpoint_tool_fields(base_wp))
                    wp_idx += 1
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

        if not steps and waypoints:
            steps = [normalize_step_fields(dict(wp, has_pose=True), i) for i, wp in enumerate(waypoints)]

        return {
            "ok": True,
            "name": target.name,
            "path": str(target),
            "schema_version": schema_version,
            "has_planned": planned_csv.is_file(),
            "plan_stale": plan_stale,
            "duration_sec": round(duration_sec, 2) if duration_sec is not None and math.isfinite(duration_sec) else None,
            "frames": frames,
            "waypoints": waypoints,
            "steps": steps,
            "blockly_state": blockly_state,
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
        steps: Optional[List[Dict[str, Any]]] = None,
        blockly_state: Optional[Dict[str, Any]] = None,
        tool_profile: Optional[str] = None,
        tcp_offset_xyz: Optional[List[float]] = None,
    ) -> Dict[str, Any]:
        if isinstance(steps, list) and len(steps) > 0:
            norm_steps = [normalize_step_fields(s, idx) for idx, s in enumerate(steps) if isinstance(s, dict)]
            norm_cps, norm_ep = derive_checkpoints_and_endpoint(norm_steps)
        else:
            norm_steps = []
            for idx, cp in enumerate(checkpoints or []):
                if isinstance(cp, dict):
                    item = dict(cp)
                    item.setdefault("role", "checkpoint")
                    item.setdefault("has_pose", True)
                    norm_steps.append(normalize_step_fields(item, idx))
            if isinstance(endpoint, dict):
                item = dict(endpoint)
                item["role"] = "end"
                item.setdefault("has_pose", True)
                norm_steps.append(normalize_step_fields(item, len(norm_steps)))
            norm_cps, norm_ep = derive_checkpoints_and_endpoint(norm_steps)

        if not norm_steps:
            return {"ok": False, "planned": False, "message": "当前没有已标定的步骤/检查点或终点可保存"}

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

        posed_wps = list(norm_cps)
        if norm_ep is not None:
            posed_wps.append(norm_ep)

        self._write_waypoints_csv_atomic(out_dir / "waypoints_data.csv", posed_wps)

        can_plan = _can_plan_steps(norm_steps, posed_wps)
        # Remove stale planned CSV if the task cannot be planned yet
        planned_csv = out_dir / "planned_trajectory_data.csv"
        if not can_plan and planned_csv.is_file():
            try:
                planned_csv.unlink()
            except OSError:
                pass

        meta: Dict[str, Any] = {
            "schema_version": 2,
            "session_name": safe_name,
            "saved_at": time.strftime("%Y-%m-%d %H:%M:%S"),
            "plan_stale": True,
            "blockly_state": blockly_state if isinstance(blockly_state, dict) else None,
            "steps": norm_steps,
            "checkpoints": norm_cps,
            "endpoint": norm_ep,
        }
        _atomic_json_write(out_dir / "taught_waypoints.json", meta)
        self.invalidate_cache()

        planned = False
        plan_metrics: Optional[Dict[str, Any]] = None
        msg = f"已保存 {len(posed_wps)} 个标定点（共 {len(norm_steps)} 步）到 {out_dir.name}"
        if auto_plan and can_plan:
            pres = self.plan_trajectory_dir(
                str(out_dir),
                planner_runner=planner_runner,
                tool_profile=tool_profile,
                tcp_offset_xyz=tcp_offset_xyz,
            )
            if pres.get("ok"):
                planned = True
                plan_metrics = pres.get("plan_metrics")
                dur = (plan_metrics or {}).get("duration_sec", 0.0)
                nsamp = (plan_metrics or {}).get("num_samples", 0)
                msg = f"已保存并完成规划：{out_dir.name}（{len(posed_wps)} 点 / {nsamp} 帧 / {float(dur):.2f}s）"
            else:
                msg = f"已保存 {len(posed_wps)} 个点位到 {out_dir.name}（但规划未完成: {pres.get('message', '')}）"
        elif auto_plan and not can_plan:
            msg = f"已保存 {len(posed_wps)} 个姿态点到 {out_dir.name}（至少需要 2 个姿态点才能生成规划轨迹 CSV）"

        return {
            "ok": True,
            "planned": planned,
            "plan_stale": not planned,
            "plan_metrics": plan_metrics,
            "dir": str(out_dir),
            "name": safe_name,
            "count": len(posed_wps),
            "step_count": len(norm_steps),
            "steps": norm_steps,
            "message": msg,
        }

    def save_trajectory_steps(
        self,
        traj_dir: str,
        steps: List[Dict[str, Any]],
        blockly_state: Optional[Dict[str, Any]] = None,
        replan: bool = False,
        planner_runner: Optional[Callable[[List[str]], Tuple[int, str, str]]] = None,
        tool_profile: Optional[str] = None,
        tcp_offset_xyz: Optional[List[float]] = None,
    ) -> Dict[str, Any]:
        target, err = self._validate_traj_dir(traj_dir)
        if target is None:
            return {"ok": False, "message": err or "轨迹目录无效"}
        if not isinstance(steps, list):
            return {"ok": False, "message": "steps 必须是数组"}

        norm_steps = [normalize_step_fields(s, idx) for idx, s in enumerate(steps) if isinstance(s, dict)]
        norm_cps, norm_ep = derive_checkpoints_and_endpoint(norm_steps)
        posed_wps = list(norm_cps)
        if norm_ep is not None:
            posed_wps.append(norm_ep)

        taught_json = target / "taught_waypoints.json"
        existing: Dict[str, Any] = {}
        if taught_json.is_file():
            try:
                loaded = json.loads(taught_json.read_text(encoding="utf-8"))
                if isinstance(loaded, dict):
                    existing = loaded
            except Exception:
                existing = {}

        doc: Dict[str, Any] = {
            "schema_version": 2,
            "session_name": str(existing.get("session_name") or target.name),
            "saved_at": time.strftime("%Y-%m-%d %H:%M:%S"),
            "plan_stale": True,
            "blockly_state": blockly_state if isinstance(blockly_state, dict) else existing.get("blockly_state"),
            "steps": norm_steps,
            "checkpoints": norm_cps,
            "endpoint": norm_ep,
        }
        can_plan = _can_plan_steps(norm_steps, posed_wps)
        if "plan_metrics" in existing and can_plan:
            doc["plan_metrics"] = existing["plan_metrics"]
        if "planned_at" in existing and can_plan:
            doc["planned_at"] = existing["planned_at"]

        self._write_waypoints_csv_atomic(target / "waypoints_data.csv", posed_wps)
        planned_csv = target / "planned_trajectory_data.csv"
        if not can_plan and planned_csv.is_file():
            try:
                planned_csv.unlink()
            except OSError:
                pass

        _atomic_json_write(taught_json, doc)
        self.invalidate_cache()

        planned = False
        plan_metrics = None
        msg = f"已保存 {len(norm_steps)} 个步骤到 {target.name}（待重新规划）"
        if replan and can_plan:
            pres = self.plan_trajectory_dir(
                str(target),
                planner_runner=planner_runner,
                tool_profile=tool_profile,
                tcp_offset_xyz=tcp_offset_xyz,
            )
            if pres.get("ok"):
                planned = True
                plan_metrics = pres.get("plan_metrics")
                msg = pres.get("message", f"已保存并重新规划 {target.name}")
            else:
                msg = f"已保存步骤到 {target.name}，但重新规划失败: {pres.get('message', '')}"
        elif replan and not can_plan:
            msg = f"已保存 {len(norm_steps)} 个步骤到 {target.name}（姿态点不足 2 个，无法规划）"

        return {
            "ok": True,
            "dir": str(target),
            "name": target.name,
            "step_count": len(norm_steps),
            "waypoint_count": len(posed_wps),
            "steps": norm_steps,
            "plan_stale": not planned,
            "planned": planned,
            "plan_metrics": plan_metrics,
            "message": msg,
        }

    def update_trajectory_waypoint(
        self,
        traj_dir: str,
        index: int,
        updates: Dict[str, Any],
    ) -> Dict[str, Any]:
        target, err = self._validate_traj_dir(traj_dir)
        if target is None:
            return {"ok": False, "message": err or "轨迹目录无效"}

        taught_json = target / "taught_waypoints.json"
        wp_csv = target / "waypoints_data.csv"
        doc: Dict[str, Any]
        if taught_json.is_file():
            doc = json.loads(taught_json.read_text(encoding="utf-8"))
            if not isinstance(doc, dict):
                doc = {}
        else:
            doc = {
                "schema_version": 2,
                "session_name": target.name,
                "saved_at": time.strftime("%Y-%m-%d %H:%M:%S"),
                "plan_stale": False,
                "blockly_state": None,
                "checkpoints": [],
                "endpoint": None,
            }
            if wp_csv.is_file():
                synth: List[Dict[str, Any]] = []
                with open(wp_csv, "r", encoding="utf-8") as fh:
                    reader = csv.DictReader(fh)
                    for i, row in enumerate(reader):
                        if str(row.get("role") or "").strip() == "auto_arch":
                            continue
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
                        synth.append(normalize_step_fields({
                            "name": str(row.get("name") or f"wp{i + 1}"),
                            "role": str(row.get("role") or "checkpoint"),
                            "has_pose": True,
                            "motion_type": str(row.get("motion_type") or "joint_scurve"),
                            "stop_at_point": str(row.get("stop_at_point", "0")) in ("1", "true", "True"),
                            "tool_action": str(row.get("tool_action") or "none"),
                            "joints_rad": q,
                            "joints_deg": [round(math.degrees(v), 3) for v in q],
                            "tcp_mm": tcp_mm,
                        }, i))
                cps_s, ep_s = derive_checkpoints_and_endpoint(synth)
                doc["steps"] = synth
                doc["checkpoints"] = cps_s
                doc["endpoint"] = ep_s

        steps = steps_from_v1_doc(doc)
        posed_indices = [i for i, st in enumerate(steps) if st.get("has_pose")]
        idx = int(index)
        if idx < 0 or idx >= len(posed_indices):
            return {"ok": False, "message": f"检查点索引越界: {idx}"}

        step_pos = posed_indices[idx]
        cur = dict(steps[step_pos])
        allowed = (
            "name", "skill", "motion_type", "stop_at_point", "task", "tool",
            "tool_action", "tool_params", "hold_monitor", "on_fail",
            "dwell_s", "approach_offset_mm", "tool_snapshot",
        )
        for k in allowed:
            if k in updates:
                cur[k] = updates[k]
        norm_wp = normalize_step_fields(cur, step_pos)
        steps[step_pos] = norm_wp
        cps, ep = derive_checkpoints_and_endpoint(steps)

        doc["schema_version"] = 2
        doc["steps"] = steps
        doc["checkpoints"] = cps
        doc["endpoint"] = ep
        if any(k in updates for k in ("motion_type", "stop_at_point", "tool_action", "dwell_s", "approach_offset_mm")):
            doc["plan_stale"] = True
        _atomic_json_write(taught_json, doc)

        # Keep waypoints_data.csv tool_action / stop_at_point / name in sync (skipping auto_arch rows)
        if wp_csv.is_file():
            try:
                with open(wp_csv, "r", encoding="utf-8", newline="") as fh:
                    reader = csv.DictReader(fh)
                    fieldnames = list(reader.fieldnames or [])
                    rows = list(reader)
                non_arch_indices = [
                    ri for ri, r in enumerate(rows)
                    if str(r.get("role") or "").strip() != "auto_arch"
                ]
                if idx < len(non_arch_indices) and fieldnames:
                    ri = non_arch_indices[idx]
                    if "name" in fieldnames:
                        rows[ri]["name"] = str(norm_wp.get("name", rows[ri].get("name", "")))
                    if "tool_action" in fieldnames:
                        rows[ri]["tool_action"] = str(norm_wp.get("tool_action", "none"))
                    if "stop_at_point" in fieldnames:
                        rows[ri]["stop_at_point"] = "1" if norm_wp.get("stop_at_point") else "0"
                    if "motion_type" in fieldnames:
                        rows[ri]["motion_type"] = str(norm_wp.get("motion_type", "joint_scurve"))
                    _atomic_csv_write(wp_csv, fieldnames, rows)
            except Exception:
                pass

        self.invalidate_cache()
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
