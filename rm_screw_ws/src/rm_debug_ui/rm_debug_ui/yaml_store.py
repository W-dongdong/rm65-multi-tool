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
                    waypoints.append(
                        {
                            "name": str(row.get("name") or row.get("waypoint_name") or f"wp{i + 1}"),
                            "role": str(row.get("role") or "checkpoint"),
                            "motion_type": str(row.get("motion_type") or "joint_scurve"),
                            "tool_action": str(row.get("tool_action") or "none"),
                            "q": q,
                            "joints_deg": [round(math.degrees(v), 2) for v in q],
                            "tcp_mm": tcp_mm,
                        }
                    )
        elif taught_json.is_file():
            try:
                tobj = json.loads(taught_json.read_text(encoding="utf-8"))
                raw_list = list(tobj.get("checkpoints") or [])
                if isinstance(tobj.get("endpoint"), dict):
                    raw_list.append(tobj["endpoint"])
                for i, wp in enumerate(raw_list):
                    q_raw = wp.get("joints_rad") or wp.get("q")
                    if isinstance(q_raw, list) and len(q_raw) >= 6:
                        q = [float(v) for v in q_raw[:6]]
                        waypoints.append(
                            {
                                "name": str(wp.get("name") or f"wp{i + 1}"),
                                "role": str(wp.get("role") or "checkpoint"),
                                "motion_type": str(wp.get("motion_type") or "joint_scurve"),
                                "tool_action": str(wp.get("tool_action") or "none"),
                                "q": q,
                                "joints_deg": [round(math.degrees(v), 2) for v in q],
                                "tcp_mm": wp.get("tcp_mm"),
                            }
                        )
            except Exception:
                pass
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

        meta = {
            "session_name": safe_name,
            "saved_at": time.strftime("%Y-%m-%d %H:%M:%S"),
            "checkpoints": list(checkpoints or []),
            "endpoint": dict(endpoint) if isinstance(endpoint, dict) else None,
        }
        (out_dir / "taught_waypoints.json").write_text(
            json.dumps(meta, ensure_ascii=False, indent=2) + "\n",
            encoding="utf-8",
        )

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
