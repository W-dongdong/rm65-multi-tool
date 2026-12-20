"""Managed subprocess launcher/stopper for RM65-6F ROS 2 modules."""

from collections import deque
import os
from pathlib import Path
import signal
import subprocess
import threading
import time
from typing import Any, Dict, List, Optional

from rm_debug_ui.yaml_store import resolve_repo_root


class ManagedProcess:
    """Single ROS 2 launch subprocess with process-group lifecycle and log ring buffer."""

    def __init__(self, name: str, cmd: List[str], max_log_lines: int = 200):
        self.name = name
        self.cmd = list(cmd)
        self.proc: Optional[subprocess.Popen] = None
        self.started_at: Optional[float] = None
        self.exit_code: Optional[int] = None
        self.logs: deque = deque(maxlen=max_log_lines)
        self._lock = threading.Lock()
        self._reader: Optional[threading.Thread] = None

    @staticmethod
    def _group_alive(pgid: int) -> bool:
        try:
            os.killpg(pgid, 0)
            return True
        except ProcessLookupError:
            return False
        except PermissionError:
            return True

    def is_running(self) -> bool:
        with self._lock:
            proc = self.proc
            if proc is None:
                return False
            rc = proc.poll()
            if rc is not None:
                self.exit_code = rc
                return False
            return True

    def start(self, env: Optional[Dict[str, str]] = None) -> Dict[str, Any]:
        with self._lock:
            if self.proc is not None:
                rc = self.proc.poll()
                if rc is None:
                    return {"ok": False, "message": f"{self.name} 已在运行 (pid={self.proc.pid})"}
                self.exit_code = rc
            self.logs.clear()
            self.exit_code = None
            self.started_at = time.time()
            run_env = dict(os.environ if env is None else env)
            run_env["PYTHONUNBUFFERED"] = "1"
            try:
                proc = subprocess.Popen(
                    self.cmd,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT,
                    text=True,
                    bufsize=1,
                    preexec_fn=os.setsid,
                    env=run_env,
                )
            except Exception as exc:
                self.exit_code = -1
                return {"ok": False, "message": f"启动 {self.name} 失败: {exc}"}
            self.proc = proc
            reader = threading.Thread(target=self._drain_output, args=(proc,), daemon=True)
            self._reader = reader
            reader.start()
            return {"ok": True, "pid": proc.pid, "message": f"{self.name} 已启动 (pid={proc.pid})"}

    def _drain_output(self, proc: subprocess.Popen) -> None:
        if proc.stdout is None:
            return
        try:
            for line in proc.stdout:
                with self._lock:
                    self.logs.append(line.rstrip("\n"))
        except Exception:
            pass
        finally:
            rc = proc.poll()
            if rc is not None:
                with self._lock:
                    if self.proc is proc:
                        self.exit_code = rc

    def stop(self, sigint_timeout: float = 3.0) -> Dict[str, Any]:
        with self._lock:
            proc = self.proc
            if proc is None:
                return {"ok": True, "message": f"{self.name} 未运行"}
            pid = proc.pid
            rc = proc.poll()
            if rc is not None:
                self.exit_code = rc
                # Even if the direct launcher exited, check if its process group has orphans
                try:
                    pgid = os.getpgid(pid)
                except ProcessLookupError:
                    return {"ok": True, "message": f"{self.name} 已退出 (code={rc})"}
                if not self._group_alive(pgid):
                    return {"ok": True, "message": f"{self.name} 已退出 (code={rc})"}
            else:
                try:
                    pgid = os.getpgid(pid)
                except ProcessLookupError:
                    self.exit_code = proc.poll()
                    return {"ok": True, "message": f"{self.name} 已退出"}

        # Escalate SIGINT -> SIGTERM -> SIGKILL monitoring the entire process group
        stages = (
            (signal.SIGINT, float(sigint_timeout)),
            (signal.SIGTERM, 2.5),
            (signal.SIGKILL, 1.5),
        )
        for sig, wait_s in stages:
            try:
                os.killpg(pgid, sig)
            except ProcessLookupError:
                with self._lock:
                    self.exit_code = proc.poll()
                return {"ok": True, "message": f"{self.name} 已停止 (sig={sig.name}, code={self.exit_code})"}

            deadline = time.monotonic() + wait_s
            while time.monotonic() < deadline:
                rc = proc.poll()
                if rc is not None:
                    with self._lock:
                        self.exit_code = rc
                    if not self._group_alive(pgid):
                        return {"ok": True, "message": f"{self.name} 已停止 (sig={sig.name}, code={rc})"}
                time.sleep(0.05)

        final_rc = proc.poll()
        with self._lock:
            self.exit_code = final_rc
        group_still_alive = self._group_alive(pgid)
        if group_still_alive:
            return {
                "ok": False,
                "message": f"{self.name} 进程组 {pgid} 未能完全退出 (code={final_rc})",
            }
        return {"ok": True, "message": f"{self.name} 已强制停止 (code={final_rc})"}

    def status(self) -> Dict[str, Any]:
        with self._lock:
            proc = self.proc
            running = False
            pid = None
            if proc is not None:
                rc = proc.poll()
                if rc is not None:
                    self.exit_code = rc
                else:
                    running = True
                    pid = proc.pid
            return {
                "name": self.name,
                "running": running,
                "pid": pid,
                "exit_code": self.exit_code,
                "cmd": " ".join(self.cmd),
                "started_at": self.started_at if running else None,
                "log_count": len(self.logs),
            }

    def get_logs(self, tail: int = 120) -> List[str]:
        with self._lock:
            items = list(self.logs)
        if tail > 0 and len(items) > tail:
            return items[-tail:]
        return items


class ProcessManager:
    """Registry for all ROS 2 modules manageable from the Web Debug UI."""

    def __init__(
        self,
        recordings_root: Optional[str] = None,
        trajectories_root: Optional[str] = None,
        robot_ip: str = "192.168.1.18",
        robot_port: int = 8080,
        workspace_src_dir: Optional[str] = None,
    ):
        self._lock = threading.Lock()
        self._module_locks: Dict[str, threading.Lock] = {}
        self._procs: Dict[str, ManagedProcess] = {}
        repo_root = resolve_repo_root(ws_src_hint=workspace_src_dir or "")
        self._workspace_src_dir = (
            os.path.expanduser(workspace_src_dir)
            if workspace_src_dir
            else str(repo_root / "rm_screw_ws" / "src")
        )
        self._recordings_root = (
            os.path.expanduser(recordings_root)
            if recordings_root
            else str(repo_root / "data_recording")
        )
        self._trajectories_root = (
            os.path.expanduser(trajectories_root)
            if trajectories_root
            else str(repo_root / "trajectories_recording")
        )
        self._robot_ip = str(robot_ip or "192.168.1.18").strip()
        self._robot_port = int(robot_port or 8080)
        self._last_udp_cycle_ms = 5
        self._known_modules = [
            "rm_driver",
            "data_recorder",
            "cameras",
            "tool_manager",
            "spacenav",
            "spacemouse",
            "orchestrator",
        ]

    def _get_module_lock(self, name: str) -> threading.Lock:
        with self._lock:
            lk = self._module_locks.get(name)
            if lk is None:
                lk = threading.Lock()
                self._module_locks[name] = lk
            return lk

    @staticmethod
    def _resolve_rm_driver_config(workspace_src_dir: Optional[str] = None) -> str:
        try:
            from ament_index_python.packages import get_package_share_directory
            cand = os.path.join(
                get_package_share_directory("rm_data_recorder"),
                "config",
                "rm_65_driver_config.yaml",
            )
            if os.path.isfile(cand):
                return cand
        except Exception:
            pass
        repo_root = resolve_repo_root(ws_src_hint=workspace_src_dir or "")
        return str(repo_root / "rm_screw_ws" / "src" / "rm_data_recorder" / "config" / "rm_65_driver_config.yaml")

    @staticmethod
    def _resolve_gravity_params_file(workspace_src_dir: Optional[str] = None) -> Optional[str]:
        if workspace_src_dir:
            cand_src = Path(os.path.expanduser(workspace_src_dir)) / "rm_data_recorder" / "config" / "gravity_comp_params.yaml"
            if cand_src.is_file():
                return str(cand_src)
        try:
            from ament_index_python.packages import get_package_share_directory
            cand = os.path.join(
                get_package_share_directory("rm_data_recorder"),
                "config",
                "gravity_comp_params.yaml",
            )
            if os.path.isfile(cand):
                return cand
        except Exception:
            pass
        repo_root = resolve_repo_root(ws_src_hint=workspace_src_dir or "")
        cand_fb = repo_root / "rm_screw_ws" / "src" / "rm_data_recorder" / "config" / "gravity_comp_params.yaml"
        if cand_fb.is_file():
            return str(cand_fb)
        return None

    @staticmethod
    def build_launch_cmd(
        module_name: str,
        options: Optional[Dict[str, Any]] = None,
        recordings_root: Optional[str] = None,
        trajectories_root: Optional[str] = None,
        robot_ip: Optional[str] = None,
        robot_port: Optional[int] = None,
        workspace_src_dir: Optional[str] = None,
        udp_cycle_ms: int = 5,
    ) -> List[str]:
        opts = options or {}
        if module_name == "rm_driver":
            raw_cycle = opts.get("udp_cycle_ms", udp_cycle_ms)
            try:
                cycle_val = int(raw_cycle)
            except (TypeError, ValueError) as exc:
                raise ValueError(f"非法 udp_cycle_ms: {raw_cycle}") from exc
            if cycle_val not in (5, 10, 20):
                raise ValueError(f"udp_cycle_ms 仅支持 5 / 10 / 20 ms，收到: {cycle_val}")
            cfg_path = ProcessManager._resolve_rm_driver_config(workspace_src_dir)
            cmd = [
                "ros2",
                "run",
                "rm_driver",
                "rm_driver",
                "--ros-args",
                "-r",
                "__node:=rm_driver",
                "--params-file",
                cfg_path,
                "-p",
                f"udp_cycle:={cycle_val}",
            ]
            eff_ip = str(opts.get("robot_ip") or robot_ip or "").strip()
            if eff_ip:
                cmd.extend(["-p", f"arm_ip:={eff_ip}"])
            eff_port = opts.get("robot_port", robot_port)
            if eff_port is not None:
                try:
                    cmd.extend(["-p", f"tcp_port:={int(eff_port)}"])
                except (TypeError, ValueError):
                    pass
            return cmd

        if module_name == "tool_manager":
            transport = str(opts.get("transport_mode", "mock")).strip()
            if transport not in ("mock", "rm_driver", "serial_rtu"):
                raise ValueError(f"非法 transport_mode: {transport}")
            cmd = [
                "ros2",
                "launch",
                "rm_tool_manager",
                "tool_manager.launch.py",
                f"transport_mode:={transport}",
            ]
            if opts.get("serial_port"):
                cmd.append(f"serial_port:={str(opts['serial_port']).strip()}")
            if opts.get("controller_type") in (3, 4, "3", "4"):
                cmd.append(f"controller_type:={int(opts['controller_type'])}")
            return cmd

        if module_name == "orchestrator":
            cmd = [
                "ros2",
                "launch",
                "rm_task_orchestrator",
                "trajectory_orchestrator.launch.py",
            ]
            if trajectories_root:
                cmd.append(f"output_root_dir:={os.path.expanduser(trajectories_root)}")
            return cmd

        if module_name == "data_recorder":
            enable_aggregator = "true" if opts.get("enable_aggregator", True) else "false"
            enable_depth = "true" if opts.get("enable_depth", False) else "false"
            recorder_mode = str(opts.get("recorder_mode", "folder")).strip().lower()
            if recorder_mode not in ("folder", "mcap"):
                recorder_mode = "folder"
            raw_cycle = opts.get("udp_cycle_ms", udp_cycle_ms)
            try:
                eff_cycle = int(raw_cycle)
                if eff_cycle not in (5, 10, 20):
                    eff_cycle = int(udp_cycle_ms)
            except (TypeError, ValueError):
                eff_cycle = int(udp_cycle_ms)
            cmd = [
                "ros2",
                "launch",
                "rm_data_recorder",
                "data_recorder.launch.py",
                "enable_driver:=false",
                f"enable_aggregator:={enable_aggregator}",
                f"recorder_mode:={recorder_mode}",
                f"enable_depth:={enable_depth}",
                f"udp_cycle_ms:={eff_cycle}",
            ]
            rec_root = recordings_root
            if rec_root:
                cmd.append(f"output_root_dir:={os.path.expanduser(rec_root)}")
            grav_file = opts.get("gravity_params_file") or ProcessManager._resolve_gravity_params_file(workspace_src_dir)
            if grav_file:
                cmd.append(f"gravity_params_file:={os.path.expanduser(str(grav_file))}")
            return cmd

        if module_name == "spacenav":
            return [
                "ros2",
                "launch",
                "rm_spacemouse_teleop",
                "spacemouse_teleop.launch.py",
                "enable_spacenavd:=true",
                "enable_spacenav:=true",
                "enable_teleop:=false",
            ]

        if module_name == "spacemouse":
            enable_spacenav = "true" if opts.get("enable_spacenav", True) else "false"
            enable_spacenavd = "true" if opts.get("enable_spacenavd", True) else "false"
            return [
                "ros2",
                "launch",
                "rm_spacemouse_teleop",
                "spacemouse_teleop.launch.py",
                f"enable_spacenavd:={enable_spacenavd}",
                f"enable_spacenav:={enable_spacenav}",
                "enable_teleop:=true",
            ]

        if module_name == "cameras":
            enable_depth = "true" if opts.get("enable_depth", False) else "false"
            return [
                "ros2",
                "launch",
                "rm_data_recorder",
                "cameras.launch.py",
                f"enable_depth:={enable_depth}",
            ]

        raise ValueError(f"未知模块名: {module_name}")

    def start(self, name: str, options: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
        mod_lock = self._get_module_lock(name)
        with mod_lock:
            opts = dict(options or {})
            with self._lock:
                existing = self._procs.get(name)
                sn_proc = self._procs.get("spacenav")
                sm_proc = self._procs.get("spacemouse")
                dr_proc = self._procs.get("data_recorder")
                last_cycle = self._last_udp_cycle_ms

            if existing is not None and existing.is_running():
                st = existing.status()
                return {"ok": False, "message": f"{name} 已在运行 (pid={st['pid']})"}

            # Guard against duplicate spacenav_node instances
            if name == "spacenav":
                if sm_proc is not None and sm_proc.is_running() and "enable_spacenav:=false" not in sm_proc.cmd:
                    return {
                        "ok": True,
                        "already_connected": True,
                        "message": "SpaceMouse 已随遥操作节点连接运行中",
                    }
            if name == "spacemouse":
                if sn_proc is not None and sn_proc.is_running():
                    opts["enable_spacenav"] = False
                    opts["enable_spacenavd"] = False

            # Guard against duplicate rm_driver instances (UDP port 8089 conflict)
            if name == "rm_driver":
                if dr_proc is not None and dr_proc.is_running() and "enable_driver:=true" in dr_proc.cmd:
                    return {
                        "ok": False,
                        "message": "data_recorder 已带驱动运行 (enable_driver:=true)，请先停止或改为不含驱动模式",
                    }
            if name == "data_recorder" and opts.get("enable_driver", False):
                return {
                    "ok": False,
                    "message": "机械臂驱动请通过『机械臂底层驱动 (rm_driver)』开关单独启停",
                }

            try:
                cmd = self.build_launch_cmd(
                    name,
                    opts,
                    recordings_root=self._recordings_root,
                    trajectories_root=self._trajectories_root,
                    robot_ip=self._robot_ip,
                    robot_port=self._robot_port,
                    workspace_src_dir=self._workspace_src_dir,
                    udp_cycle_ms=last_cycle,
                )
            except Exception as exc:
                return {"ok": False, "message": str(exc)}

            mp = ManagedProcess(name, cmd)
            # Start outside global self._lock!
            res = mp.start()
            if res.get("ok"):
                with self._lock:
                    self._procs[name] = mp
                    if name == "rm_driver":
                        try:
                            c = int(opts.get("udp_cycle_ms", last_cycle))
                            if c in (5, 10, 20):
                                self._last_udp_cycle_ms = c
                        except (TypeError, ValueError):
                            pass
            return res

    def _sigint_timeout_for(self, name: str) -> float:
        if name == "data_recorder":
            return 12.0
        return 3.0

    def stop(self, name: str, clear_cache: bool = True) -> Dict[str, Any]:
        mod_lock = self._get_module_lock(name)
        with mod_lock:
            with self._lock:
                if name == "spacenav":
                    sm = self._procs.get("spacemouse")
                else:
                    sm = None
                mp = self._procs.get(name)

            if name == "spacenav" and sm is not None and sm.is_running():
                return {
                    "ok": False,
                    "message": "SpaceMouse 遥操作正在运行，请先关闭遥操作再断开 SpaceMouse 连接",
                }

            if mp is None:
                if name == "spacenav":
                    try:
                        subprocess.run(
                            ["sudo", "-n", "systemctl", "stop", "spacenavd"],
                            stdout=subprocess.DEVNULL,
                            stderr=subprocess.DEVNULL,
                            timeout=3.0,
                        )
                    except Exception:
                        pass
                return {"ok": True, "cache_cleared": True, "message": f"{name} 未在托管运行（进程缓存已清空）"}

            # Stop outside global self._lock!
            res = mp.stop(sigint_timeout=self._sigint_timeout_for(name))

            if name == "spacenav" and not mp.is_running():
                try:
                    subprocess.run(
                        ["sudo", "-n", "systemctl", "stop", "spacenavd"],
                        stdout=subprocess.DEVNULL,
                        stderr=subprocess.DEVNULL,
                        timeout=3.0,
                    )
                except Exception:
                    pass
            if clear_cache and res.get("ok") and not mp.is_running():
                with mp._lock:
                    mp.logs.clear()
                with self._lock:
                    if self._procs.get(name) is mp:
                        self._procs.pop(name, None)
                res["cache_cleared"] = True
                res["message"] = f"{res.get('message', '')}，已清理进程缓存"
            return res

    def stop_all(self) -> None:
        with self._lock:
            items = list(self._procs.items())
        for name, mp in items:
            if mp.is_running():
                mp.stop(sigint_timeout=self._sigint_timeout_for(name))
            with mp._lock:
                mp.logs.clear()
        with self._lock:
            self._procs.clear()

    def get_logs(self, name: str, tail: int = 120) -> List[str]:
        with self._lock:
            mp = self._procs.get(name)
        if mp is None:
            return []
        return mp.get_logs(tail=tail)

    def statuses(self) -> Dict[str, Dict[str, Any]]:
        with self._lock:
            procs_copy = {name: self._procs.get(name) for name in self._known_modules}
        out: Dict[str, Dict[str, Any]] = {}
        for name, mp in procs_copy.items():
            if mp is None:
                out[name] = {
                    "name": name,
                    "running": False,
                    "pid": None,
                    "exit_code": None,
                    "cmd": "",
                    "started_at": None,
                    "log_count": 0,
                }
            else:
                out[name] = mp.status()
        return out
