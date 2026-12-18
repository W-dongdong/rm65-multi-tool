"""Managed subprocess launcher/stopper for RM65-6F ROS 2 modules."""

from collections import deque
import os
import signal
import subprocess
import threading
import time
from typing import Any, Dict, List, Optional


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

    def is_running(self) -> bool:
        if self.proc is None:
            return False
        rc = self.proc.poll()
        if rc is not None:
            self.exit_code = rc
            return False
        return True

    def start(self, env: Optional[Dict[str, str]] = None) -> Dict[str, Any]:
        if self.is_running():
            return {"ok": False, "message": f"{self.name} 已在运行 (pid={self.proc.pid})"}
        self.logs.clear()
        self.exit_code = None
        self.started_at = time.time()
        run_env = dict(os.environ if env is None else env)
        run_env["PYTHONUNBUFFERED"] = "1"
        try:
            self.proc = subprocess.Popen(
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

        self._reader = threading.Thread(target=self._drain_output, daemon=True)
        self._reader.start()
        return {"ok": True, "pid": self.proc.pid, "message": f"{self.name} 已启动 (pid={self.proc.pid})"}

    def _drain_output(self) -> None:
        proc = self.proc
        if proc is None or proc.stdout is None:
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
                self.exit_code = rc

    def stop(self, sigint_timeout: float = 3.0) -> Dict[str, Any]:
        if self.proc is None:
            return {"ok": True, "message": f"{self.name} 未运行"}
        if not self.is_running():
            return {"ok": True, "message": f"{self.name} 已退出 (code={self.exit_code})"}

        pid = self.proc.pid
        try:
            pgid = os.getpgid(pid)
        except ProcessLookupError:
            self.exit_code = self.proc.poll()
            return {"ok": True, "message": f"{self.name} 已退出"}

        for sig, wait_s in (
            (signal.SIGINT, sigint_timeout),
            (signal.SIGTERM, 2.0),
            (signal.SIGKILL, 1.0),
        ):
            try:
                os.killpg(pgid, sig)
            except ProcessLookupError:
                break
            deadline = time.time() + wait_s
            while time.time() < deadline:
                rc = self.proc.poll()
                if rc is not None:
                    self.exit_code = rc
                    return {"ok": True, "message": f"{self.name} 已停止 (sig={sig.name}, code={rc})"}
                time.sleep(0.05)

        self.exit_code = self.proc.poll()
        return {"ok": True, "message": f"{self.name} 已强制停止 (code={self.exit_code})"}

    def status(self) -> Dict[str, Any]:
        running = self.is_running()
        return {
            "name": self.name,
            "running": running,
            "pid": self.proc.pid if (self.proc is not None and running) else None,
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

    def __init__(self):
        self._lock = threading.Lock()
        self._procs: Dict[str, ManagedProcess] = {}
        self._known_modules = [
            "tool_manager",
            "orchestrator",
            "data_recorder",
            "spacemouse",
            "cameras",
        ]

    @staticmethod
    def build_launch_cmd(module_name: str, options: Optional[Dict[str, Any]] = None) -> List[str]:
        opts = options or {}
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
            return [
                "ros2",
                "launch",
                "rm_task_orchestrator",
                "trajectory_orchestrator.launch.py",
            ]

        if module_name == "data_recorder":
            enable_driver = "true" if opts.get("enable_driver", False) else "false"
            enable_depth = "true" if opts.get("enable_depth", False) else "false"
            recorder_mode = str(opts.get("recorder_mode", "folder")).strip().lower()
            if recorder_mode not in ("folder", "mcap"):
                recorder_mode = "folder"
            return [
                "ros2",
                "launch",
                "rm_data_recorder",
                "data_recorder.launch.py",
                f"enable_driver:={enable_driver}",
                "enable_aggregator:=true",
                f"recorder_mode:={recorder_mode}",
                f"enable_depth:={enable_depth}",
            ]

        if module_name == "spacemouse":
            return [
                "ros2",
                "launch",
                "rm_spacemouse_teleop",
                "spacemouse_teleop.launch.py",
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
        with self._lock:
            existing = self._procs.get(name)
            if existing is not None and existing.is_running():
                return {"ok": False, "message": f"{name} 已在运行 (pid={existing.proc.pid})"}
            try:
                cmd = self.build_launch_cmd(name, options)
            except Exception as exc:
                return {"ok": False, "message": str(exc)}
            mp = ManagedProcess(name, cmd)
            res = mp.start()
            if res.get("ok"):
                self._procs[name] = mp
            return res

    def stop(self, name: str) -> Dict[str, Any]:
        with self._lock:
            mp = self._procs.get(name)
        if mp is None:
            return {"ok": True, "message": f"{name} 未在托管运行"}
        return mp.stop()

    def stop_all(self) -> None:
        with self._lock:
            items = list(self._procs.values())
        for mp in items:
            if mp.is_running():
                mp.stop()

    def get_logs(self, name: str, tail: int = 120) -> List[str]:
        with self._lock:
            mp = self._procs.get(name)
        if mp is None:
            return []
        return mp.get_logs(tail=tail)

    def statuses(self) -> Dict[str, Dict[str, Any]]:
        out: Dict[str, Dict[str, Any]] = {}
        with self._lock:
            for name in self._known_modules:
                mp = self._procs.get(name)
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
