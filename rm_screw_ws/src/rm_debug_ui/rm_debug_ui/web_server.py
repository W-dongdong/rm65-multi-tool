"""Zero-dependency stdlib ThreadingHTTPServer + SSE streaming API."""

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import time
from typing import Any, Dict
from urllib.parse import parse_qs, urlparse

from rm_debug_ui.ros_bridge import sanitize_json


def _json_bytes(obj: Any) -> bytes:
    return json.dumps(sanitize_json(obj), ensure_ascii=False, allow_nan=False).encode("utf-8")


def create_http_server(
    host: str,
    port: int,
    bridge: Any,
    process_manager: Any,
    yaml_store: Any,
    index_html_path: Path,
) -> ThreadingHTTPServer:
    html_bytes = index_html_path.read_bytes()

    class DebugUiHandler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, format: str, *args: Any) -> None:
            # Suppress noisy per-request access logs
            return

        def _send_json(self, code: int, obj: Any) -> None:
            body = _json_bytes(obj)
            self.send_response(code)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def _read_json_body(self) -> Dict[str, Any]:
            raw_len = self.headers.get("Content-Length", "0")
            length = int(raw_len) if raw_len.isdigit() else 0
            if length <= 0:
                return {}
            data = self.rfile.read(length)
            obj = json.loads(data.decode("utf-8"))
            return obj if isinstance(obj, dict) else {}

        def do_GET(self) -> None:
            parsed = urlparse(self.path)
            path = parsed.path
            qs = parse_qs(parsed.query)

            if path == "/" or path == "/index.html":
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(html_bytes)))
                self.end_headers()
                self.wfile.write(html_bytes)
                return

            if path == "/api/state":
                self._send_json(200, bridge.snapshot())
                return

            if path == "/api/process/logs":
                name = qs.get("name", [""])[0]
                tail = int(qs.get("tail", ["120"])[0])
                self._send_json(200, {"ok": True, "name": name, "logs": process_manager.get_logs(name, tail)})
                return

            if path == "/api/trajectory/list":
                self._send_json(200, {"ok": True, "trajectories": yaml_store.list_trajectories()})
                return

            if path == "/api/trajectory/preview":
                traj_dir = qs.get("dir", [""])[0]
                self._send_json(200, yaml_store.read_trajectory_preview(traj_dir))
                return

            if path == "/api/ros/graph":
                self._send_json(200, bridge.get_ros_graph(force=True))
                return

            if path == "/api/screwdriver/config":
                self._send_json(
                    200,
                    {
                        "ok": True,
                        "config": yaml_store.read_all_defaults().get("tools", {}).get("screwdriver", {}),
                        "serial_ports": yaml_store.list_serial_ports(),
                    },
                )
                return

            if path == "/api/tools/config":
                self._send_json(
                    200,
                    {
                        "ok": True,
                        "config": yaml_store.read_all_defaults().get("tools", {}),
                    },
                )
                return

            if path == "/api/stream":
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream; charset=utf-8")
                self.send_header("Cache-Control", "no-cache")
                self.send_header("Connection", "keep-alive")
                self.end_headers()
                try:
                    while True:
                        payload = _json_bytes(bridge.snapshot())
                        self.wfile.write(b"data: " + payload + b"\n\n")
                        self.wfile.flush()
                        time.sleep(0.18)  # ~5.5 Hz lightweight push
                except (BrokenPipeError, ConnectionResetError, OSError):
                    return

            self._send_json(404, {"ok": False, "message": f"未找到接口: {path}"})

        def do_POST(self) -> None:
            path = urlparse(self.path).path
            try:
                body = self._read_json_body()
            except Exception as exc:
                self._send_json(400, {"ok": False, "message": f"JSON 解析失败: {exc}"})
                return

            try:
                if path == "/api/estop":
                    self._send_json(200, bridge.call_emergency_stop())
                    return

                if path == "/api/process/start":
                    name = str(body.get("name", ""))
                    opts = body.get("options", {})
                    res = process_manager.start(name, opts if isinstance(opts, dict) else {})
                    bridge.log_event("info" if res.get("ok") else "warn", f"[进程启停] {res.get('message', '')}")
                    self._send_json(200, res)
                    return

                if path == "/api/process/stop":
                    name = str(body.get("name", ""))
                    res = process_manager.stop(name)
                    bridge.cleanup_module_cache(name)
                    bridge.log_event("info" if res.get("ok") else "warn", f"[进程启停] {res.get('message', '')}")
                    self._send_json(200, res)
                    return

                if path == "/api/tool/control":
                    self._send_json(200, bridge.call_tool_control(body))
                    return

                if path == "/api/params/get":
                    group = str(body.get("group", "orchestrator"))
                    self._send_json(200, bridge.get_params(group))
                    return

                if path == "/api/params/set":
                    group = str(body.get("group", "orchestrator"))
                    params = body.get("params", {})
                    if not isinstance(params, dict):
                        self._send_json(400, {"ok": False, "message": "params 必须是对象"})
                        return
                    self._send_json(200, bridge.set_params(group, params))
                    return

                if path == "/api/params/save_yaml":
                    group = str(body.get("group", "orchestrator"))
                    params = body.get("params", {})
                    res = yaml_store.save_params(group, params if isinstance(params, dict) else {})
                    bridge.log_event("info" if res.get("ok") else "warn", f"[保存YAML] {res.get('message', '')}")
                    self._send_json(200, res)
                    return

                if path == "/api/trajectory/record":
                    self._send_json(200, bridge.call_trajectory_record(body))
                    return

                if path == "/api/trajectory/replay":
                    self._send_json(200, bridge.call_trajectory_replay(body))
                    return

                if path == "/api/trajectory/plan":
                    res = yaml_store.plan_trajectory_dir(str(body.get("dir", "")))
                    bridge.log_event("info" if res.get("ok") else "warn", f"[轨迹规划] {res.get('message', '')}")
                    self._send_json(200, res)
                    return

                if path == "/api/trajectory/update_waypoint":
                    res = yaml_store.update_trajectory_waypoint(
                        str(body.get("dir", "")),
                        int(body.get("index", -1)),
                        body.get("updates", {}) if isinstance(body.get("updates"), dict) else {},
                    )
                    bridge.log_event("info" if res.get("ok") else "warn", f"[轨迹点位] {res.get('message', '')}")
                    self._send_json(200, res)
                    return

                if path == "/api/ghost/set":
                    self._send_json(200, bridge.set_preview_ghost(body))
                    return

                if path == "/api/teach/control":
                    self._send_json(200, bridge.teach_control(body))
                    return

                if path == "/api/teach/mode":
                    self._send_json(200, bridge.teach_set_mode(body))
                    return

                if path == "/api/recorder/control":
                    self._send_json(200, bridge.call_recorder_control(body))
                    return

                if path == "/api/gravity/set_profile":
                    self._send_json(200, bridge.call_gravity_profile(body))
                    return

                self._send_json(404, {"ok": False, "message": f"未找到接口: {path}"})
            except Exception as exc:
                bridge.log_event("error", f"API {path} 异常: {exc}")
                self._send_json(500, {"ok": False, "message": str(exc)})

    class ReusableServer(ThreadingHTTPServer):
        allow_reuse_address = True
        daemon_threads = True

    return ReusableServer((host, port), DebugUiHandler)
