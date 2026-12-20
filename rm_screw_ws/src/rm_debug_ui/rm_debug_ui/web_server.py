"""Zero-dependency stdlib ThreadingHTTPServer + SSE streaming API."""

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import threading
from typing import Any, Dict, Optional
from urllib.parse import parse_qs, unquote, urlparse

from rm_debug_ui.ros_bridge import sanitize_json


_STATIC_MIME_TYPES: Dict[str, str] = {
    ".html": "text/html; charset=utf-8",
    ".js": "application/javascript; charset=utf-8",
    ".mjs": "application/javascript; charset=utf-8",
    ".css": "text/css; charset=utf-8",
    ".svg": "image/svg+xml",
    ".png": "image/png",
    ".jpg": "image/jpeg",
    ".jpeg": "image/jpeg",
    ".gif": "image/gif",
    ".webp": "image/webp",
    ".ico": "image/x-icon",
    ".cur": "image/x-icon",
    ".json": "application/json; charset=utf-8",
    ".woff2": "font/woff2",
    ".woff": "font/woff",
    ".ttf": "font/ttf",
    ".map": "application/json; charset=utf-8",
}


def _json_bytes(obj: Any) -> bytes:
    return json.dumps(sanitize_json(obj), ensure_ascii=False, allow_nan=False).encode("utf-8")


def _invalidate_bridge_fs_cache(bridge: Any, yaml_store: Any) -> None:
    if hasattr(bridge, "invalidate_fs_cache"):
        bridge.invalidate_fs_cache()
    elif hasattr(yaml_store, "invalidate_cache"):
        yaml_store.invalidate_cache()


def create_http_server(
    host: str,
    port: int,
    bridge: Any,
    process_manager: Any,
    yaml_store: Any,
    index_html_path: Path,
    shutdown_event: Optional[threading.Event] = None,
) -> ThreadingHTTPServer:
    index_html_resolved = Path(index_html_path).resolve()
    static_root = index_html_resolved.parent.resolve()
    html_bytes = index_html_resolved.read_bytes()
    stop_evt = shutdown_event if shutdown_event is not None else threading.Event()

    class DebugUiHandler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def setup(self) -> None:
            super().setup()
            try:
                self.connection.settimeout(15.0)
            except OSError:
                pass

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

        def _serve_static(self, relpath: str) -> None:
            clean_rel = unquote(relpath).lstrip("/")
            if not clean_rel:
                self._send_json(404, {"ok": False, "message": "未指定静态资源"})
                return
            parts = Path(clean_rel).parts
            if any(p in ("", ".", "..") or p.startswith("._") or p == ".DS_Store" for p in parts):
                self._send_json(403, {"ok": False, "message": "非法静态资源路径"})
                return
            try:
                target = (static_root / clean_rel).resolve()
                target.relative_to(static_root)
            except (ValueError, OSError):
                self._send_json(403, {"ok": False, "message": "静态资源路径越界"})
                return
            if not target.is_file():
                self._send_json(404, {"ok": False, "message": f"静态资源不存在: {clean_rel}"})
                return
            try:
                data = target.read_bytes()
            except OSError as exc:
                self._send_json(500, {"ok": False, "message": f"读取静态资源失败: {exc}"})
                return
            ctype = _STATIC_MIME_TYPES.get(target.suffix.lower(), "application/octet-stream")
            cache_hdr = "public, max-age=86400" if clean_rel.startswith("vendor/") else "no-store"
            self.send_response(200)
            self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", cache_hdr)
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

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
                try:
                    fresh_html = index_html_resolved.read_bytes()
                except OSError:
                    fresh_html = html_bytes
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(fresh_html)))
                self.end_headers()
                self.wfile.write(fresh_html)
                return

            if path.startswith("/static/"):
                self._serve_static(path[len("/static/"):])
                return

            if path == "/api/state":
                self._send_json(200, bridge.snapshot())
                return

            if path == "/api/process/logs":
                name = qs.get("name", [""])[0]
                raw_tail = qs.get("tail", ["120"])[0]
                try:
                    tail = int(raw_tail)
                except (TypeError, ValueError):
                    self._send_json(400, {"ok": False, "message": f"非法 tail 参数: {raw_tail}"})
                    return
                tail = max(1, min(2000, tail))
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
                try:
                    self.connection.settimeout(None)
                except OSError:
                    pass
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream; charset=utf-8")
                self.send_header("Cache-Control", "no-cache")
                self.send_header("Connection", "keep-alive")
                self.end_headers()
                try:
                    while not stop_evt.is_set():
                        payload = _json_bytes(bridge.snapshot())
                        self.wfile.write(b"data: " + payload + b"\n\n")
                        self.wfile.flush()
                        if stop_evt.wait(0.18):  # ~5.5 Hz lightweight push
                            break
                except (BrokenPipeError, ConnectionResetError, OSError):
                    return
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

                if path == "/api/system/ready":
                    self._send_json(200, bridge.ensure_system_ready(body))
                    return

                if path == "/api/process/start":
                    name = str(body.get("name", ""))
                    opts = body.get("options", {})
                    if name in ("spacemouse", "orchestrator") and hasattr(bridge, "check_motion_owner_conflict"):
                        conflict = bridge.check_motion_owner_conflict(name)
                        if conflict:
                            bridge.log_event("warn", f"[进程启停] 拒绝启动 {name}: {conflict}")
                            self._send_json(200, {"ok": False, "message": conflict})
                            return
                    res = process_manager.start(name, opts if isinstance(opts, dict) else {})
                    bridge.log_event("info" if res.get("ok") else "warn", f"[进程启停] {res.get('message', '')}")
                    self._send_json(200, res)
                    return

                if path == "/api/process/stop":
                    name = str(body.get("name", ""))
                    res = process_manager.stop(name)
                    if res.get("ok"):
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
                    _invalidate_bridge_fs_cache(bridge, yaml_store)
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
                    tool_profile = str(body.get("tool_profile") or "").strip() or None
                    tcp_offset = body.get("tcp_offset_xyz") if isinstance(body.get("tcp_offset_xyz"), list) else None
                    if hasattr(bridge, "get_active_tool_tcp_offset") and (not tool_profile or tcp_offset is None):
                        live_prof, live_tcp = bridge.get_active_tool_tcp_offset(tool_profile)
                        if not tool_profile and live_prof:
                            tool_profile = live_prof
                        if tcp_offset is None and live_tcp is not None:
                            tcp_offset = live_tcp
                    res = yaml_store.plan_trajectory_dir(
                        str(body.get("dir", "")),
                        tool_profile=tool_profile,
                        tcp_offset_xyz=tcp_offset,
                    )
                    _invalidate_bridge_fs_cache(bridge, yaml_store)
                    bridge.log_event("info" if res.get("ok") else "warn", f"[轨迹规划] {res.get('message', '')}")
                    self._send_json(200, res)
                    return

                if path == "/api/trajectory/save_steps":
                    raw_steps = body.get("steps")
                    if not isinstance(raw_steps, list):
                        self._send_json(400, {"ok": False, "message": "steps 必须是数组"})
                        return
                    blockly_state = body.get("blockly_state") if isinstance(body.get("blockly_state"), dict) else None
                    replan = bool(body.get("replan", False))
                    tool_profile = str(body.get("tool_profile") or "").strip() or None
                    tcp_offset = body.get("tcp_offset_xyz") if isinstance(body.get("tcp_offset_xyz"), list) else None
                    if replan and hasattr(bridge, "get_active_tool_tcp_offset") and (not tool_profile or tcp_offset is None):
                        live_prof, live_tcp = bridge.get_active_tool_tcp_offset(tool_profile)
                        if not tool_profile and live_prof:
                            tool_profile = live_prof
                        if tcp_offset is None and live_tcp is not None:
                            tcp_offset = live_tcp
                    res = yaml_store.save_trajectory_steps(
                        str(body.get("dir", "")),
                        raw_steps,
                        blockly_state=blockly_state,
                        replan=replan,
                        tool_profile=tool_profile,
                        tcp_offset_xyz=tcp_offset,
                    )
                    _invalidate_bridge_fs_cache(bridge, yaml_store)
                    bridge.log_event("info" if res.get("ok") else "warn", f"[保存步骤] {res.get('message', '')}")
                    self._send_json(200, res)
                    return

                if path == "/api/trajectory/update_waypoint":
                    raw_idx = body.get("index", -1)
                    try:
                        idx = int(raw_idx)
                    except (TypeError, ValueError):
                        self._send_json(400, {"ok": False, "message": f"非法 index 参数: {raw_idx}"})
                        return
                    res = yaml_store.update_trajectory_waypoint(
                        str(body.get("dir", "")),
                        idx,
                        body.get("updates", {}) if isinstance(body.get("updates"), dict) else {},
                    )
                    _invalidate_bridge_fs_cache(bridge, yaml_store)
                    bridge.log_event("info" if res.get("ok") else "warn", f"[轨迹点位] {res.get('message', '')}")
                    self._send_json(200, res)
                    return

                if path == "/api/ghost/set":
                    self._send_json(200, bridge.set_preview_ghost(body))
                    return

                if path == "/api/teach/control":
                    res = bridge.teach_control(body)
                    if body.get("action") == "save_waypoints":
                        _invalidate_bridge_fs_cache(bridge, yaml_store)
                    self._send_json(200, res)
                    return

                if path == "/api/teach/mode":
                    self._send_json(200, bridge.teach_set_mode(body))
                    return

                if path == "/api/recorder/control":
                    res = bridge.call_recorder_control(body)
                    _invalidate_bridge_fs_cache(bridge, yaml_store)
                    self._send_json(200, res)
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
