"""RealMan Gen-3 TCP JSON drag-teach controller (port 8080)."""

import json
import socket
from typing import Any, Callable, Dict, Optional

DRAG_MODES = {
    "multi_6d": "六维力位姿拖动 (含奇异墙保护)",
    "multi_pos": "六维力纯平移拖动 (锁姿态 + 奇异墙)",
    "current_loop": "电流环全自由拖动",
}


class RealManDragController:
    """Thin, safe client for RealMan controller JSON drag-teach commands."""

    def __init__(
        self,
        host: str = "192.168.1.18",
        port: int = 8080,
        timeout_s: float = 2.0,
        transport: Optional[Callable[[Dict[str, Any]], Dict[str, Any]]] = None,
    ):
        self.host = str(host)
        self.port = int(port)
        self.timeout_s = float(timeout_s)
        self._transport = transport

    def _send_json(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        if self._transport is not None:
            resp = self._transport(payload)
            return resp if isinstance(resp, dict) else {"raw": resp}

        raw_msg = (json.dumps(payload, separators=(",", ":")) + "\r\n").encode("utf-8")
        sock = None
        try:
            sock = socket.create_connection((self.host, self.port), timeout=self.timeout_s)
            sock.settimeout(self.timeout_s)
            sock.sendall(raw_msg)
            chunks = []
            total = 0
            while total < 4096:
                data = sock.recv(4096 - total)
                if not data:
                    break
                chunks.append(data)
                total += len(data)
                if b"\n" in data:
                    break
            text = b"".join(chunks).decode("utf-8", errors="replace").strip()
            if not text:
                return {"error": "控制器返回空响应"}
            line = text.splitlines()[0].strip()
            return json.loads(line)
        except Exception as exc:
            return {"error": f"TCP {self.host}:{self.port} 通信失败: {exc}"}
        finally:
            if sock is not None:
                try:
                    sock.close()
                except Exception:
                    pass

    def start_drag(self, mode: str = "multi_6d", singular_wall: bool = True) -> Dict[str, Any]:
        mode_key = str(mode or "multi_6d").strip()
        if mode_key not in DRAG_MODES:
            return {
                "ok": False,
                "mode": mode_key,
                "message": f"不支持的拖动模式: {mode_key}（可选: {', '.join(DRAG_MODES.keys())}）",
            }

        if mode_key == "multi_6d":
            cmd: Dict[str, Any] = {
                "command": "start_multi_drag_teach",
                "free_axes": [1, 1, 1, 1, 1, 1],
                "frame": 0,
                "singular_wall": 1 if singular_wall else 0,
            }
        elif mode_key == "multi_pos":
            cmd = {
                "command": "start_multi_drag_teach",
                "free_axes": [1, 1, 1, 0, 0, 0],
                "frame": 0,
                "singular_wall": 1 if singular_wall else 0,
            }
        else:
            cmd = {
                "command": "start_drag_teach",
                "trajectory_record": 0,
            }

        resp = self._send_json(cmd)
        if "error" in resp:
            return {
                "ok": False,
                "mode": mode_key,
                "raw": resp,
                "message": f"开启拖动示教失败: {resp['error']}",
            }

        ok = (resp.get("set_state") is True) or (resp.get("drag_teach") is True)
        if ok:
            return {
                "ok": True,
                "mode": mode_key,
                "singular_wall": bool(singular_wall),
                "raw": resp,
                "message": f"已开启拖动示教: {DRAG_MODES[mode_key]}（请双手扶稳机械臂）",
            }

        hint = ""
        if mode_key in ("multi_6d", "multi_pos"):
            hint = "（若当前处于奇异区/急停/仿真状态，请先移出奇异区或改用 current_loop 电流环模式）"
        return {
            "ok": False,
            "mode": mode_key,
            "raw": resp,
            "message": f"控制器拒绝开启拖动示教: {resp}{hint}",
        }

    def stop_drag(self) -> Dict[str, Any]:
        resp = self._send_json({"command": "stop_drag_teach"})
        if "error" in resp:
            return {
                "ok": False,
                "raw": resp,
                "message": f"退出拖动示教失败: {resp['error']}",
            }

        ok = (
            (resp.get("drag_teach") is True)
            or (resp.get("set_state") is True)
            or (resp.get("stop_drag_teach") is True)
        )
        if ok:
            return {
                "ok": True,
                "raw": resp,
                "message": "已退出拖动示教，机械臂已重新锁臂",
            }
        return {
            "ok": False,
            "raw": resp,
            "message": f"控制器未确认退出拖动示教: {resp}",
        }

    def query_info(self) -> Dict[str, Any]:
        sens = self._send_json({"command": "get_drag_teach_sensitivity"})
        fmode = self._send_json({"command": "get_force_drag_mode"})
        return {
            "ok": ("error" not in sens) and ("error" not in fmode),
            "sensitivity": sens.get("grade"),
            "force_drag_mode": fmode.get("mode"),
            "raw": {"sensitivity": sens, "force_drag_mode": fmode},
        }
