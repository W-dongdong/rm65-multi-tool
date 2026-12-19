"""ROS 2 Humble bridge node for rm_debug_ui (zero-dependency, thread-safe)."""

from collections import deque
import datetime
import math
import os
import socket
import threading
import time
from typing import Any, Dict, List, Optional

from geometry_msgs.msg import Pose, Twist
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import qos_profile_parameters
from sensor_msgs.msg import JointState, Joy
from std_msgs.msg import Empty

from rm_ros_interfaces.msg import Cartepos, Jointpos, Sixforce
from rm_screw_interfaces.msg import RecorderStatus, SyncedRobotState, ToolSystemState
from rm_screw_interfaces.srv import RecordControl, SetToolProfile, ToolControl
from rm_task_orchestrator.srv import TrajectoryRecordControl, TrajectoryReplayControl

from rm_debug_ui.drag_controller import DRAG_MODES, RealManDragController
from rm_debug_ui.yaml_store import normalize_checkpoint_tool_fields


_SPNAV_SOCKETS = ("/run/spnav.sock", "/var/run/spnav.sock")


def _is_spacenavd_socket_ready(timeout_s: float = 0.15) -> bool:
    """Return True if spacenavd UNIX socket exists and accepts connections."""
    for path in _SPNAV_SOCKETS:
        if not os.path.exists(path):
            continue
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        try:
            sock.settimeout(timeout_s)
            sock.connect(path)
            return True
        except OSError:
            continue
        finally:
            try:
                sock.close()
            except OSError:
                pass
    return False


def sanitize_json(obj: Any) -> Any:
    """Recursively replace NaN/Inf floats with None and dates with ISO strings."""
    if isinstance(obj, float):
        return obj if math.isfinite(obj) else None
    if isinstance(obj, (datetime.datetime, datetime.date)):
        return obj.isoformat()
    if isinstance(obj, dict):
        return {k: sanitize_json(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        return [sanitize_json(v) for v in obj]
    return obj


def _to_param_value(val: Any) -> ParameterValue:
    pv = ParameterValue()
    if isinstance(val, bool):
        pv.type = ParameterType.PARAMETER_BOOL
        pv.bool_value = val
    elif isinstance(val, int):
        pv.type = ParameterType.PARAMETER_INTEGER
        pv.integer_value = val
    elif isinstance(val, float):
        pv.type = ParameterType.PARAMETER_DOUBLE
        pv.double_value = val
    elif isinstance(val, str):
        pv.type = ParameterType.PARAMETER_STRING
        pv.string_value = val
    elif isinstance(val, list):
        if all(isinstance(x, bool) for x in val):
            pv.type = ParameterType.PARAMETER_BOOL_ARRAY
            pv.bool_array_value = list(val)
        elif all(isinstance(x, int) and not isinstance(x, bool) for x in val):
            pv.type = ParameterType.PARAMETER_INTEGER_ARRAY
            pv.integer_array_value = list(val)
        elif all(isinstance(x, (int, float)) and not isinstance(x, bool) for x in val):
            pv.type = ParameterType.PARAMETER_DOUBLE_ARRAY
            pv.double_array_value = [float(x) for x in val]
        else:
            pv.type = ParameterType.PARAMETER_STRING_ARRAY
            pv.string_array_value = [str(x) for x in val]
    else:
        pv.type = ParameterType.PARAMETER_STRING
        pv.string_value = str(val)
    return pv


def _from_param_value(pv: ParameterValue) -> Any:
    t = pv.type
    if t == ParameterType.PARAMETER_BOOL:
        return pv.bool_value
    if t == ParameterType.PARAMETER_INTEGER:
        return pv.integer_value
    if t == ParameterType.PARAMETER_DOUBLE:
        return pv.double_value
    if t == ParameterType.PARAMETER_STRING:
        return pv.string_value
    if t == ParameterType.PARAMETER_DOUBLE_ARRAY:
        return list(pv.double_array_value)
    if t == ParameterType.PARAMETER_INTEGER_ARRAY:
        return list(pv.integer_array_value)
    if t == ParameterType.PARAMETER_BOOL_ARRAY:
        return list(pv.bool_array_value)
    if t == ParameterType.PARAMETER_STRING_ARRAY:
        return list(pv.string_array_value)
    return None


def _coerce_param_for_key(key: str, val: Any) -> Any:
    bool_keys = {"enable_safety_height_guard", "enable_auto_arch_replan", "require_deadman", "bench_bypass_interlocks", "screwdriver_bench_mode"}
    str_keys = {"tool_profile", "control_frame"}
    list_keys = {"tcp_offset_xyz", "axis_signs"}
    if key in bool_keys:
        if isinstance(val, str):
            return val.strip().lower() in ("true", "1", "yes", "on")
        return bool(val)
    if key in str_keys:
        return str(val)
    if key in list_keys:
        if isinstance(val, list):
            return [float(x) for x in val]
        raise ValueError(f"{key} 必须是数组")
    return float(val)


PARAM_GROUP_SPECS = {
    "orchestrator": {
        "node": "/trajectory_recorder_replayer_node",
        "keys": [
            "min_safe_z_m",
            "safe_arch_z_m",
            "enable_safety_height_guard",
            "enable_auto_arch_replan",
            "tool_profile",
            "tcp_offset_xyz",
            "max_linear_vel_m_s",
        ],
    },
    # [TEMP_BENCH_BYPASS] Remove after bench testing.
    "tool_manager": {
        "node": "/tool_manager_node",
        "keys": [
            "bench_bypass_interlocks",
            "screwdriver_bench_mode",
        ],
    },
    "spacemouse": {
        "node": "/spacemouse_teleop_node",
        "keys": [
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
        ],
    },
}


CORE_TOPIC_SPECS: List[Dict[str, str]] = [
    {"name": "/joint_states", "label": "6 轴关节角", "category": "telemetry", "type": "sensor_msgs/msg/JointState"},
    {"name": "/rm_driver/udp_arm_position", "label": "末端 TCP 位姿", "category": "telemetry", "type": "geometry_msgs/msg/Pose"},
    {"name": "/rm_driver/udp_six_force", "label": "原始六维力", "category": "telemetry", "type": "rm_ros_interfaces/msg/Sixforce"},
    {"name": "/rm_driver/udp_six_zero_force", "label": "校零六维力", "category": "telemetry", "type": "rm_ros_interfaces/msg/Sixforce"},
    {"name": "/synced_robot_state", "label": "12 路同步状态", "category": "recorder", "type": "rm_screw_interfaces/msg/SyncedRobotState"},
    {"name": "/data_recorder/status", "label": "录制健康状态", "category": "recorder", "type": "rm_screw_interfaces/msg/RecorderStatus"},
    {"name": "/rm_driver/movej_canfd_cmd", "label": "⚠️ 关节透传指令", "category": "motion_guard", "type": "rm_ros_interfaces/msg/Jointpos"},
    {"name": "/rm_driver/movep_canfd_cmd", "label": "⚠️ 位姿透传指令", "category": "motion_guard", "type": "rm_ros_interfaces/msg/Cartepos"},
    {"name": "/tool_manager/state", "label": "末端工具状态", "category": "tool", "type": "rm_screw_interfaces/msg/ToolSystemState"},
    {"name": "/spacenav/twist", "label": "SpaceMouse 速度", "category": "input", "type": "geometry_msgs/msg/Twist"},
    {"name": "/spacenav/joy", "label": "SpaceMouse 按键", "category": "input", "type": "sensor_msgs/msg/Joy"},
    {"name": "/cam_wrist/color/image_raw", "label": "腕部 D435i RGB", "category": "camera", "type": "sensor_msgs/msg/Image"},
    {"name": "/cam_overhead/color/image_raw", "label": "俯视 D455 RGB", "category": "camera", "type": "sensor_msgs/msg/Image"},
]


class TopicRateTracker:
    """Thread-safe rolling-window frequency, age, and latest-summary tracker."""

    def __init__(self, window_s: float = 2.0):
        self._window_s = float(window_s)
        self._lock = threading.Lock()
        self._data: Dict[str, Dict[str, Any]] = {}

    def record(self, topic: str, summary: str = "", now_mono: Optional[float] = None) -> None:
        ts = time.monotonic() if now_mono is None else float(now_mono)
        cutoff = ts - self._window_s
        with self._lock:
            entry = self._data.get(topic)
            if entry is None:
                entry = {"ts": deque(), "count": 0, "last_mono": ts, "summary": summary}
                self._data[topic] = entry
            dq: deque = entry["ts"]
            dq.append(ts)
            while dq and dq[0] < cutoff:
                dq.popleft()
            entry["count"] += 1
            entry["last_mono"] = ts
            if summary:
                entry["summary"] = summary

    def stats(self, topic: str, now_mono: Optional[float] = None) -> Dict[str, Any]:
        ts = time.monotonic() if now_mono is None else float(now_mono)
        cutoff = ts - self._window_s
        with self._lock:
            entry = self._data.get(topic)
            if entry is None:
                return {"hz": 0.0, "age_ms": None, "count": 0, "summary": ""}
            dq: deque = entry["ts"]
            while dq and dq[0] < cutoff:
                dq.popleft()
            age_ms = (ts - entry["last_mono"]) * 1000.0
            if len(dq) >= 2:
                span = dq[-1] - dq[0]
                hz = (len(dq) - 1) / span if span > 1e-6 else 0.0
            elif len(dq) == 1 and age_ms <= self._window_s * 1000.0:
                hz = 1.0 / self._window_s
            else:
                hz = 0.0
            return {
                "hz": round(hz, 1),
                "age_ms": round(age_ms, 1),
                "count": int(entry["count"]),
                "summary": str(entry["summary"]),
            }


class DebugUiRosBridge(Node):
    """Bridges ROS 2 topics/services/parameters to the thread-safe Web server."""

    def __init__(
        self,
        process_manager: Any,
        yaml_store: Any,
        robot_ip: str = "192.168.1.18",
        robot_port: int = 8080,
        drag_controller: Optional[Any] = None,
    ):
        super().__init__("rm_debug_ui_node")
        self.process_manager = process_manager
        self.yaml_store = yaml_store
        self._drag = drag_controller or RealManDragController(host=robot_ip, port=robot_port)
        self._cb_group = ReentrantCallbackGroup()
        self._lock = threading.Lock()
        self._events: deque = deque(maxlen=100)

        self._last_rx: Dict[str, float] = {}
        self._rate_tracker = TopicRateTracker(window_s=2.0)
        self._graph_cache: Optional[Dict[str, Any]] = None
        self._graph_last_ts: float = 0.0
        self._tool_state: Dict[str, Any] = {
            "active_tool_id": "unknown",
            "quicklink_locked": False,
            "quicklink_power_on": False,
            "suction_vacuum_kpa": None,
            "suction_attached": False,
            "gripper_position": None,
            "gripper_grasped": False,
            "screwdriver_running": False,
            "screwdriver_phase": "OFFLINE",
            "screwdriver_torque": False,
            "screwdriver_link_ok": False,
            "state_valid": False,
        }
        self._recorder_status: Dict[str, Any] = {
            "is_recording": False,
            "session_name": "",
            "bag_path": "",
            "active_bag_path": "",
            "duration_sec": 0.0,
            "free_disk_gb": None,
            "include_depth": False,
            "robot_state_online": False,
            "robot_state_hz": 0.0,
            "online_camera_topics": [],
            "warnings": [],
            "status_text": "IDLE",
        }
        self._joints_deg: List[Optional[float]] = [None] * 6
        self._joints_rad: List[Optional[float]] = [None] * 6
        self._tcp_pose: Dict[str, Any] = {"x": None, "y": None, "z": None, "qx": None, "qy": None, "qz": None, "qw": None}
        self._force_raw: List[Optional[float]] = [None] * 6
        self._force_comp: List[Optional[float]] = [None] * 6
        self._force_zero: List[Optional[float]] = [None] * 6
        self._gravity_comp_valid: bool = False
        self._active_gravity_profile: str = ""
        self._spacemouse_twist: List[float] = [0.0] * 6
        self._spacemouse_buttons: List[int] = []
        # Ghost / future-pose state (strictly passive visualization; ZERO motion publish)
        self._target_joints_rad: List[Optional[float]] = [None] * 6
        self._target_joints_deg: List[Optional[float]] = [None] * 6
        self._target_pose: Dict[str, Any] = {
            "x": None, "y": None, "z": None,
            "qx": None, "qy": None, "qz": None, "qw": None,
        }
        self._preview_ghost: Optional[Dict[str, Any]] = None
        self._joint_error_codes: List[int] = [0] * 6
        self._teach: Dict[str, Any] = {
            "active": False,
            "session_name": "",
            "control_mode": "idle",        # "idle" | "hand_drag" | "spacemouse"
            "drag_active": False,
            "drag_mode": "multi_6d",       # "multi_6d" | "multi_pos" | "current_loop"
            "singular_wall": True,
            "checkpoints": [],
            "endpoint": None,
            "endpoint_locked": False,
            "last_saved_dir": "",
            "spacemouse_started_by_teach": False,
        }

        # Subscriptions
        self.create_subscription(ToolSystemState, "/tool_manager/state", self._on_tool_state, 10, callback_group=self._cb_group)
        self.create_subscription(RecorderStatus, "/data_recorder/status", self._on_recorder_status, 10, callback_group=self._cb_group)
        self.create_subscription(SyncedRobotState, "/synced_robot_state", self._on_synced_state, 10, callback_group=self._cb_group)
        self.create_subscription(JointState, "/joint_states", self._on_joint_states, 20, callback_group=self._cb_group)
        self.create_subscription(Pose, "/rm_driver/udp_arm_position", self._on_arm_pose, 20, callback_group=self._cb_group)
        self.create_subscription(Sixforce, "/rm_driver/udp_six_force", self._on_six_force, 20, callback_group=self._cb_group)
        self.create_subscription(Sixforce, "/rm_driver/udp_six_zero_force", self._on_six_zero_force, 20, callback_group=self._cb_group)
        self.create_subscription(Twist, "/spacenav/twist", self._on_spacenav_twist, 20, callback_group=self._cb_group)
        self.create_subscription(Joy, "/spacenav/joy", self._on_spacenav_joy, 20, callback_group=self._cb_group)
        # Passive read-only motion-command guards (NEVER publish to these topics!)
        self.create_subscription(Jointpos, "/rm_driver/movej_canfd_cmd", self._on_movej_canfd_guard, qos_profile_parameters, callback_group=self._cb_group)
        self.create_subscription(Cartepos, "/rm_driver/movep_canfd_cmd", self._on_movep_canfd_guard, qos_profile_parameters, callback_group=self._cb_group)

        # E-stop publisher
        self._pub_stop = self.create_publisher(Empty, "/rm_driver/move_stop_cmd", 10)

        # Service clients
        self._cli_tool = self.create_client(ToolControl, "/tool_manager/control", callback_group=self._cb_group)
        self._cli_traj_rec = self.create_client(TrajectoryRecordControl, "/trajectory_recorder/record_control", callback_group=self._cb_group)
        self._cli_traj_rep = self.create_client(TrajectoryReplayControl, "/trajectory_replayer/replay_control", callback_group=self._cb_group)
        self._cli_rec = self.create_client(RecordControl, "/data_recorder/control", callback_group=self._cb_group)
        self._cli_grav = self.create_client(SetToolProfile, "/robot_state_aggregator/set_tool_profile", callback_group=self._cb_group)

        # Remote parameter clients
        self._param_clients: Dict[str, Dict[str, Any]] = {}
        for group, spec in PARAM_GROUP_SPECS.items():
            node_name = spec["node"]
            self._param_clients[group] = {
                "get": self.create_client(GetParameters, f"{node_name}/get_parameters", callback_group=self._cb_group),
                "set": self.create_client(SetParameters, f"{node_name}/set_parameters", callback_group=self._cb_group),
            }

        self.log_event("info", "rm_debug_ui ROS 2 桥接节点已就绪")

    def log_event(self, level: str, message: str) -> None:
        ts = time.strftime("%H:%M:%S")
        with self._lock:
            self._events.append({"time": ts, "level": level, "message": message})

    def _mark(self, key: str) -> None:
        self._last_rx[key] = time.monotonic()

    def _track(self, topic: str, summary: str = "") -> None:
        tracker = getattr(self, "_rate_tracker", None)
        if tracker is not None:
            tracker.record(topic, summary)

    def _on_movej_canfd_guard(self, msg: Jointpos) -> None:
        raw = [float(v) for v in list(msg.joint)[:6]] if len(msg.joint) >= 6 else []
        with self._lock:
            self._mark("motion_cmd")
            if len(raw) == 6 and all(math.isfinite(v) for v in raw):
                self._target_joints_rad = raw
                self._target_joints_deg = [math.degrees(v) for v in raw]
        joints = [math.degrees(float(v)) for v in list(msg.joint)[:3]] if len(msg.joint) >= 3 else []
        j_txt = ", ".join(f"{v:.1f}" for v in joints) if joints else "--"
        self._track("/rm_driver/movej_canfd_cmd", f"活跃! J1-3=[{j_txt}]°")

    def _on_movep_canfd_guard(self, msg: Cartepos) -> None:
        p = msg.pose.position
        q = msg.pose.orientation
        with self._lock:
            self._mark("motion_cmd")
            self._target_pose = {
                "x": float(p.x), "y": float(p.y), "z": float(p.z),
                "qx": float(q.x), "qy": float(q.y), "qz": float(q.z), "qw": float(q.w),
            }
        self._track("/rm_driver/movep_canfd_cmd", f"活跃! xyz=({p.x:.3f}, {p.y:.3f}, {p.z:.3f})")

    def set_preview_ghost(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        """Set or clear in-memory future-pose ghost preview (visualization only, ZERO ROS publish)."""
        if payload.get("clear") is True or (
            "joints_rad" not in payload and "joints_deg" not in payload
        ):
            with self._lock:
                self._preview_ghost = None
            return {"ok": True, "preview": None, "message": "已清除虚影预览"}

        if "joints_rad" in payload and isinstance(payload["joints_rad"], list) and len(payload["joints_rad"]) == 6:
            try:
                rad = [float(v) for v in payload["joints_rad"]]
            except (TypeError, ValueError):
                return {"ok": False, "message": "joints_rad 必须为 6 个数字"}
            if not all(math.isfinite(v) for v in rad):
                return {"ok": False, "message": "joints_rad 包含非有限数值"}
            deg = [math.degrees(v) for v in rad]
        elif "joints_deg" in payload and isinstance(payload["joints_deg"], list) and len(payload["joints_deg"]) == 6:
            try:
                deg = [float(v) for v in payload["joints_deg"]]
            except (TypeError, ValueError):
                return {"ok": False, "message": "joints_deg 必须为 6 个数字"}
            if not all(math.isfinite(v) for v in deg):
                return {"ok": False, "message": "joints_deg 包含非有限数值"}
            rad = [math.radians(v) for v in deg]
        else:
            return {"ok": False, "message": "请提供长度为 6 的 joints_rad 或 joints_deg"}

        preview = {
            "label": str(payload.get("label", "未来姿态预览")),
            "joints_rad": rad,
            "joints_deg": deg,
            "updated_at": time.strftime("%H:%M:%S"),
        }
        with self._lock:
            self._preview_ghost = preview
        return {"ok": True, "preview": sanitize_json(preview), "message": f"已更新虚影预览: {preview['label']}"}

    def _on_tool_state(self, msg: ToolSystemState) -> None:
        with self._lock:
            self._mark("tool_manager")
            self._tool_state = {
                "active_tool_id": msg.active_tool_id,
                "quicklink_locked": bool(msg.quicklink_locked),
                "quicklink_power_on": bool(msg.quicklink_power_on),
                "suction_vacuum_kpa": msg.suction_vacuum_kpa,
                "suction_attached": bool(msg.suction_attached),
                "gripper_position": msg.gripper_position,
                "gripper_grasped": bool(msg.gripper_grasped),
                "screwdriver_running": bool(msg.screwdriver_running),
                "screwdriver_phase": str(msg.screwdriver_phase),
                "screwdriver_torque": bool(msg.screwdriver_torque),
                "screwdriver_link_ok": bool(msg.screwdriver_link_ok),
                "state_valid": bool(msg.state_valid),
            }
        self._track(
            "/tool_manager/state",
            f"tool={msg.active_tool_id} lock={int(bool(msg.quicklink_locked))} pwr={int(bool(msg.quicklink_power_on))}",
        )

    def _on_recorder_status(self, msg: RecorderStatus) -> None:
        warnings = [str(w) for w in list(msg.warnings)]
        session_name = str(msg.session_name)
        bag_path = str(msg.bag_path)
        if msg.is_recording:
            status_text = f"RECORDING ({session_name or 'session'})"
        elif warnings:
            status_text = "WARN: " + "; ".join(warnings)
        else:
            status_text = "IDLE"
        with self._lock:
            self._mark("data_recorder")
            self._recorder_status = {
                "is_recording": bool(msg.is_recording),
                "session_name": session_name,
                "bag_path": bag_path,
                "active_bag_path": bag_path,
                "duration_sec": float(msg.duration_sec),
                "free_disk_gb": float(msg.free_disk_gb),
                "include_depth": bool(msg.include_depth),
                "robot_state_online": bool(msg.robot_state_online),
                "robot_state_hz": float(msg.robot_state_hz),
                "online_camera_topics": [str(t) for t in list(msg.online_camera_topics)],
                "warnings": warnings,
                "status_text": status_text,
            }
        self._track("/data_recorder/status", f"{status_text} · 遥测 {float(msg.robot_state_hz):.1f}Hz")

    def _on_synced_state(self, msg: SyncedRobotState) -> None:
        with self._lock:
            self._mark("aggregator")
            self._gravity_comp_valid = bool(msg.gravity_comp_valid)
            self._active_gravity_profile = str(msg.active_tool_profile)
            if len(msg.compensated_six_force) == 6:
                self._force_comp = [float(v) for v in msg.compensated_six_force]
            if msg.raw_six_force_valid and len(msg.raw_six_force) == 6:
                self._force_raw = [float(v) for v in msg.raw_six_force]
            if msg.zero_six_force_valid and len(msg.zero_six_force) == 6:
                self._force_zero = [float(v) for v in msg.zero_six_force]
            if getattr(msg, "joint_error_codes_valid", False) and len(msg.joint_error_codes) == 6:
                self._joint_error_codes = [int(v) for v in msg.joint_error_codes]
        span = float(getattr(msg, "frame_span_ms", 0.0))
        over = bool(getattr(msg, "timing_over_threshold", False))
        self._track(
            "/synced_robot_state",
            f"span={span:.2f}ms {'超差' if over else '正常'} · {msg.active_tool_profile}",
        )

    def _on_joint_states(self, msg: JointState) -> None:
        if len(msg.position) < 6:
            return
        vals = list(msg.position[:6])
        degs = [math.degrees(v) for v in vals]
        with self._lock:
            self._mark("robot")
            self._joints_rad = vals
            self._joints_deg = degs
        self._track(
            "/joint_states",
            f"J=[{', '.join(f'{d:.1f}' for d in degs)}]°",
        )

    def _on_arm_pose(self, msg: Pose) -> None:
        with self._lock:
            self._mark("robot")
            self._tcp_pose = {
                "x": msg.position.x,
                "y": msg.position.y,
                "z": msg.position.z,
                "qx": msg.orientation.x,
                "qy": msg.orientation.y,
                "qz": msg.orientation.z,
                "qw": msg.orientation.w,
            }
        self._track(
            "/rm_driver/udp_arm_position",
            f"xyz=({msg.position.x:.3f}, {msg.position.y:.3f}, {msg.position.z:.3f}) m",
        )

    def _on_six_force(self, msg: Sixforce) -> None:
        with self._lock:
            self._mark("robot")
            self._force_raw = [
                float(msg.force_fx), float(msg.force_fy), float(msg.force_fz),
                float(msg.force_mx), float(msg.force_my), float(msg.force_mz),
            ]
        self._track(
            "/rm_driver/udp_six_force",
            f"F=({msg.force_fx:.2f}, {msg.force_fy:.2f}, {msg.force_fz:.2f}) N",
        )

    def _on_six_zero_force(self, msg: Sixforce) -> None:
        with self._lock:
            self._mark("robot")
            self._force_zero = [
                float(msg.force_fx), float(msg.force_fy), float(msg.force_fz),
                float(msg.force_mx), float(msg.force_my), float(msg.force_mz),
            ]
        self._track(
            "/rm_driver/udp_six_zero_force",
            f"F0=({msg.force_fx:.2f}, {msg.force_fy:.2f}, {msg.force_fz:.2f}) N",
        )

    def _on_spacenav_twist(self, msg: Twist) -> None:
        with self._lock:
            self._mark("spacemouse")
            self._spacemouse_twist = [
                msg.linear.x,
                msg.linear.y,
                msg.linear.z,
                msg.angular.x,
                msg.angular.y,
                msg.angular.z,
            ]
        self._track(
            "/spacenav/twist",
            f"v=({msg.linear.x:.2f}, {msg.linear.y:.2f}, {msg.linear.z:.2f})",
        )

    def _on_spacenav_joy(self, msg: Joy) -> None:
        btns = [int(b) for b in msg.buttons]
        with self._lock:
            self._mark("spacemouse")
            self._spacemouse_buttons = btns
        self._track("/spacenav/joy", f"buttons={btns}")

    def _call_service_sync(self, client: Any, req: Any, timeout_s: float = 3.0) -> Optional[Any]:
        if not client.wait_for_service(timeout_sec=min(0.8, timeout_s)):
            return None
        ev = threading.Event()
        holder: Dict[str, Any] = {}

        def _done(fut: Any) -> None:
            try:
                holder["resp"] = fut.result()
            except Exception as exc:
                holder["err"] = exc
            finally:
                ev.set()

        fut = client.call_async(req)
        fut.add_done_callback(_done)
        if not ev.wait(timeout=timeout_s):
            return None
        if "err" in holder:
            raise holder["err"]
        return holder.get("resp")

    def call_tool_control(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        req = ToolControl.Request()
        req.target = str(payload.get("target", ""))
        req.action = str(payload.get("action", ""))
        req.tool_profile = str(payload.get("tool_profile", ""))
        req.value = float(payload.get("value", 0.0))
        req.aux_value = float(payload.get("aux_value", 0.0))
        req.limit_value = float(payload.get("limit_value", 0.0))
        req.wait_done = bool(payload.get("wait_done", True))
        svc_timeout = 10.0
        if req.target == "suction" and req.action == "suck" and req.wait_done:
            to_100ms = req.limit_value if req.limit_value > 0 else 30.0
            svc_timeout = min(35.0, max(10.0, to_100ms * 0.1 + 4.0))
        elif req.target == "quicklink" and req.action in ("mount", "lock", "scan", "detect"):
            svc_timeout = 12.0
        try:
            resp = self._call_service_sync(self._cli_tool, req, timeout_s=svc_timeout)
        except Exception as exc:
            self.log_event("error", f"工具控制异常: {exc}")
            return {"ok": False, "message": str(exc)}
        if resp is None:
            msg = "工具管理服务 /tool_manager/control 未在线或超时"
            self.log_event("warn", msg)
            return {"ok": False, "message": msg}
        level = "info" if resp.success else "warn"
        self.log_event(level, f"[{req.target}/{req.action}] {resp.message}")
        return sanitize_json(
            {
                "ok": bool(resp.success),
                "state_name": resp.state_name,
                "error_code": int(resp.error_code),
                "message": resp.message,
                "state": {
                    "active_tool_id": resp.state.active_tool_id,
                    "quicklink_locked": bool(resp.state.quicklink_locked),
                    "quicklink_power_on": bool(resp.state.quicklink_power_on),
                    "suction_vacuum_kpa": resp.state.suction_vacuum_kpa,
                    "suction_attached": bool(resp.state.suction_attached),
                    "gripper_position": resp.state.gripper_position,
                    "gripper_grasped": bool(resp.state.gripper_grasped),
                    "screwdriver_running": bool(resp.state.screwdriver_running),
                    "screwdriver_phase": str(resp.state.screwdriver_phase),
                    "screwdriver_torque": bool(resp.state.screwdriver_torque),
                    "screwdriver_link_ok": bool(resp.state.screwdriver_link_ok),
                    "state_valid": bool(resp.state.state_valid),
                },
            }
        )

    def get_params(self, group: str) -> Dict[str, Any]:
        spec = PARAM_GROUP_SPECS.get(group)
        if spec is None:
            return {"ok": False, "message": f"未知参数分组: {group}"}
        cli = self._param_clients[group]["get"]
        req = GetParameters.Request()
        req.names = list(spec["keys"])
        try:
            resp = self._call_service_sync(cli, req, timeout_s=2.0)
        except Exception as exc:
            return {"ok": False, "message": str(exc)}
        if resp is None:
            defaults = self.yaml_store.read_all_defaults().get(group, {})
            return {
                "ok": True,
                "live": False,
                "params": {k: defaults.get(k) for k in spec["keys"] if k in defaults},
                "message": f"节点 {spec['node']} 未在线，已显示 YAML 默认值",
            }
        out = {}
        for k, pv in zip(spec["keys"], resp.values):
            out[k] = _from_param_value(pv)
        return {"ok": True, "live": True, "params": sanitize_json(out), "message": f"已读取 {spec['node']} 实时参数"}

    def set_params(self, group: str, updates: Dict[str, Any]) -> Dict[str, Any]:
        spec = PARAM_GROUP_SPECS.get(group)
        if spec is None:
            return {"ok": False, "message": f"未知参数分组: {group}"}
        cli = self._param_clients[group]["set"]
        req = SetParameters.Request()
        accepted_keys = []
        for k, raw_val in updates.items():
            if k not in spec["keys"]:
                continue
            try:
                coerced = _coerce_param_for_key(k, raw_val)
            except Exception as exc:
                return {"ok": False, "message": f"参数 {k} 类型错误: {exc}"}
            p = Parameter()
            p.name = k
            p.value = _to_param_value(coerced)
            req.parameters.append(p)
            accepted_keys.append(k)
        if not req.parameters:
            return {"ok": False, "message": "未提供有效的参数字段"}
        try:
            resp = self._call_service_sync(cli, req, timeout_s=2.5)
        except Exception as exc:
            self.log_event("error", f"热调参数异常: {exc}")
            return {"ok": False, "message": str(exc)}
        if resp is None:
            msg = f"节点 {spec['node']} 未在线，无法热调（可先点击写回 YAML）"
            self.log_event("warn", msg)
            return {"ok": False, "message": msg}
        reasons = []
        for k, r in zip(accepted_keys, resp.results):
            if not r.successful:
                reasons.append(f"{k}: {r.reason}")
        if reasons:
            msg = "参数被拒绝: " + "; ".join(reasons)
            self.log_event("warn", msg)
            return {"ok": False, "message": msg}
        msg = f"已热生效 {group}: {', '.join(accepted_keys)}"
        self.log_event("info", msg)
        return {"ok": True, "message": msg}

    def call_trajectory_record(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        req = TrajectoryRecordControl.Request()
        req.action = str(payload.get("action", ""))
        req.session_name = str(payload.get("session_name", ""))
        req.waypoint_name = str(payload.get("waypoint_name", ""))
        req.role = str(payload.get("role", "checkpoint"))
        req.motion_type = str(payload.get("motion_type", "joint_scurve"))
        req.stop_at_point = bool(payload.get("stop_at_point", False))
        req.tool_action = str(payload.get("tool_action", "none"))
        try:
            resp = self._call_service_sync(self._cli_traj_rec, req, timeout_s=4.0)
        except Exception as exc:
            return {"ok": False, "message": str(exc)}
        if resp is None:
            msg = "轨迹示教服务 /trajectory_recorder/record_control 未在线"
            self.log_event("warn", msg)
            return {"ok": False, "message": msg}
        self.log_event("info" if resp.success else "warn", f"[轨迹示教/{req.action}] {resp.message}")
        return {
            "ok": bool(resp.success),
            "trajectory_dir": resp.trajectory_dir,
            "waypoint_count": int(resp.waypoint_count),
            "message": resp.message,
        }

    def call_trajectory_replay(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        req = TrajectoryReplayControl.Request()
        req.action = str(payload.get("action", ""))
        req.trajectory_dir = str(payload.get("trajectory_dir", ""))
        req.speed_scale = float(payload.get("speed_scale", 0.5))
        try:
            resp = self._call_service_sync(self._cli_traj_rep, req, timeout_s=4.0)
        except Exception as exc:
            return {"ok": False, "message": str(exc)}
        if resp is None:
            msg = "轨迹回放服务 /trajectory_replayer/replay_control 未在线"
            self.log_event("warn", msg)
            return {"ok": False, "message": msg}
        self.log_event("info" if resp.success else "warn", f"[轨迹回放/{req.action}] {resp.message}")
        return {"ok": bool(resp.success), "message": resp.message}

    def call_recorder_control(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        req = RecordControl.Request()
        req.start = bool(payload.get("start", False))
        req.session_name = str(payload.get("session_name", ""))
        req.include_depth = bool(payload.get("include_depth", False))
        try:
            resp = self._call_service_sync(self._cli_rec, req, timeout_s=4.0)
        except Exception as exc:
            return {"ok": False, "message": str(exc)}
        if resp is None:
            msg = "数据录制服务 /data_recorder/control 未在线"
            self.log_event("warn", msg)
            return {"ok": False, "message": msg}
        self.log_event("info" if resp.success else "warn", f"[数据录制] {resp.message}")
        return {"ok": bool(resp.success), "bag_path": resp.bag_path, "message": resp.message}

    def call_gravity_profile(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        req = SetToolProfile.Request()
        req.tool_profile = str(payload.get("tool_profile", "empty_quicklink"))
        req.reload_yaml = bool(payload.get("reload_yaml", True))
        try:
            resp = self._call_service_sync(self._cli_grav, req, timeout_s=3.0)
        except Exception as exc:
            return {"ok": False, "message": str(exc)}
        if resp is None:
            msg = "重力补偿服务 /robot_state_aggregator/set_tool_profile 未在线"
            self.log_event("warn", msg)
            return {"ok": False, "message": msg}
        self.log_event("info" if resp.success else "warn", f"[重力补偿] {resp.message}")
        return {
            "ok": bool(resp.success),
            "gravity_comp_valid": bool(resp.gravity_comp_valid),
            "active_tool_profile": resp.active_tool_profile,
            "message": resp.message,
        }

    def _teach_snapshot_unlocked(self) -> Dict[str, Any]:
        t = self._teach
        return {
            "active": bool(t["active"]),
            "session_name": str(t["session_name"]),
            "control_mode": str(t["control_mode"]),
            "drag_active": bool(t["drag_active"]),
            "drag_mode": str(t["drag_mode"]),
            "singular_wall": bool(t["singular_wall"]),
            "checkpoints": [dict(cp) for cp in t["checkpoints"]],
            "endpoint": dict(t["endpoint"]) if isinstance(t["endpoint"], dict) else None,
            "endpoint_locked": bool(t["endpoint"] is not None),
            "last_saved_dir": str(t["last_saved_dir"]),
            "spacemouse_started_by_teach": bool(t["spacemouse_started_by_teach"]),
        }

    def _infer_tool_fields_from_live_unlocked(self) -> Dict[str, Any]:
        ts = self._tool_state or {}
        valid = bool(ts.get("state_valid", False))
        active_id = str(ts.get("active_tool_id") or "unknown")
        vac = ts.get("suction_vacuum_kpa")
        vac_f = float(vac) if (vac is not None and math.isfinite(float(vac))) else None
        grp_pos = ts.get("gripper_position")
        grp_f = float(grp_pos) if (grp_pos is not None and math.isfinite(float(grp_pos))) else None
        snapshot = {
            "active_tool_id": active_id,
            "quicklink_locked": bool(ts.get("quicklink_locked", False)),
            "quicklink_power_on": bool(ts.get("quicklink_power_on", False)),
            "suction_vacuum_kpa": round(vac_f, 1) if vac_f is not None else None,
            "suction_attached": bool(ts.get("suction_attached", False)),
            "gripper_position": round(grp_f, 2) if grp_f is not None else None,
            "gripper_grasped": bool(ts.get("gripper_grasped", False)),
            "screwdriver_phase": str(ts.get("screwdriver_phase") or "OFFLINE"),
            "screwdriver_torque": bool(ts.get("screwdriver_torque", False)),
            "captured_at": time.strftime("%H:%M:%S"),
        }

        inferred: Dict[str, Any] = {
            "task": "none",
            "tool": "any",
            "tool_action": "none",
            "tool_params": {},
            "hold_monitor": "none",
            "on_fail": "return_start_abort",
            "dwell_s": 0.0,
            "tool_snapshot": snapshot,
        }
        if not valid:
            return inferred

        if active_id == "suction_evs01":
            inferred["tool"] = "suction_evs01"
            if snapshot["suction_attached"]:
                tgt_pct = 60
                if vac_f is not None and vac_f < 0.0:
                    tgt_pct = max(10, min(70, int(round(abs(vac_f)))))
                inferred["task"] = "pick"
                inferred["tool_action"] = "suck"
                inferred["hold_monitor"] = "suction_attached"
                inferred["tool_params"] = {
                    "target_vacuum_pct": tgt_pct,
                    "min_vacuum_pct": min(30, tgt_pct),
                    "timeout_s": 3.0,
                    "wait_done": True,
                }
        elif active_id == "gripper_90d":
            inferred["tool"] = "gripper_90d"
            if snapshot["gripper_grasped"]:
                inferred["task"] = "pick"
                inferred["tool_action"] = "grasp"
                inferred["hold_monitor"] = "gripper_grasped"
                inferred["tool_params"] = {
                    "force_pct": 40,
                    "speed_pct": 40,
                    "wait_done": True,
                }
            elif grp_f is not None and grp_f <= 3.0:
                inferred["task"] = "place"
                inferred["tool_action"] = "open"
                inferred["tool_params"] = {
                    "speed_pct": 40,
                    "force_pct": 40,
                    "wait_done": True,
                }
        elif active_id == "screwdriver":
            inferred["tool"] = "screwdriver"
            if snapshot["screwdriver_torque"]:
                inferred["task"] = "screw"
                inferred["tool_action"] = "wait_torque"
            elif bool(ts.get("screwdriver_running", False)):
                inferred["task"] = "screw"
                inferred["tool_action"] = "rotate"
        elif active_id == "empty_quicklink":
            inferred["tool"] = "empty_quicklink"

        return inferred

    def _capture_live_waypoint_unlocked(
        self,
        name: str,
        role: str,
        motion_type: str = "joint_scurve",
        stop_at_point: bool = False,
        tool_action: str = "none",
        capture_live_tool: bool = True,
        tool_overrides: Optional[Dict[str, Any]] = None,
    ) -> Optional[Dict[str, Any]]:
        j_rad = list(self._joints_rad)
        if len(j_rad) != 6 or any(v is None or not math.isfinite(float(v)) for v in j_rad):
            return None
        j_rad_f = [float(v) for v in j_rad]
        j_deg_f = [math.degrees(v) for v in j_rad_f]
        tp = self._tcp_pose
        pose_keys = ("x", "y", "z", "qx", "qy", "qz", "qw")
        if any(tp.get(k) is None or not math.isfinite(float(tp[k])) for k in pose_keys):
            return None
        mt = str(motion_type or "joint_scurve").strip()
        if mt not in ("joint_scurve", "linear_scurve"):
            mt = "joint_scurve"
        wp: Dict[str, Any] = {
            "name": str(name),
            "role": str(role),
            "motion_type": mt,
            "stop_at_point": bool(stop_at_point or role == "end"),
            "tool_action": str(tool_action or "none"),
            "joints_rad": [round(v, 8) for v in j_rad_f],
            "joints_deg": [round(v, 3) for v in j_deg_f],
            "tcp_mm": [
                round(float(tp["x"]) * 1000.0, 2),
                round(float(tp["y"]) * 1000.0, 2),
                round(float(tp["z"]) * 1000.0, 2),
            ],
            "quat": [
                round(float(tp["qx"]), 6),
                round(float(tp["qy"]), 6),
                round(float(tp["qz"]), 6),
                round(float(tp["qw"]), 6),
            ],
            "recorded_at": time.strftime("%H:%M:%S"),
        }
        if capture_live_tool and hasattr(self, "_infer_tool_fields_from_live_unlocked"):
            wp.update(self._infer_tool_fields_from_live_unlocked())
        if isinstance(tool_overrides, dict):
            for ok_key in ("task", "tool", "tool_action", "tool_params", "hold_monitor", "on_fail", "dwell_s"):
                if ok_key in tool_overrides and tool_overrides[ok_key] is not None:
                    wp[ok_key] = tool_overrides[ok_key]
            if "stop_at_point" in tool_overrides:
                wp["stop_at_point"] = bool(tool_overrides["stop_at_point"] or role == "end")
        return normalize_checkpoint_tool_fields(wp)

    def _renumber_default_checkpoints_unlocked(self) -> None:
        for idx, cp in enumerate(self._teach["checkpoints"]):
            name = str(cp.get("name", ""))
            if name.startswith("CP") and name[2:].isdigit():
                cp["name"] = f"CP{idx + 1}"

    def _is_motion_cmd_online(self, max_age_s: float = 0.5) -> bool:
        now_mono = time.monotonic()
        with self._lock:
            ts = self._last_rx.get("motion_cmd")
        return ts is not None and (now_mono - ts) <= max_age_s

    def cleanup_module_cache(self, name: str) -> None:
        """Clear stale ROS telemetry, graph cache, and mode flags when a module stops."""
        key = str(name or "").strip()
        with self._lock:
            if key == "rm_driver":
                self._last_rx.pop("robot", None)
                self._last_rx.pop("motion_cmd", None)
            elif key == "data_recorder":
                self._last_rx.pop("data_recorder", None)
                self._last_rx.pop("aggregator", None)
            elif key == "tool_manager":
                self._last_rx.pop("tool_manager", None)
                self._tool_state = {
                    "active_tool_id": "unknown",
                    "quicklink_locked": False,
                    "quicklink_power_on": False,
                    "suction_vacuum_kpa": None,
                    "suction_attached": False,
                    "gripper_position": None,
                    "gripper_grasped": False,
                    "screwdriver_running": False,
                    "screwdriver_phase": "OFFLINE",
                    "screwdriver_torque": False,
                    "screwdriver_link_ok": False,
                    "state_valid": False,
                }
            elif key == "spacenav":
                self._last_rx.pop("spacemouse", None)
                if hasattr(self, "_spacemouse_twist"):
                    self._spacemouse_twist = [0.0] * 6
                if hasattr(self, "_spacemouse_buttons"):
                    self._spacemouse_buttons = []
            elif key == "spacemouse":
                self._last_rx.pop("motion_cmd", None)
                sn_running = False
                try:
                    sn_running = bool(
                        self.process_manager.statuses().get("spacenav", {}).get("running", False)
                    )
                except Exception:
                    sn_running = False
                if not sn_running:
                    self._last_rx.pop("spacemouse", None)
                    if hasattr(self, "_spacemouse_twist"):
                        self._spacemouse_twist = [0.0] * 6
                    if hasattr(self, "_spacemouse_buttons"):
                        self._spacemouse_buttons = []
                if self._teach.get("control_mode") == "spacemouse":
                    self._teach["control_mode"] = "idle"
                    self._teach["spacemouse_started_by_teach"] = False
            elif key == "orchestrator":
                self._last_rx.pop("motion_cmd", None)
                if hasattr(self, "_target_joints_rad"):
                    self._target_joints_rad = [None] * 6
                if hasattr(self, "_target_joints_deg"):
                    self._target_joints_deg = [None] * 6
            self._graph_cache = None
            self._graph_last_ts = 0.0

    def _publish_stop_once(self) -> None:
        try:
            self._pub_stop.publish(Empty())
        except Exception:
            pass

    def teach_set_mode(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        mode = str(payload.get("mode", "idle")).strip()
        force = bool(payload.get("force", False))
        if mode not in ("idle", "hand_drag", "spacemouse"):
            return {"ok": False, "message": f"未知操控模式: {mode}"}

        with self._lock:
            active = bool(self._teach["active"])
            drag_active = bool(self._teach["drag_active"])
            cur_drag_mode = str(self._teach["drag_mode"])
            cur_singular_wall = bool(self._teach["singular_wall"])
            j_rad = list(self._joints_rad)
            err_codes = list(self._joint_error_codes)
            snap_fail = self._teach_snapshot_unlocked()

        if mode != "idle" and not active:
            return {"ok": False, "teach": snap_fail, "message": "请先开启『人手标定模式』再切换操控方式"}

        pm_status = self.process_manager.statuses()
        sm_running = bool(pm_status.get("spacemouse", {}).get("running", False))
        orch_running = bool(pm_status.get("orchestrator", {}).get("running", False))

        if mode == "idle":
            msgs = []
            stop_ok = True
            if drag_active or force:
                dr = self._drag.stop_drag()
                if dr.get("ok"):
                    msgs.append("已退出拖动示教")
                else:
                    stop_ok = False
                    msgs.append(dr.get("message", "退出拖动示教未确认"))
                    if drag_active:
                        self.log_event("warn", f"[人手标定] {msgs[-1]}")
            if sm_running:
                sr = self.process_manager.stop("spacemouse")
                self.cleanup_module_cache("spacemouse")
                msgs.append(sr.get("message", "已停止 spacemouse"))
            else:
                self.cleanup_module_cache("spacemouse")
            self._publish_stop_once()
            with self._lock:
                self._teach["control_mode"] = "idle"
                self._teach["drag_active"] = False
                self._teach["spacemouse_started_by_teach"] = False
                snap = self._teach_snapshot_unlocked()
            msg = "已锁定机械臂" + (" | " + " · ".join(msgs) if msgs else "")
            self.log_event("info" if stop_ok else "warn", f"[人手标定] {msg}")
            return {"ok": stop_ok, "teach": snap, "message": msg}

        robot_ready = len(j_rad) == 6 and all(v is not None and math.isfinite(float(v)) for v in j_rad)
        if not robot_ready:
            return {"ok": False, "teach": snap_fail, "message": "机械臂关节数据未在线，禁止切换操控模式"}

        if mode == "hand_drag":
            if any(int(c) != 0 for c in err_codes):
                return {
                    "ok": False,
                    "teach": snap_fail,
                    "message": f"检测到关节故障码 {err_codes}，禁止进入拖动示教！请先排查清错",
                }
            if orch_running:
                return {
                    "ok": False,
                    "teach": snap_fail,
                    "message": "orchestrator 正在运行，请先停止轨迹节点再切换人手拖动",
                }
            if sm_running:
                sr = self.process_manager.stop("spacemouse")
                self.cleanup_module_cache("spacemouse")
                if not sr.get("ok"):
                    return {
                        "ok": False,
                        "teach": snap_fail,
                        "message": f"无法停止 SpaceMouse，拒绝进入拖动示教: {sr.get('message', '')}",
                    }
                deadline = time.monotonic() + 1.5
                while time.monotonic() < deadline:
                    st_now = self.process_manager.statuses()
                    if not st_now.get("spacemouse", {}).get("running", False) and not self._is_motion_cmd_online(0.5):
                        break
                    time.sleep(0.15)
                st_after = self.process_manager.statuses()
                if st_after.get("spacemouse", {}).get("running", False):
                    return {"ok": False, "teach": snap_fail, "message": "SpaceMouse 尚未完全退出，拒绝进入拖动示教"}
            if self._is_motion_cmd_online(0.5):
                return {
                    "ok": False,
                    "teach": snap_fail,
                    "message": "检测到运动指令话题仍活跃，禁止进入人手拖动示教",
                }

            self._publish_stop_once()
            drag_mode = str(payload.get("drag_mode") or cur_drag_mode).strip()
            if drag_mode not in DRAG_MODES:
                return {"ok": False, "teach": snap_fail, "message": f"未知拖动模式: {drag_mode}"}
            singular_wall = bool(payload.get("singular_wall", cur_singular_wall))
            dr = self._drag.start_drag(mode=drag_mode, singular_wall=singular_wall)
            if not dr.get("ok"):
                with self._lock:
                    self._teach["control_mode"] = "idle"
                    self._teach["drag_active"] = False
                    snap = self._teach_snapshot_unlocked()
                self.log_event("warn", f"[人手标定] {dr.get('message', '')}")
                return {"ok": False, "teach": snap, "message": dr.get("message", "开启拖动示教失败")}

            with self._lock:
                self._teach["control_mode"] = "hand_drag"
                self._teach["drag_active"] = True
                self._teach["drag_mode"] = drag_mode
                self._teach["singular_wall"] = singular_wall
                self._teach["spacemouse_started_by_teach"] = False
                snap = self._teach_snapshot_unlocked()
            msg = dr.get("message", "已进入人手拖动模式")
            self.log_event("info", f"[人手标定] {msg}")
            return {"ok": True, "teach": snap, "message": msg}

        # mode == "spacemouse"
        if orch_running:
            return {
                "ok": False,
                "teach": snap_fail,
                "message": "请先停止 orchestrator 再切换 SpaceMouse",
            }
        if drag_active:
            stop_dr = self._drag.stop_drag()
            if not stop_dr.get("ok"):
                self._publish_stop_once()
                msg = f"退出拖动示教失败，出于安全拒绝启动 SpaceMouse: {stop_dr.get('message', '')}"
                self.log_event("error", f"[人手标定] {msg}")
                return {"ok": False, "teach": snap_fail, "message": msg}
            with self._lock:
                self._teach["drag_active"] = False
            time.sleep(0.25)

        started_by_teach = False
        if not sm_running:
            sr = self.process_manager.start("spacemouse", {})
            if not sr.get("ok"):
                with self._lock:
                    self._teach["control_mode"] = "idle"
                    snap = self._teach_snapshot_unlocked()
                msg = f"启动 SpaceMouse 失败: {sr.get('message', '')}"
                self.log_event("warn", f"[人手标定] {msg}")
                return {"ok": False, "teach": snap, "message": msg}
            started_by_teach = True

        with self._lock:
            self._teach["control_mode"] = "spacemouse"
            self._teach["drag_active"] = False
            self._teach["spacemouse_started_by_teach"] = bool(started_by_teach or self._teach["spacemouse_started_by_teach"])
            snap = self._teach_snapshot_unlocked()
        msg = "已切换至 SpaceMouse 操控（已自动连接 spacenavd 与 SpaceMouse 节点，按住左键死手开关才可运动）"
        self.log_event("info", f"[人手标定] {msg}")
        return {"ok": True, "teach": snap, "message": msg}

    def teach_control(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        action = str(payload.get("action", "")).strip()

        if action == "start_session":
            with self._lock:
                j_rad = list(self._joints_rad)
                robot_ready = len(j_rad) == 6 and all(v is not None and math.isfinite(float(v)) for v in j_rad)
                if not robot_ready:
                    return {
                        "ok": False,
                        "teach": self._teach_snapshot_unlocked(),
                        "message": "机械臂数据未在线，无法开启人手标定模式",
                    }
                session_name = str(payload.get("session_name") or "").strip() or time.strftime("teach_%Y%m%d_%H%M%S")
                self._teach["active"] = True
                self._teach["session_name"] = session_name
                self._teach["control_mode"] = "idle"
                self._teach["drag_active"] = False
                self._teach["checkpoints"] = []
                self._teach["endpoint"] = None
                self._teach["endpoint_locked"] = False
                self._teach["spacemouse_started_by_teach"] = False
                snap = self._teach_snapshot_unlocked()
            msg = f"已开启人手标定模式: {session_name}（当前已锁臂，可切换拖动或 SpaceMouse）"
            self.log_event("info", f"[人手标定] {msg}")
            return {"ok": True, "teach": snap, "message": msg}

        if action == "stop_session":
            mode_res = self.teach_set_mode({"mode": "idle", "force": True})
            self.cleanup_module_cache("spacemouse")
            with self._lock:
                self._teach["active"] = False
                self._teach["control_mode"] = "idle"
                self._teach["drag_active"] = False
                self._teach["spacemouse_started_by_teach"] = False
                if hasattr(self, "_preview_ghost"):
                    self._preview_ghost = None
                snap = self._teach_snapshot_unlocked()
            msg = "已结束人手标定，已终止关联进程并清理缓存"
            if not mode_res.get("ok"):
                msg += f"（提示: {mode_res.get('message', '')}）"
            self.log_event("info", f"[人手标定] {msg}")
            return {"ok": bool(mode_res.get("ok", True)), "teach": snap, "message": msg}

        if action == "add_checkpoint":
            with self._lock:
                snap_cur = self._teach_snapshot_unlocked()
                if not self._teach["active"]:
                    return {"ok": False, "teach": snap_cur, "message": "请先开启『人手标定模式』"}
                if self._teach["endpoint"] is not None:
                    return {
                        "ok": False,
                        "teach": snap_cur,
                        "message": "已标定终点，禁止继续标点！请先删除终点后再添加检查点",
                    }
                custom_name = str(payload.get("name") or "").strip()
                name = custom_name or f"CP{len(self._teach['checkpoints']) + 1}"
                overrides = {
                    k: payload[k]
                    for k in ("task", "tool", "tool_action", "tool_params", "hold_monitor", "on_fail", "dwell_s", "stop_at_point")
                    if k in payload
                }
                wp = self._capture_live_waypoint_unlocked(
                    name=name,
                    role="checkpoint",
                    motion_type=str(payload.get("motion_type") or "joint_scurve"),
                    stop_at_point=bool(payload.get("stop_at_point", False)),
                    tool_action=str(payload.get("tool_action") or "none"),
                    capture_live_tool=bool(payload.get("capture_live_tool", True)),
                    tool_overrides=overrides,
                )
                if wp is None:
                    return {"ok": False, "teach": snap_cur, "message": "当前关节或末端位姿无效，无法标定检查点"}
                self._teach["checkpoints"].append(wp)
                snap = self._teach_snapshot_unlocked()
            msg = f"已标定检查点 {wp['name']} (XYZ={wp['tcp_mm']} mm)"
            self.log_event("info", f"[人手标定] {msg}")
            return {"ok": True, "waypoint": wp, "teach": snap, "message": msg}

        if action == "set_endpoint":
            with self._lock:
                snap_cur = self._teach_snapshot_unlocked()
                if not self._teach["active"]:
                    return {"ok": False, "teach": snap_cur, "message": "请先开启『人手标定模式』"}
                if self._teach["endpoint"] is not None:
                    return {
                        "ok": False,
                        "teach": snap_cur,
                        "message": "终点已标定且已锁定，请先删除当前终点再重新标定",
                    }
                custom_name = str(payload.get("name") or "").strip()
                overrides = {
                    k: payload[k]
                    for k in ("task", "tool", "tool_action", "tool_params", "hold_monitor", "on_fail", "dwell_s", "stop_at_point")
                    if k in payload
                }
                ep = self._capture_live_waypoint_unlocked(
                    name=custom_name or "终点",
                    role="end",
                    motion_type=str(payload.get("motion_type") or "joint_scurve"),
                    stop_at_point=True,
                    tool_action=str(payload.get("tool_action") or "none"),
                    capture_live_tool=bool(payload.get("capture_live_tool", True)),
                    tool_overrides=overrides,
                )
                if ep is None:
                    return {"ok": False, "teach": snap_cur, "message": "当前关节或末端位姿无效，无法标定终点"}
                self._teach["endpoint"] = ep
                self._teach["endpoint_locked"] = True
                snap = self._teach_snapshot_unlocked()
            msg = f"已标定终点并锁定 (XYZ={ep['tcp_mm']} mm)；如需修改请先点击「删除终点」"
            self.log_event("info", f"[人手标定] {msg}")
            return {"ok": True, "waypoint": ep, "teach": snap, "message": msg}

        if action == "delete_endpoint":
            with self._lock:
                self._teach["endpoint"] = None
                self._teach["endpoint_locked"] = False
                snap = self._teach_snapshot_unlocked()
            msg = "已删除终点，已解锁继续标定检查点/终点"
            self.log_event("info", f"[人手标定] {msg}")
            return {"ok": True, "teach": snap, "message": msg}

        if action == "delete_checkpoint":
            try:
                idx = int(payload.get("index", -1))
            except (TypeError, ValueError):
                return {"ok": False, "message": "非法检查点索引"}
            with self._lock:
                cps = self._teach["checkpoints"]
                if idx < 0 or idx >= len(cps):
                    return {"ok": False, "teach": self._teach_snapshot_unlocked(), "message": f"检查点索引越界: {idx}"}
                removed = cps.pop(idx)
                self._renumber_default_checkpoints_unlocked()
                snap = self._teach_snapshot_unlocked()
            msg = f"已删除检查点 {removed.get('name', idx + 1)}"
            self.log_event("info", f"[人手标定] {msg}")
            return {"ok": True, "teach": snap, "message": msg}

        if action == "clear_all":
            with self._lock:
                self._teach["checkpoints"] = []
                self._teach["endpoint"] = None
                self._teach["endpoint_locked"] = False
                snap = self._teach_snapshot_unlocked()
            msg = "已清空全部检查点与终点"
            self.log_event("info", f"[人手标定] {msg}")
            return {"ok": True, "teach": snap, "message": msg}

        if action == "sync_live_tool_state":
            with self._lock:
                inferred = self._infer_tool_fields_from_live_unlocked()
            return sanitize_json({
                "ok": True,
                "live_tool": inferred,
                "message": f"已捕获当前工具状态: {inferred.get('tool')} / {inferred.get('tool_action')}",
            })

        if action == "update_checkpoint":
            kind = str(payload.get("kind") or "cp").strip()
            idx = int(payload.get("index", -1))
            sync_live = bool(payload.get("sync_from_live_tool", False))
            with self._lock:
                if kind == "end":
                    if self._teach["endpoint"] is None:
                        return {"ok": False, "teach": self._teach_snapshot_unlocked(), "message": "当前无终点可更新"}
                    cur = dict(self._teach["endpoint"])
                else:
                    cps = self._teach["checkpoints"]
                    if idx < 0 or idx >= len(cps):
                        return {"ok": False, "teach": self._teach_snapshot_unlocked(), "message": f"检查点索引越界: {idx}"}
                    cur = dict(cps[idx])
                if sync_live:
                    cur.update(self._infer_tool_fields_from_live_unlocked())
                for k in ("name", "motion_type", "stop_at_point", "task", "tool", "tool_action", "tool_params", "hold_monitor", "on_fail", "dwell_s"):
                    if k in payload and payload[k] is not None:
                        cur[k] = payload[k]
                if "tool_action" in payload and "stop_at_point" not in payload and cur.get("tool_action") != "none":
                    cur["stop_at_point"] = True
                norm_wp = normalize_checkpoint_tool_fields(cur)
                if kind == "end":
                    self._teach["endpoint"] = norm_wp
                else:
                    self._teach["checkpoints"][idx] = norm_wp
                snap = self._teach_snapshot_unlocked()
            msg = f"已更新 {norm_wp.get('name', '点位')} 状态: {norm_wp.get('tool')} / {norm_wp.get('tool_action')}"
            self.log_event("info", f"[人手标定] {msg}")
            return sanitize_json({"ok": True, "waypoint": norm_wp, "teach": snap, "message": msg})

        if action == "save_waypoints":
            with self._lock:
                session_name = str(payload.get("session_name") or self._teach["session_name"]).strip()
                cps = [dict(cp) for cp in self._teach["checkpoints"]]
                ep = dict(self._teach["endpoint"]) if isinstance(self._teach["endpoint"], dict) else None
            res = self.yaml_store.save_taught_waypoints(session_name, cps, ep)
            with self._lock:
                if res.get("ok"):
                    self._teach["last_saved_dir"] = str(res.get("dir", ""))
                snap = self._teach_snapshot_unlocked()
            self.log_event("info" if res.get("ok") else "warn", f"[人手标定] {res.get('message', '')}")
            res["teach"] = snap
            return res

        return {"ok": False, "message": f"未知标定动作: {action}"}

    def safe_shutdown(self) -> None:
        with self._lock:
            drag_active = bool(self._teach.get("drag_active", False))
        if drag_active:
            try:
                self._drag.stop_drag()
            except Exception:
                pass
            with self._lock:
                self._teach["drag_active"] = False
                self._teach["control_mode"] = "idle"

    def call_emergency_stop(self) -> Dict[str, Any]:
        # 1. Immediate burst publish to RM65 move_stop_cmd
        for _ in range(3):
            self._pub_stop.publish(Empty())
        details = ["已发送 3 次 /rm_driver/move_stop_cmd"]

        # 1b. If in drag-teach mode, exit immediately
        with self._lock:
            drag_active = bool(self._teach.get("drag_active", False))
        if drag_active:
            try:
                dr = self._drag.stop_drag()
                details.append("拖动示教已退出" if dr.get("ok") else f"退出拖动未确认: {dr.get('message', '')}")
            except Exception as exc:
                details.append(f"退出拖动异常: {exc}")
            with self._lock:
                self._teach["drag_active"] = False
                self._teach["control_mode"] = "idle"

        # 2. Best-effort stop trajectory replay
        if self._cli_traj_rep.service_is_ready():
            r_req = TrajectoryReplayControl.Request()
            r_req.action = "stop"
            try:
                r = self._call_service_sync(self._cli_traj_rep, r_req, timeout_s=0.8)
                details.append(f"回放停止: {'OK' if (r and r.success) else '未确认'}")
            except Exception as exc:
                details.append(f"回放停止异常: {exc}")

        # 3. Best-effort stop screwdriver and suction
        if self._cli_tool.service_is_ready():
            for target in ("screwdriver", "suction"):
                t_req = ToolControl.Request()
                t_req.target = target
                t_req.action = "stop"
                try:
                    t_resp = self._call_service_sync(self._cli_tool, t_req, timeout_s=0.8)
                    if t_resp is not None and t_resp.success:
                        details.append(f"{target} 已停")
                except Exception:
                    pass

        msg = "急停已触发 | " + " · ".join(details)
        self.log_event("error", msg)
        return {"ok": True, "message": msg}

    def get_ros_graph(self, force: bool = False) -> Dict[str, Any]:
        now_mono = time.monotonic()
        if not force and self._graph_cache is not None and (now_mono - self._graph_last_ts) < 1.0:
            # Refresh live rate stats on cached graph without expensive DDS queries
            cached = dict(self._graph_cache)
            core_updated = []
            motion_active = False
            for item in cached["core_topics"]:
                st = self._rate_tracker.stats(item["name"], now_mono)
                row = dict(item)
                row["hz"] = st["hz"]
                row["age_ms"] = st["age_ms"]
                row["count"] = st["count"]
                row["summary"] = st["summary"]
                if st["age_ms"] is not None and st["age_ms"] <= 2000.0:
                    row["status"] = "active"
                elif row["pubs"] > 0:
                    row["status"] = "idle"
                else:
                    row["status"] = "offline"
                if row["category"] == "motion_guard" and (row["status"] == "active" or row["pubs"] > 0):
                    motion_active = True
                core_updated.append(row)
            cached["core_topics"] = core_updated
            cached["motion_cmd_active"] = motion_active
            return cached

        nodes_set = set()
        try:
            for name, ns in self.get_node_names_and_namespaces():
                ns_clean = ns.rstrip("/")
                full = f"{ns_clean}/{name}" if ns_clean else f"/{name}"
                nodes_set.add(full)
        except Exception:
            pass

        topics_map: Dict[str, List[str]] = {}
        try:
            for tname, ttypes in self.get_topic_names_and_types():
                topics_map[tname] = list(ttypes)
        except Exception:
            pass

        all_topics = []
        pub_sub_cache: Dict[str, tuple] = {}
        for tname in sorted(topics_map.keys()):
            try:
                pubs = int(self.count_publishers(tname))
                subs = int(self.count_subscribers(tname))
            except Exception:
                pubs, subs = 0, 0
            pub_sub_cache[tname] = (pubs, subs)
            all_topics.append({
                "name": tname,
                "types": topics_map[tname],
                "pubs": pubs,
                "subs": subs,
            })

        core_topics = []
        motion_active = False
        for spec in CORE_TOPIC_SPECS:
            tname = spec["name"]
            if tname in pub_sub_cache:
                pubs, subs = pub_sub_cache[tname]
            else:
                try:
                    pubs = int(self.count_publishers(tname))
                    subs = int(self.count_subscribers(tname))
                except Exception:
                    pubs, subs = 0, 0
            st = self._rate_tracker.stats(tname, now_mono)
            if st["age_ms"] is not None and st["age_ms"] <= 2000.0:
                status = "active"
            elif pubs > 0:
                status = "idle"
            else:
                status = "offline"
            if spec["category"] == "motion_guard" and (status == "active" or pubs > 0):
                motion_active = True
            core_topics.append({
                "name": tname,
                "label": spec["label"],
                "category": spec["category"],
                "type": spec["type"],
                "pubs": pubs,
                "subs": subs,
                "hz": st["hz"],
                "age_ms": st["age_ms"],
                "count": st["count"],
                "status": status,
                "summary": st["summary"],
            })

        graph = {
            "updated_at": time.strftime("%H:%M:%S"),
            "nodes": sorted(nodes_set),
            "core_topics": core_topics,
            "all_topics": all_topics,
            "motion_cmd_active": motion_active,
            "spacenavd_active": _is_spacenavd_socket_ready(),
        }
        self._graph_cache = graph
        self._graph_last_ts = now_mono
        return sanitize_json(graph)

    def snapshot(self) -> Dict[str, Any]:
        now_mono = time.monotonic()
        ros_graph = self.get_ros_graph(force=False)
        with self._lock:
            def _online(key: str, max_age: float = 1.5) -> bool:
                ts = self._last_rx.get(key)
                return ts is not None and (now_mono - ts) <= max_age

            online = {
                "robot": _online("robot", 1.5),
                "aggregator": _online("aggregator", 1.5),
                "tool_manager": _online("tool_manager", 1.5),
                "orchestrator": self._cli_traj_rep.service_is_ready(),
                "data_recorder": _online("data_recorder", 2.5) or self._cli_rec.service_is_ready(),
                "spacemouse": _online("spacemouse", 1.5),
                "spacenav_node": any(n in ("/spacenav_node", "/spacenav") for n in ros_graph.get("nodes", [])),
                "spacenavd_active": bool(ros_graph.get("spacenavd_active", False)),
                "spacemouse_node": self._param_clients["spacemouse"]["get"].service_is_ready(),
                "motion_cmd_active": bool(ros_graph.get("motion_cmd_active", False)),
            }
            snap = {
                "ts": time.strftime("%H:%M:%S"),
                "online": online,
                "tool_state": dict(self._tool_state),
                "recorder_status": dict(self._recorder_status),
                "robot": {
                    "joints_deg": list(self._joints_deg),
                    "joints_rad": list(self._joints_rad),
                    "tcp_pose": dict(self._tcp_pose),
                    "force_raw": list(self._force_raw),
                    "force_comp": list(self._force_comp),
                    "force_zero": list(self._force_zero),
                    "gravity_comp_valid": self._gravity_comp_valid,
                    "active_gravity_profile": self._active_gravity_profile,
                },
                "spacemouse": {
                    "twist": list(self._spacemouse_twist),
                    "buttons": list(self._spacemouse_buttons),
                },
                "ghost": {
                    "cmd_active": _online("motion_cmd", 1.5),
                    "cmd_joints_rad": list(self._target_joints_rad),
                    "cmd_joints_deg": list(self._target_joints_deg),
                    "cmd_pose": dict(self._target_pose),
                    "preview": dict(self._preview_ghost) if self._preview_ghost is not None else None,
                },
                "teach": self._teach_snapshot_unlocked(),
                "events": list(self._events),
            }

        snap["ros_graph"] = ros_graph
        snap["processes"] = self.process_manager.statuses()
        snap["gravity_profiles"] = self.yaml_store.read_gravity_profiles()
        snap["trajectories"] = self.yaml_store.list_trajectories()
        snap["recordings"] = self.yaml_store.list_recordings()
        snap["disk_free_gib"] = self.yaml_store.disk_free_gib()
        return sanitize_json(snap)
