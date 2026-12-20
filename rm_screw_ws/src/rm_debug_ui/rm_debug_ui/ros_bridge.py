"""ROS 2 Humble bridge node for rm_debug_ui (zero-dependency, thread-safe)."""

from collections import deque
import datetime
import json
import math
import os
import socket
import threading
import time
from typing import Any, Dict, List, Optional, Tuple

from geometry_msgs.msg import Pose, Twist
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import qos_profile_parameters, qos_profile_sensor_data
from sensor_msgs.msg import JointState, Joy
from std_msgs.msg import Empty, String

from rm_ros_interfaces.msg import Armcurrentstatus, Cartepos, Jointerrorcode, Jointpos, Sixforce
from rm_screw_interfaces.msg import RecorderStatus, SyncedRobotState, ToolSystemState
from rm_screw_interfaces.srv import RecordControl, SetToolProfile, ToolControl
from rm_task_orchestrator.srv import TrajectoryRecordControl, TrajectoryReplayControl

from rm_debug_ui.drag_controller import DRAG_MODES, RealManDragController
from rm_debug_ui.yaml_store import (
    DEFAULT_TCP_OFFSETS_M,
    derive_checkpoints_and_endpoint,
    normalize_checkpoint_tool_fields,
    normalize_step_fields,
    steps_from_v1_doc,
)


_SPNAV_SOCKETS = ("/run/spnav.sock", "/var/run/spnav.sock")

SENSOR_FORCE_BIAS_N: Tuple[float, float, float] = (3.51, -6.09, 1.50)
GRAVITY_M_S2: float = 9.80665

RM65_ARM_STATUS_NAMES: Dict[int, str] = {
    0: "RM_IDLE_E",
    1: "RM_MOVE_L_E",
    2: "RM_MOVE_J_E",
    3: "RM_MOVE_C_E",
    4: "RM_MOVE_S_E",
    5: "RM_MOVE_THROUGH_JOINT_E",
    6: "RM_MOVE_THROUGH_POSE_E",
    7: "RM_MOVE_THROUGH_FORCE_POSE_E",
    8: "RM_MOVE_THROUGH_CURRENT_E",
    9: "RM_STOP_E",
    10: "RM_SLOW_STOP_E",
    11: "RM_PAUSE_E",
    12: "RM_CURRENT_DRAG_E",
    13: "RM_SENSOR_DRAG_E",
    14: "RM_TECH_DEMONSTRATION_E",
    15: "RM_TRAJECTORY_REPRODUCTON_E",
    16: "RM_MOVE_INIT_POSITION_E",
    17: "RM_MOVEV_CANFD_E",
}


def _default_task_runner() -> Dict[str, Any]:
    return {
        "state": "IDLE",
        "phase": "IDLE",
        "step_id": "",
        "step_name": "",
        "step_index": 0,
        "total_steps": 0,
        "dwell_elapsed_s": 0.0,
        "dwell_total_s": 0.0,
        "hold_monitor": "none",
        "message": "",
    }


def _default_tool_state() -> Dict[str, Any]:
    return {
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


def _default_recorder_status() -> Dict[str, Any]:
    return {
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


def _safe_float(val: Any, default: float = 0.0) -> float:
    if val is None or isinstance(val, bool):
        return default
    try:
        f = float(val)
    except (TypeError, ValueError):
        return default
    return f if math.isfinite(f) else default


def _safe_int(val: Any, default: int = 0) -> int:
    if val is None or isinstance(val, bool):
        return default
    try:
        return int(val)
    except (TypeError, ValueError):
        try:
            f = float(val)
            return int(f) if math.isfinite(f) else default
        except (TypeError, ValueError):
            return default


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
        if not math.isfinite(val):
            raise ValueError("参数值不能为 NaN 或 Inf")
        pv.type = ParameterType.PARAMETER_DOUBLE
        pv.double_value = val
    elif isinstance(val, str):
        pv.type = ParameterType.PARAMETER_STRING
        pv.string_value = val
    elif isinstance(val, list):
        if len(val) == 0:
            raise ValueError("数组参数不能为空")
        if all(isinstance(x, bool) for x in val):
            pv.type = ParameterType.PARAMETER_BOOL_ARRAY
            pv.bool_array_value = list(val)
        elif all(isinstance(x, int) and not isinstance(x, bool) for x in val):
            pv.type = ParameterType.PARAMETER_INTEGER_ARRAY
            pv.integer_array_value = list(val)
        elif all(isinstance(x, (int, float)) and not isinstance(x, bool) for x in val):
            flts = [float(x) for x in val]
            if not all(math.isfinite(x) for x in flts):
                raise ValueError("数组参数包含 NaN 或 Inf")
            pv.type = ParameterType.PARAMETER_DOUBLE_ARRAY
            pv.double_array_value = flts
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
    bool_keys = {
        "enable_safety_height_guard",
        "enable_auto_arch_replan",
        "require_deadman",
        "bench_bypass_interlocks",
        "screwdriver_bench_mode",
    }
    str_keys = {"tool_profile", "control_frame"}
    list_keys = {"tcp_offset_xyz", "axis_signs"}
    if key in bool_keys:
        if isinstance(val, str):
            return val.strip().lower() in ("true", "1", "yes", "on")
        return bool(val)
    if key in str_keys:
        return str(val)
    if key in list_keys:
        if not isinstance(val, list) or len(val) == 0:
            raise ValueError(f"{key} 必须是非空数组")
        flts = [float(x) for x in val]
        if not all(math.isfinite(x) for x in flts):
            raise ValueError(f"{key} 包含非有限数值 (NaN/Inf)")
        return flts
    f = float(val)
    if not math.isfinite(f):
        raise ValueError(f"{key} 不能为 NaN 或 Inf")
    return f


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
    {"name": "/rm_driver/udp_arm_current_status", "label": "机械臂状态码", "category": "telemetry", "type": "rm_ros_interfaces/msg/Armcurrentstatus"},
    {"name": "/rm_driver/udp_joint_error_code", "label": "关节故障码", "category": "telemetry", "type": "rm_ros_interfaces/msg/Jointerrorcode"},
    {"name": "/synced_robot_state", "label": "12 路同步状态", "category": "recorder", "type": "rm_screw_interfaces/msg/SyncedRobotState"},
    {"name": "/data_recorder/status", "label": "录制健康状态", "category": "recorder", "type": "rm_screw_interfaces/msg/RecorderStatus"},
    {"name": "/trajectory_replayer/status", "label": "任务执行状态", "category": "recorder", "type": "std_msgs/msg/String"},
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
        declare_node_params: bool = False,
    ):
        super().__init__("rm_debug_ui_node")
        if declare_node_params:
            self.declare_parameter("host", "0.0.0.0")
            self.declare_parameter("port", 8088)
            self.declare_parameter("workspace_src_dir", "")
            self.declare_parameter("trajectories_root", "")
            self.declare_parameter("recordings_root", "")
            self.declare_parameter("robot_ip", str(robot_ip))
            self.declare_parameter("robot_port", int(robot_port))

        self.process_manager = process_manager
        self.yaml_store = yaml_store
        self._drag = drag_controller or RealManDragController(host=robot_ip, port=robot_port)
        self._cb_group = ReentrantCallbackGroup()
        self._lock = threading.Lock()
        self._mode_lock = threading.Lock()
        self._graph_lock = threading.Lock()
        self._fs_cache_lock = threading.Lock()
        self._events: deque = deque(maxlen=100)

        self._last_rx: Dict[str, float] = {}
        self._rate_tracker = TopicRateTracker(window_s=2.0)
        self._graph_cache: Optional[Dict[str, Any]] = None
        self._graph_last_ts: float = 0.0

        # 2.5s TTL cache for filesystem scans in snapshot()
        self._fs_cache: Dict[str, Any] = {}
        self._fs_cache_ts: float = 0.0
        self._fs_cache_ttl_s: float = 2.5

        # 2.0s TTL cache for /tool_manager_node bench bypass flags
        self._tool_bypass_cache: Dict[str, bool] = {
            "bench_bypass_interlocks": False,
            "screwdriver_bench_mode": False,
        }
        self._tool_bypass_ts: float = 0.0
        self._tool_bypass_polling: bool = False

        self._shutting_down = threading.Event()
        self._tool_state: Dict[str, Any] = _default_tool_state()
        self._prev_gripper_grasped: bool = False
        self._recorder_status: Dict[str, Any] = _default_recorder_status()
        self._task_runner: Dict[str, Any] = _default_task_runner()

        self._joints_deg: List[Optional[float]] = [None] * 6
        self._joints_rad: List[Optional[float]] = [None] * 6
        self._tcp_pose: Dict[str, Any] = {"x": None, "y": None, "z": None, "qx": None, "qy": None, "qz": None, "qw": None}
        self._force_raw: List[Optional[float]] = [None] * 6
        self._force_window: deque = deque(maxlen=20)
        self._estimated_mass_kg: Optional[float] = None
        self._force_comp: List[Optional[float]] = [None] * 6
        self._force_zero: List[Optional[float]] = [None] * 6
        self._gravity_comp_valid: bool = False
        self._active_gravity_profile: str = ""
        self._arm_current_status: Optional[int] = None
        self._arm_status_name: str = "UNKNOWN"
        self._joint_error_codes: List[int] = [0] * 6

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

        self._teach: Dict[str, Any] = {
            "active": False,
            "session_name": "",
            "control_mode": "idle",        # "idle" | "hand_drag" | "spacemouse"
            "drag_active": False,
            "drag_mode": "multi_6d",       # "multi_6d" | "multi_pos" | "current_loop"
            "singular_wall": True,
            "steps": [],
            "checkpoints": [],
            "endpoint": None,
            "endpoint_locked": False,
            "blockly_state": None,
            "last_saved_dir": "",
            "spacemouse_started_by_teach": False,
        }

        # Subscriptions
        self.create_subscription(ToolSystemState, "/tool_manager/state", self._on_tool_state, 10, callback_group=self._cb_group)
        self.create_subscription(RecorderStatus, "/data_recorder/status", self._on_recorder_status, 10, callback_group=self._cb_group)
        self.create_subscription(SyncedRobotState, "/synced_robot_state", self._on_synced_state, 10, callback_group=self._cb_group)
        self.create_subscription(String, "/trajectory_replayer/status", self._on_task_runner_status, 10, callback_group=self._cb_group)
        self.create_subscription(JointState, "/joint_states", self._on_joint_states, 20, callback_group=self._cb_group)
        self.create_subscription(Pose, "/rm_driver/udp_arm_position", self._on_arm_pose, 20, callback_group=self._cb_group)
        self.create_subscription(Sixforce, "/rm_driver/udp_six_force", self._on_six_force, 20, callback_group=self._cb_group)
        self.create_subscription(Sixforce, "/rm_driver/udp_six_zero_force", self._on_six_zero_force, 20, callback_group=self._cb_group)
        self.create_subscription(Armcurrentstatus, "/rm_driver/udp_arm_current_status", self._on_arm_current_status, qos_profile_sensor_data, callback_group=self._cb_group)
        self.create_subscription(Jointerrorcode, "/rm_driver/udp_joint_error_code", self._on_joint_error_code, qos_profile_sensor_data, callback_group=self._cb_group)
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

    def invalidate_fs_cache(self) -> None:
        lock = getattr(self, "_fs_cache_lock", None)
        if lock is not None:
            with lock:
                self._fs_cache = {}
                self._fs_cache_ts = 0.0
        ys = getattr(self, "yaml_store", None)
        if ys is not None and hasattr(ys, "invalidate_cache"):
            ys.invalidate_cache()

    def _get_fs_cached(self) -> Dict[str, Any]:
        now_mono = time.monotonic()
        with self._fs_cache_lock:
            if self._fs_cache and (now_mono - self._fs_cache_ts) < self._fs_cache_ttl_s:
                return self._fs_cache
        data = {
            "gravity_profiles": self.yaml_store.read_gravity_profiles(),
            "trajectories": self.yaml_store.list_trajectories(),
            "recordings": self.yaml_store.list_recordings(),
            "disk_free_gib": self.yaml_store.disk_free_gib(),
        }
        with self._fs_cache_lock:
            self._fs_cache = data
            self._fs_cache_ts = time.monotonic()
        return data

    def _mark(self, key: str) -> None:
        self._last_rx[key] = time.monotonic()

    def _track(self, topic: str, summary: str = "") -> None:
        tracker = getattr(self, "_rate_tracker", None)
        if tracker is not None:
            tracker.record(topic, summary)

    def _is_robot_fresh_unlocked(self, max_age_s: float = 2.0) -> bool:
        ts = self._last_rx.get("robot")
        if ts is None:
            return False
        return (time.monotonic() - ts) <= max_age_s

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
        vals = [float(p.x), float(p.y), float(p.z), float(q.x), float(q.y), float(q.z), float(q.w)]
        with self._lock:
            self._mark("motion_cmd")
            if all(math.isfinite(v) for v in vals):
                self._target_pose = {
                    "x": vals[0], "y": vals[1], "z": vals[2],
                    "qx": vals[3], "qy": vals[4], "qz": vals[5], "qw": vals[6],
                }
        self._track("/rm_driver/movep_canfd_cmd", f"活跃! xyz=({p.x:.3f}, {p.y:.3f}, {p.z:.3f})")

    def _on_task_runner_status(self, msg: String) -> None:
        raw = str(msg.data or "").strip()
        if not raw:
            return
        try:
            obj = json.loads(raw)
        except json.JSONDecodeError:
            return
        if not isinstance(obj, dict):
            return
        merged = _default_task_runner()
        merged.update(obj)
        with self._lock:
            self._mark("task_runner")
            self._task_runner = merged
        self._track(
            "/trajectory_replayer/status",
            f"{merged.get('state', 'IDLE')} {merged.get('step_name', '')}".strip(),
        )

    def _on_arm_current_status(self, msg: Armcurrentstatus) -> None:
        code = int(getattr(msg, "arm_current_status", -1))
        name = RM65_ARM_STATUS_NAMES.get(code, f"UNKNOWN({code})")
        with self._lock:
            self._mark("robot")
            self._arm_current_status = code
            self._arm_status_name = name
        self._track("/rm_driver/udp_arm_current_status", f"{name} ({code})")

    def _on_joint_error_code(self, msg: Jointerrorcode) -> None:
        raw = list(getattr(msg, "joint_error", []))
        codes = [int(v) for v in raw[:6]]
        while len(codes) < 6:
            codes.append(0)
        with self._lock:
            self._mark("robot")
            self._joint_error_codes = codes
        nonzero = [c for c in codes if c != 0]
        self._track("/rm_driver/udp_joint_error_code", f"err={codes}" if nonzero else "OK")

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
            self._prev_gripper_grasped = bool(self._tool_state.get("gripper_grasped", False))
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
        names = list(getattr(msg, "name", []) or [])
        target_names = [f"joint{i}" for i in range(1, 7)]
        if len(names) >= 6 and all(tn in names for tn in target_names):
            name_to_idx = {n: i for i, n in enumerate(names)}
            try:
                vals = [float(msg.position[name_to_idx[tn]]) for tn in target_names]
            except (IndexError, TypeError, ValueError):
                return
        else:
            try:
                vals = [float(v) for v in msg.position[:6]]
            except (TypeError, ValueError):
                return
        if not all(math.isfinite(v) for v in vals):
            return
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
        vals = [
            float(msg.position.x),
            float(msg.position.y),
            float(msg.position.z),
            float(msg.orientation.x),
            float(msg.orientation.y),
            float(msg.orientation.z),
            float(msg.orientation.w),
        ]
        if not all(math.isfinite(v) for v in vals):
            return
        with self._lock:
            self._mark("robot")
            self._tcp_pose = {
                "x": vals[0],
                "y": vals[1],
                "z": vals[2],
                "qx": vals[3],
                "qy": vals[4],
                "qz": vals[5],
                "qw": vals[6],
            }
        self._track(
            "/rm_driver/udp_arm_position",
            f"xyz=({vals[0]:.3f}, {vals[1]:.3f}, {vals[2]:.3f}) m",
        )

    def _update_mass_estimate_unlocked(self, fx: float, fy: float, fz: float) -> None:
        fw = getattr(self, "_force_window", None)
        if fw is None:
            return
        fw.append((fx, fy, fz))
        n = len(fw)
        if n == 0:
            self._estimated_mass_kg = None
            return
        avg_x = sum(v[0] for v in fw) / n
        avg_y = sum(v[1] for v in fw) / n
        avg_z = sum(v[2] for v in fw) / n
        dx = avg_x - SENSOR_FORCE_BIAS_N[0]
        dy = avg_y - SENSOR_FORCE_BIAS_N[1]
        dz = avg_z - SENSOR_FORCE_BIAS_N[2]
        mag = math.sqrt(dx * dx + dy * dy + dz * dz)
        mass = mag / GRAVITY_M_S2
        self._estimated_mass_kg = round(mass, 3) if math.isfinite(mass) else None

    def _on_six_force(self, msg: Sixforce) -> None:
        vals = [
            float(msg.force_fx), float(msg.force_fy), float(msg.force_fz),
            float(msg.force_mx), float(msg.force_my), float(msg.force_mz),
        ]
        if not all(math.isfinite(v) for v in vals):
            return
        with self._lock:
            self._mark("robot")
            self._force_raw = vals
            if hasattr(self, "_update_mass_estimate_unlocked"):
                self._update_mass_estimate_unlocked(vals[0], vals[1], vals[2])
        self._track(
            "/rm_driver/udp_six_force",
            f"F=({vals[0]:.2f}, {vals[1]:.2f}, {vals[2]:.2f}) N",
        )

    def _on_six_zero_force(self, msg: Sixforce) -> None:
        vals = [
            float(msg.force_fx), float(msg.force_fy), float(msg.force_fz),
            float(msg.force_mx), float(msg.force_my), float(msg.force_mz),
        ]
        if not all(math.isfinite(v) for v in vals):
            return
        with self._lock:
            self._mark("robot")
            self._force_zero = vals
        self._track(
            "/rm_driver/udp_six_zero_force",
            f"F0=({vals[0]:.2f}, {vals[1]:.2f}, {vals[2]:.2f}) N",
        )

    def _on_spacenav_twist(self, msg: Twist) -> None:
        vals = [
            float(msg.linear.x), float(msg.linear.y), float(msg.linear.z),
            float(msg.angular.x), float(msg.angular.y), float(msg.angular.z),
        ]
        if not all(math.isfinite(v) for v in vals):
            return
        with self._lock:
            self._mark("spacemouse")
            self._spacemouse_twist = vals
        self._track(
            "/spacenav/twist",
            f"v=({vals[0]:.2f}, {vals[1]:.2f}, {vals[2]:.2f})",
        )

    def _on_spacenav_joy(self, msg: Joy) -> None:
        btns = [int(b) for b in msg.buttons]
        with self._lock:
            self._mark("spacemouse")
            self._spacemouse_buttons = btns
        self._track("/spacenav/joy", f"buttons={btns}")

    def _call_service_sync(self, client: Any, req: Any, timeout_s: float = 3.0) -> Optional[Any]:
        shut = getattr(self, "_shutting_down", None)
        if shut is not None and shut.is_set():
            return None
        if hasattr(client, "handle"):
            try:
                if not rclpy.ok():
                    return None
            except Exception:
                return None
        try:
            ready = client.wait_for_service(timeout_sec=min(0.8, timeout_s))
        except Exception as exc:
            if type(exc).__name__ == "InvalidHandle" or "Destroyable" in str(exc):
                return None
            raise
        if not ready:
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

        try:
            fut = client.call_async(req)
        except Exception as exc:
            if type(exc).__name__ == "InvalidHandle" or "Destroyable" in str(exc):
                return None
            raise
        fut.add_done_callback(_done)
        if not ev.wait(timeout=timeout_s):
            try:
                client.remove_pending_request(fut)
            except Exception:
                pass
            return None
        if "err" in holder:
            err = holder["err"]
            if type(err).__name__ == "InvalidHandle" or "Destroyable" in str(err):
                return None
            raise err
        return holder.get("resp")

    def _refresh_tool_bypass_async(self) -> None:
        """Non-blocking refresh of /tool_manager_node bench bypass flags (2s TTL)."""
        now_mono = time.monotonic()
        with self._lock:
            if self._tool_bypass_polling or (now_mono - self._tool_bypass_ts) < 2.0:
                return
            self._tool_bypass_polling = True
        cli = self._param_clients["tool_manager"]["get"]
        if not cli.service_is_ready():
            with self._lock:
                self._tool_bypass_polling = False
                self._tool_bypass_ts = now_mono
            return

        def _poll() -> None:
            try:
                req = GetParameters.Request()
                req.names = ["bench_bypass_interlocks", "screwdriver_bench_mode"]
                resp = self._call_service_sync(cli, req, timeout_s=1.0)
                if resp is not None and len(resp.values) == 2:
                    vals = {
                        "bench_bypass_interlocks": bool(_from_param_value(resp.values[0])),
                        "screwdriver_bench_mode": bool(_from_param_value(resp.values[1])),
                    }
                    with self._lock:
                        self._tool_bypass_cache = vals
            except Exception:
                pass
            finally:
                with self._lock:
                    self._tool_bypass_ts = time.monotonic()
                    self._tool_bypass_polling = False

        threading.Thread(target=_poll, daemon=True).start()

    def get_active_tool_tcp_offset(self, tool_profile: Optional[str] = None) -> Tuple[str, Optional[List[float]]]:
        """Return (profile_name, [x,y,z]_m) from live active tool or YAML defaults."""
        prof = str(tool_profile or "").strip()
        if not prof:
            with self._lock:
                ts_valid = bool(self._tool_state.get("state_valid", False))
                aid = str(self._tool_state.get("active_tool_id") or "").strip()
            if ts_valid and aid and aid != "unknown":
                prof = aid
        if not prof:
            return "", None
        vec = None
        if hasattr(self.yaml_store, "get_tcp_offset_for_profile"):
            vec = self.yaml_store.get_tcp_offset_for_profile(prof)
        if vec is None and prof in DEFAULT_TCP_OFFSETS_M:
            vec = list(DEFAULT_TCP_OFFSETS_M[prof])
        return prof, vec

    def check_external_motion_publishers(self) -> int:
        """Count publishers on RM65 canfd command topics."""
        total = 0
        for topic in ("/rm_driver/movej_canfd_cmd", "/rm_driver/movep_canfd_cmd"):
            try:
                total += int(self.count_publishers(topic))
            except Exception:
                pass
        return total

    def check_motion_owner_conflict(self, desired_owner: str) -> Optional[str]:
        """Enforce global single motion owner across hand_drag, spacemouse, orchestrator/replay, and external."""
        with self._lock:
            drag_active = bool(self._teach.get("drag_active", False))
            task_state = str(getattr(self, "_task_runner", {}).get("state", "IDLE"))
        try:
            pm_status = self.process_manager.statuses()
        except Exception:
            pm_status = {}
        sm_running = bool(pm_status.get("spacemouse", {}).get("running", False))
        orch_running = bool(pm_status.get("orchestrator", {}).get("running", False))
        orch_ready = False
        try:
            orch_ready = bool(self._cli_traj_rep.service_is_ready())
        except Exception:
            orch_ready = False

        if desired_owner == "hand_drag":
            if sm_running:
                return "SpaceMouse 遥操作正在运行，拒绝进入拖动示教"
            if orch_running or orch_ready:
                return "orchestrator 轨迹节点正在运行，请先停止再切换人手拖动"
            if self._is_motion_cmd_online(0.5):
                return "检测到运动指令话题仍活跃，禁止进入人手拖动示教"
            ext_pubs = self.check_external_motion_publishers()
            if ext_pubs > 0:
                return f"检测到 {ext_pubs} 个外部运动透传发布者，禁止进入人手拖动示教"
            return None

        if desired_owner == "spacemouse":
            if drag_active:
                return "当前处于人手拖动示教状态，请先退出拖动再启动 SpaceMouse"
            if orch_running or orch_ready or task_state in ("RUNNING", "PAUSED", "WAITING_TOOL", "DWELLING"):
                return "orchestrator 轨迹节点正在运行，请先停止再切换 SpaceMouse"
            return None

        if desired_owner in ("orchestrator", "replay"):
            if drag_active:
                return "当前处于人手拖动示教状态，请先退出拖动再启动轨迹回放/orchestrator"
            if sm_running:
                return "SpaceMouse 遥操作正在运行，请先停止再启动轨迹回放/orchestrator"
            if not orch_running and not orch_ready and self.check_external_motion_publishers() > 0:
                return "检测到外部运动透传发布者正在占用控制权，拒绝启动轨迹回放"
            return None

        return None

    def ensure_system_ready(self, options: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
        """One-click helper: start rm_driver, tool_manager, data_recorder if not online.

        Respects mutual exclusion: NEVER starts spacemouse or orchestrator!
        """
        opts = options or {}
        mode_lock = getattr(self, "_mode_lock", None)
        if mode_lock is None:
            return self._ensure_system_ready_impl(opts)
        with mode_lock:
            return self._ensure_system_ready_impl(opts)

    def _ensure_system_ready_impl(self, opts: Dict[str, Any]) -> Dict[str, Any]:
        pm_st = self.process_manager.statuses()
        now_mono = time.monotonic()
        with self._lock:
            drv_online = (self._last_rx.get("robot") is not None) and ((now_mono - self._last_rx["robot"]) <= 1.5)
            tm_online = (self._last_rx.get("tool_manager") is not None) and ((now_mono - self._last_rx["tool_manager"]) <= 1.5)
            dr_online = (self._last_rx.get("data_recorder") is not None) and ((now_mono - self._last_rx["data_recorder"]) <= 2.5)

        results: Dict[str, Any] = {}
        started: List[str] = []
        skipped: List[str] = []

        # 1. rm_driver
        if drv_online or pm_st.get("rm_driver", {}).get("running", False):
            skipped.append("rm_driver")
            results["rm_driver"] = {"ok": True, "skipped": True, "message": "rm_driver 已在线或运行中"}
        else:
            r = self.process_manager.start("rm_driver", {"udp_cycle_ms": int(opts.get("udp_cycle_ms", 5))})
            results["rm_driver"] = r
            if r.get("ok"):
                started.append("rm_driver")

        # 2. tool_manager (rm_driver transport, controller_type=3)
        if tm_online or pm_st.get("tool_manager", {}).get("running", False):
            skipped.append("tool_manager")
            results["tool_manager"] = {"ok": True, "skipped": True, "message": "tool_manager 已在线或运行中"}
        else:
            tm_opts: Dict[str, Any] = {
                "transport_mode": str(opts.get("transport_mode") or "rm_driver"),
                "controller_type": int(opts.get("controller_type", 3)),
            }
            r = self.process_manager.start("tool_manager", tm_opts)
            results["tool_manager"] = r
            if r.get("ok"):
                started.append("tool_manager")

        # 3. data_recorder (folder mode with aggregator enabled)
        dr_svc_ready = False
        try:
            dr_svc_ready = bool(self._cli_rec.service_is_ready())
        except Exception:
            pass
        if dr_online or dr_svc_ready or pm_st.get("data_recorder", {}).get("running", False):
            skipped.append("data_recorder")
            results["data_recorder"] = {"ok": True, "skipped": True, "message": "data_recorder 已在线或运行中"}
        else:
            r = self.process_manager.start(
                "data_recorder",
                {"enable_aggregator": True, "recorder_mode": "folder", "enable_depth": False},
            )
            results["data_recorder"] = r
            if r.get("ok"):
                started.append("data_recorder")

        all_ok = all(v.get("ok", False) for v in results.values())
        msg = (
            f"系统就绪完成 | 新启动: {', '.join(started) or '无'} | 已就绪: {', '.join(skipped) or '无'}"
        )
        self.log_event("info" if all_ok else "warn", f"[一键就绪] {msg}")
        return {"ok": all_ok, "started": started, "skipped": skipped, "results": results, "message": msg}

    def call_tool_control(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        req = ToolControl.Request()
        req.target = str(payload.get("target", ""))
        req.action = str(payload.get("action", ""))
        req.tool_profile = str(payload.get("tool_profile", ""))
        req.value = _safe_float(payload.get("value"), 0.0)
        req.aux_value = _safe_float(payload.get("aux_value"), 0.0)
        req.limit_value = _safe_float(payload.get("limit_value"), 0.0)
        req.wait_done = bool(payload.get("wait_done", True))
        svc_timeout = 10.0
        if req.target == "suction" and req.action == "suck" and req.wait_done:
            to_100ms = req.limit_value if req.limit_value > 0 else 30.0
            svc_timeout = min(35.0, max(10.0, to_100ms * 0.1 + 4.0))
        elif req.target == "screwdriver" and req.action == "next":
            svc_timeout = 15.0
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
        if group == "tool_manager":
            with self._lock:
                if "bench_bypass_interlocks" in out:
                    self._tool_bypass_cache["bench_bypass_interlocks"] = bool(out["bench_bypass_interlocks"])
                if "screwdriver_bench_mode" in out:
                    self._tool_bypass_cache["screwdriver_bench_mode"] = bool(out["screwdriver_bench_mode"])
                self._tool_bypass_ts = time.monotonic()
        return {"ok": True, "live": True, "params": sanitize_json(out), "message": f"已读取 {spec['node']} 实时参数"}

    def set_params(self, group: str, updates: Dict[str, Any]) -> Dict[str, Any]:
        spec = PARAM_GROUP_SPECS.get(group)
        if spec is None:
            return {"ok": False, "message": f"未知参数分组: {group}"}
        cli = self._param_clients[group]["set"]
        req = SetParameters.Request()
        accepted_keys = []
        accepted_vals = {}
        for k, raw_val in updates.items():
            if k not in spec["keys"]:
                continue
            try:
                coerced = _coerce_param_for_key(k, raw_val)
                pv = _to_param_value(coerced)
            except Exception as exc:
                return {"ok": False, "message": f"参数 {k} 类型错误: {exc}"}
            p = Parameter()
            p.name = k
            p.value = pv
            req.parameters.append(p)
            accepted_keys.append(k)
            accepted_vals[k] = coerced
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

        if group == "tool_manager":
            with self._lock:
                for bk in ("bench_bypass_interlocks", "screwdriver_bench_mode"):
                    if bk in accepted_vals:
                        self._tool_bypass_cache[bk] = bool(accepted_vals[bk])
                self._tool_bypass_ts = time.monotonic()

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
        action = str(payload.get("action", "")).strip()
        traj_dir = str(payload.get("trajectory_dir", "")).strip()
        speed_scale = _safe_float(payload.get("speed_scale"), 0.2)
        speed_scale = max(0.05, min(1.0, speed_scale))

        if action == "play":
            mode_lock = getattr(self, "_mode_lock", None)
            if mode_lock is not None:
                with mode_lock:
                    return self._call_trajectory_replay_play(traj_dir, speed_scale)
            return self._call_trajectory_replay_play(traj_dir, speed_scale)

        req = TrajectoryReplayControl.Request()
        req.action = action
        req.trajectory_dir = traj_dir
        req.speed_scale = speed_scale
        try:
            resp = self._call_service_sync(self._cli_traj_rep, req, timeout_s=4.0)
        except Exception as exc:
            return {"ok": False, "message": str(exc)}
        if resp is None:
            msg = "轨迹回放服务 /trajectory_replayer/replay_control 未在线"
            self.log_event("warn", msg)
            return {"ok": False, "message": msg}
        self.log_event("info" if resp.success else "warn", f"[轨迹回放/{action}] {resp.message}")
        return {"ok": bool(resp.success), "message": resp.message}

    def _call_trajectory_replay_play(self, traj_dir: str, speed_scale: float) -> Dict[str, Any]:
        conflict = self.check_motion_owner_conflict("replay")
        if conflict:
            self.log_event("warn", f"[轨迹回放/play] {conflict}")
            return {"ok": False, "message": conflict}

        pm_st = self.process_manager.statuses()
        orch_running = bool(pm_st.get("orchestrator", {}).get("running", False))
        orch_ready = False
        try:
            orch_ready = bool(self._cli_traj_rep.service_is_ready())
        except Exception:
            orch_ready = False

        if not orch_running and not orch_ready:
            sr = self.process_manager.start("orchestrator", {})
            if not sr.get("ok"):
                msg = f"自动启动 orchestrator 失败: {sr.get('message', '')}"
                self.log_event("warn", f"[轨迹回放/play] {msg}")
                return {"ok": False, "message": msg}
            self.log_event("info", "[轨迹回放/play] 已自动启动 orchestrator，等待服务就绪...")
            deadline = time.monotonic() + 4.0
            while time.monotonic() < deadline:
                if self._cli_traj_rep.service_is_ready():
                    orch_ready = True
                    break
                time.sleep(0.15)
            if not orch_ready:
                msg = "已自动启动 orchestrator，但 /trajectory_replayer/replay_control 在 4.0s 内未就绪"
                self.log_event("warn", f"[轨迹回放/play] {msg}")
                return {"ok": False, "message": msg}

        req = TrajectoryReplayControl.Request()
        req.action = "play"
        req.trajectory_dir = traj_dir
        req.speed_scale = speed_scale
        try:
            resp = self._call_service_sync(self._cli_traj_rep, req, timeout_s=5.0)
        except Exception as exc:
            return {"ok": False, "message": str(exc)}
        if resp is None:
            msg = "轨迹回放服务 /trajectory_replayer/replay_control 未在线或超时"
            self.log_event("warn", msg)
            return {"ok": False, "message": msg}
        self.log_event("info" if resp.success else "warn", f"[轨迹回放/play] {resp.message}")
        return {"ok": bool(resp.success), "message": resp.message}

    def call_recorder_control(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        req = RecordControl.Request()
        req.start = bool(payload.get("start", False))
        req.session_name = str(payload.get("session_name", ""))
        req.include_depth = bool(payload.get("include_depth", False))
        timeout_s = 6.0 if req.start else 20.0
        try:
            resp = self._call_service_sync(self._cli_rec, req, timeout_s=timeout_s)
        except Exception as exc:
            return {"ok": False, "message": str(exc)}
        if resp is None:
            msg = "数据录制服务 /data_recorder/control 未在线或超时"
            self.log_event("warn", msg)
            return {"ok": False, "message": msg}
        self.invalidate_fs_cache()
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

    def _sync_teach_derived_unlocked(self) -> None:
        t = self._teach
        steps = t.get("steps")
        if not isinstance(steps, list):
            steps = []
            t["steps"] = steps
        cps, ep = derive_checkpoints_and_endpoint(steps)
        t["checkpoints"] = cps
        t["endpoint"] = ep
        t["endpoint_locked"] = ep is not None

    def _teach_snapshot_unlocked(self) -> Dict[str, Any]:
        t = self._teach
        steps = t.get("steps")
        if isinstance(steps, list):
            cps, ep = derive_checkpoints_and_endpoint(steps)
            steps_out = [dict(s) for s in steps]
        else:
            cps = [dict(cp) for cp in (t.get("checkpoints") or [])]
            ep = dict(t["endpoint"]) if isinstance(t.get("endpoint"), dict) else None
            steps_out = [dict(cp) for cp in cps] + ([dict(ep)] if ep is not None else [])
        return {
            "active": bool(t["active"]),
            "session_name": str(t["session_name"]),
            "control_mode": str(t["control_mode"]),
            "drag_active": bool(t["drag_active"]),
            "drag_mode": str(t["drag_mode"]),
            "singular_wall": bool(t["singular_wall"]),
            "steps": steps_out,
            "checkpoints": [dict(cp) for cp in cps],
            "endpoint": dict(ep) if isinstance(ep, dict) else None,
            "endpoint_locked": bool(ep is not None),
            "blockly_state": t.get("blockly_state") if isinstance(t.get("blockly_state"), dict) else None,
            "last_saved_dir": str(t["last_saved_dir"]),
            "spacemouse_started_by_teach": bool(t["spacemouse_started_by_teach"]),
        }

    def _infer_tool_fields_from_live_unlocked(self, explicit_open: bool = False) -> Dict[str, Any]:
        ts = getattr(self, "_tool_state", None) or {}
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
            "on_fail": "pause",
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
            elif explicit_open or (getattr(self, "_prev_gripper_grasped", False) and grp_f is not None and grp_f <= 3.0):
                # Only auto-tag release/open when explicitly requested or on a grasped->open transition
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

    def _capture_live_pose_unlocked(self, max_age_s: float = 2.0) -> Optional[Dict[str, Any]]:
        if hasattr(self, "_last_rx") and "robot" in self._last_rx:
            if not self._is_robot_fresh_unlocked(max_age_s):
                return None
        j_rad = list(self._joints_rad)
        if len(j_rad) != 6 or any(v is None or not math.isfinite(float(v)) for v in j_rad):
            return None
        j_rad_f = [float(v) for v in j_rad]
        j_deg_f = [math.degrees(v) for v in j_rad_f]
        tp = self._tcp_pose
        pose_keys = ("x", "y", "z", "qx", "qy", "qz", "qw")
        if any(tp.get(k) is None or not math.isfinite(float(tp[k])) for k in pose_keys):
            return None
        return {
            "has_pose": True,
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
        }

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
        pose = self._capture_live_pose_unlocked()
        if pose is None:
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
            "recorded_at": time.strftime("%H:%M:%S"),
        }
        wp.update(pose)
        if capture_live_tool and hasattr(self, "_infer_tool_fields_from_live_unlocked"):
            wp.update(self._infer_tool_fields_from_live_unlocked())
        if isinstance(tool_overrides, dict):
            for ok_key in ("id", "skill", "task", "tool", "tool_action", "tool_params", "hold_monitor", "on_fail", "dwell_s", "approach_offset_mm"):
                if ok_key in tool_overrides and tool_overrides[ok_key] is not None:
                    wp[ok_key] = tool_overrides[ok_key]
            if "stop_at_point" in tool_overrides:
                wp["stop_at_point"] = bool(tool_overrides["stop_at_point"] or role == "end")
        return normalize_step_fields(wp)

    def _renumber_default_checkpoints_unlocked(self) -> None:
        cp_list = self._teach.get("steps") if isinstance(self._teach.get("steps"), list) else self._teach["checkpoints"]
        idx = 0
        for cp in cp_list:
            if cp.get("role") == "end":
                continue
            name = str(cp.get("name", ""))
            if name.startswith("CP") and name[2:].isdigit():
                cp["name"] = f"CP{idx + 1}"
            if cp.get("has_pose", True):
                idx += 1

    def _is_motion_cmd_online(self, max_age_s: float = 0.5) -> bool:
        now_mono = time.monotonic()
        with self._lock:
            ts = self._last_rx.get("motion_cmd")
        return ts is not None and (now_mono - ts) <= max_age_s

    def _wait_motion_cmd_quiet(self, timeout_s: float = 1.5, quiet_s: float = 0.5) -> bool:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if not self._is_motion_cmd_online(quiet_s):
                return True
            time.sleep(0.1)
        return not self._is_motion_cmd_online(quiet_s)

    def cleanup_module_cache(self, name: str) -> None:
        """Clear stale ROS telemetry, graph cache, and mode flags when a module stops."""
        key = str(name or "").strip()
        with self._lock:
            if key == "rm_driver":
                self._last_rx.pop("robot", None)
                self._last_rx.pop("motion_cmd", None)
                self._joints_deg = [None] * 6
                self._joints_rad = [None] * 6
                self._tcp_pose = {"x": None, "y": None, "z": None, "qx": None, "qy": None, "qz": None, "qw": None}
                self._force_raw = [None] * 6
                self._force_zero = [None] * 6
                if hasattr(self, "_force_window"):
                    self._force_window.clear()
                self._estimated_mass_kg = None
                self._arm_current_status = None
                self._arm_status_name = "UNKNOWN"
                self._joint_error_codes = [0] * 6
            elif key == "data_recorder":
                self._last_rx.pop("data_recorder", None)
                self._last_rx.pop("aggregator", None)
                self._recorder_status = _default_recorder_status()
                self._force_comp = [None] * 6
                self._gravity_comp_valid = False
                self._active_gravity_profile = ""
            elif key == "tool_manager":
                self._last_rx.pop("tool_manager", None)
                self._tool_state = _default_tool_state()
                self._prev_gripper_grasped = False
                if hasattr(self, "_tool_bypass_cache"):
                    self._tool_bypass_cache = {
                        "bench_bypass_interlocks": False,
                        "screwdriver_bench_mode": False,
                    }
                    self._tool_bypass_ts = 0.0
            elif key == "spacenav":
                self._last_rx.pop("spacemouse", None)
                if hasattr(self, "_spacemouse_twist"):
                    self._spacemouse_twist = [0.0] * 6
                if hasattr(self, "_spacemouse_buttons"):
                    self._spacemouse_buttons = []
            elif key == "spacemouse":
                self._last_rx.pop("motion_cmd", None)
                if self._teach.get("control_mode") == "spacemouse":
                    self._teach["control_mode"] = "idle"
                    self._teach["spacemouse_started_by_teach"] = False
            elif key == "orchestrator":
                self._last_rx.pop("motion_cmd", None)
                self._last_rx.pop("task_runner", None)
                self._task_runner = _default_task_runner()
                if hasattr(self, "_target_joints_rad"):
                    self._target_joints_rad = [None] * 6
                if hasattr(self, "_target_joints_deg"):
                    self._target_joints_deg = [None] * 6
                if hasattr(self, "_target_pose"):
                    self._target_pose = {"x": None, "y": None, "z": None, "qx": None, "qy": None, "qz": None, "qw": None}

        if key == "spacemouse":
            sn_running = False
            try:
                sn_running = bool(
                    self.process_manager.statuses().get("spacenav", {}).get("running", False)
                )
            except Exception:
                sn_running = False
            if not sn_running:
                with self._lock:
                    self._last_rx.pop("spacemouse", None)
                    if hasattr(self, "_spacemouse_twist"):
                        self._spacemouse_twist = [0.0] * 6
                    if hasattr(self, "_spacemouse_buttons"):
                        self._spacemouse_buttons = []

        g_lock = getattr(self, "_graph_lock", None)
        if g_lock is not None:
            with g_lock:
                self._graph_cache = None
                self._graph_last_ts = 0.0
        else:
            self._graph_cache = None
            self._graph_last_ts = 0.0

    def _publish_stop_once(self) -> None:
        try:
            self._pub_stop.publish(Empty())
        except Exception:
            pass

    def teach_set_mode(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        mode_lock = getattr(self, "_mode_lock", None)
        if mode_lock is None:
            return self._teach_set_mode_impl(payload)
        with mode_lock:
            return self._teach_set_mode_impl(payload)

    def _teach_set_mode_impl(self, payload: Dict[str, Any]) -> Dict[str, Any]:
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
            robot_fresh = self._is_robot_fresh_unlocked(2.0) if "robot" in self._last_rx else True
            snap_fail = self._teach_snapshot_unlocked()

        if mode != "idle" and not active:
            return {"ok": False, "teach": snap_fail, "message": "请先开启『人手标定模式』再切换操控方式"}

        pm_status = self.process_manager.statuses()
        sm_running = bool(pm_status.get("spacemouse", {}).get("running", False))
        orch_running = bool(pm_status.get("orchestrator", {}).get("running", False))

        if mode == "idle":
            msgs = []
            stop_ok = True
            drag_still_active = drag_active
            if drag_active or force:
                dr = self._drag.stop_drag()
                if dr.get("ok"):
                    drag_still_active = False
                    msgs.append("已退出拖动示教")
                else:
                    stop_ok = False
                    msgs.append(dr.get("message", "退出拖动示教未确认"))
                    if drag_active:
                        self.log_event("warn", f"[人手标定] {msgs[-1]}")
            if sm_running:
                sr = self.process_manager.stop("spacemouse")
                if sr.get("ok"):
                    self._wait_motion_cmd_quiet(1.5, 0.5)
                    self.cleanup_module_cache("spacemouse")
                else:
                    stop_ok = False
                msgs.append(sr.get("message", "已停止 spacemouse"))
            else:
                self.cleanup_module_cache("spacemouse")
            # Do NOT call _publish_stop_once() on normal idle exit to avoid latching RM_STOP_E=9!
            with self._lock:
                self._teach["drag_active"] = drag_still_active
                self._teach["control_mode"] = "hand_drag" if drag_still_active else "idle"
                if not sm_running:
                    self._teach["spacemouse_started_by_teach"] = False
                snap = self._teach_snapshot_unlocked()
            msg = ("已锁定机械臂" if not drag_still_active else "未能确认退出拖动示教（仍保持 drag_active）") + (
                " | " + " · ".join(msgs) if msgs else ""
            )
            self.log_event("info" if stop_ok else "warn", f"[人手标定] {msg}")
            return {"ok": stop_ok, "teach": snap, "message": msg}

        robot_ready = robot_fresh and len(j_rad) == 6 and all(v is not None and math.isfinite(float(v)) for v in j_rad)
        if not robot_ready:
            return {"ok": False, "teach": snap_fail, "message": "机械臂关节数据未在线或已过期，禁止切换操控模式"}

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
                if not sr.get("ok"):
                    return {
                        "ok": False,
                        "teach": snap_fail,
                        "message": f"无法停止 SpaceMouse，拒绝进入拖动示教: {sr.get('message', '')}",
                    }
                quiet = self._wait_motion_cmd_quiet(1.5, 0.5)
                self.cleanup_module_cache("spacemouse")
                st_after = self.process_manager.statuses()
                if st_after.get("spacemouse", {}).get("running", False):
                    return {"ok": False, "teach": snap_fail, "message": "SpaceMouse 尚未完全退出，拒绝进入拖动示教"}
                if not quiet:
                    return {"ok": False, "teach": snap_fail, "message": "运动指令话题未完全静默，拒绝进入拖动示教"}

            if self._is_motion_cmd_online(0.5):
                return {
                    "ok": False,
                    "teach": snap_fail,
                    "message": "检测到运动指令话题仍活跃，禁止进入人手拖动示教",
                }

            drag_mode = str(payload.get("drag_mode") or cur_drag_mode).strip()
            if drag_mode not in DRAG_MODES:
                return {"ok": False, "teach": snap_fail, "message": f"未知拖动模式: {drag_mode}"}
            singular_wall = bool(payload.get("singular_wall", cur_singular_wall))

            # If already in drag mode, stop current drag before switching sub-mode
            if drag_active:
                stop_prev = self._drag.stop_drag()
                if not stop_prev.get("ok"):
                    with self._lock:
                        self._teach["drag_active"] = True
                        self._teach["control_mode"] = "hand_drag"
                        snap = self._teach_snapshot_unlocked()
                    msg = f"切换拖动子模式前退出当前拖动失败: {stop_prev.get('message', '')}"
                    self.log_event("warn", f"[人手标定] {msg}")
                    return {"ok": False, "teach": snap, "message": msg}
                with self._lock:
                    self._teach["drag_active"] = False
                time.sleep(0.15)

            # Do NOT call _publish_stop_once() before start_drag to avoid latching RM_STOP_E=9!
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
                msg = f"退出拖动示教失败，出于安全拒绝启动 SpaceMouse: {stop_dr.get('message', '')}"
                self.log_event("error", f"[人手标定] {msg}")
                with self._lock:
                    self._teach["drag_active"] = True
                    self._teach["control_mode"] = "hand_drag"
                    snap = self._teach_snapshot_unlocked()
                return {"ok": False, "teach": snap, "message": msg}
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

    def _find_step_index_unlocked(self, step_id: str) -> int:
        steps = self._teach.get("steps")
        if not isinstance(steps, list):
            return -1
        for i, st in enumerate(steps):
            if str(st.get("id") or "") == step_id:
                return i
        return -1

    def teach_control(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        action = str(payload.get("action", "")).strip()

        if action == "start_session":
            mode_lock = getattr(self, "_mode_lock", None)
            if mode_lock is not None:
                with mode_lock:
                    return self._teach_start_session_impl(payload)
            return self._teach_start_session_impl(payload)

        if action == "stop_session":
            mode_lock = getattr(self, "_mode_lock", None)
            if mode_lock is not None:
                with mode_lock:
                    return self._teach_stop_session_impl()
            return self._teach_stop_session_impl()

        if action == "add_step":
            with self._lock:
                if not isinstance(self._teach.get("steps"), list):
                    self._teach["steps"] = []
                snap_cur = self._teach_snapshot_unlocked()
                if not self._teach["active"]:
                    return {"ok": False, "teach": snap_cur, "message": "请先开启『人手标定模式』"}
                capture_pose = bool(payload.get("capture_pose", payload.get("has_pose", True)))
                role = "end" if str(payload.get("role") or "checkpoint").strip() == "end" else "checkpoint"
                if role == "end" and self._teach.get("endpoint") is not None:
                    return {"ok": False, "teach": snap_cur, "message": "终点已存在且已锁定，请先删除终点再重新添加"}
                raw_step: Dict[str, Any] = {
                    k: payload[k]
                    for k in (
                        "id", "name", "skill", "role", "motion_type", "stop_at_point",
                        "task", "tool", "tool_action", "tool_params",
                        "hold_monitor", "on_fail", "dwell_s", "approach_offset_mm",
                    )
                    if k in payload and payload[k] is not None
                }
                raw_step["role"] = role
                if not raw_step.get("name"):
                    if role == "end":
                        raw_step["name"] = "终点"
                    elif capture_pose:
                        posed_cnt = sum(1 for s in self._teach["steps"] if s.get("has_pose") and s.get("role") != "end")
                        raw_step["name"] = f"CP{posed_cnt + 1}"
                    else:
                        raw_step["name"] = f"Step{len(self._teach['steps']) + 1}"
                if capture_pose:
                    pose = self._capture_live_pose_unlocked()
                    if pose is None:
                        return {"ok": False, "teach": snap_cur, "message": "当前关节或末端位姿无效/过期，无法标定步骤"}
                    raw_step.update(pose)
                    raw_step["has_pose"] = True
                    if bool(payload.get("capture_live_tool", False)) and hasattr(self, "_infer_tool_fields_from_live_unlocked"):
                        inferred = self._infer_tool_fields_from_live_unlocked()
                        for ik, iv in inferred.items():
                            raw_step.setdefault(ik, iv)
                else:
                    raw_step["has_pose"] = False
                norm_step = normalize_step_fields(raw_step, len(self._teach["steps"]))
                insert_idx = payload.get("insert_index")
                if insert_idx is not None:
                    try:
                        pos = max(0, min(len(self._teach["steps"]), int(insert_idx)))
                        self._teach["steps"].insert(pos, norm_step)
                    except (TypeError, ValueError):
                        self._teach["steps"].append(norm_step)
                else:
                    self._teach["steps"].append(norm_step)
                self._sync_teach_derived_unlocked()
                snap = self._teach_snapshot_unlocked()
            msg = f"已添加步骤 {norm_step['name']} ({norm_step['skill']})"
            self.log_event("info", f"[人手标定] {msg}")
            return sanitize_json({"ok": True, "step": norm_step, "waypoint": norm_step, "teach": snap, "message": msg})

        if action == "add_checkpoint":
            with self._lock:
                if not isinstance(self._teach.get("steps"), list):
                    self._teach["steps"] = []
                snap_cur = self._teach_snapshot_unlocked()
                if not self._teach["active"]:
                    return {"ok": False, "teach": snap_cur, "message": "请先开启『人手标定模式』"}
                if self._teach.get("endpoint") is not None:
                    return {
                        "ok": False,
                        "teach": snap_cur,
                        "message": "已标定终点，禁止继续标点！请先删除终点后再添加检查点",
                    }
                custom_name = str(payload.get("name") or "").strip()
                cp_cnt = sum(1 for s in self._teach["steps"] if s.get("has_pose") and s.get("role") != "end")
                name = custom_name or f"CP{cp_cnt + 1}"
                overrides = {
                    k: payload[k]
                    for k in ("id", "skill", "task", "tool", "tool_action", "tool_params", "hold_monitor", "on_fail", "dwell_s", "approach_offset_mm", "stop_at_point")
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
                self._teach["steps"].append(wp)
                self._sync_teach_derived_unlocked()
                snap = self._teach_snapshot_unlocked()
            msg = f"已标定检查点 {wp['name']} (XYZ={wp['tcp_mm']} mm)"
            self.log_event("info", f"[人手标定] {msg}")
            return sanitize_json({"ok": True, "step": wp, "waypoint": wp, "teach": snap, "message": msg})

        if action == "set_endpoint":
            with self._lock:
                if not isinstance(self._teach.get("steps"), list):
                    self._teach["steps"] = []
                snap_cur = self._teach_snapshot_unlocked()
                if not self._teach["active"]:
                    return {"ok": False, "teach": snap_cur, "message": "请先开启『人手标定模式』"}
                if self._teach.get("endpoint") is not None:
                    return {
                        "ok": False,
                        "teach": snap_cur,
                        "message": "终点已标定且已锁定，请先删除当前终点再重新标定",
                    }
                custom_name = str(payload.get("name") or "").strip()
                overrides = {
                    k: payload[k]
                    for k in ("id", "skill", "task", "tool", "tool_action", "tool_params", "hold_monitor", "on_fail", "dwell_s", "approach_offset_mm", "stop_at_point")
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
                self._teach["steps"].append(ep)
                self._sync_teach_derived_unlocked()
                snap = self._teach_snapshot_unlocked()
            msg = f"已标定终点并锁定 (XYZ={ep['tcp_mm']} mm)；如需修改请先点击「删除终点」"
            self.log_event("info", f"[人手标定] {msg}")
            return sanitize_json({"ok": True, "step": ep, "waypoint": ep, "teach": snap, "message": msg})

        if action == "delete_endpoint":
            with self._lock:
                if isinstance(self._teach.get("steps"), list):
                    self._teach["steps"] = [s for s in self._teach["steps"] if s.get("role") != "end"]
                    self._sync_teach_derived_unlocked()
                else:
                    self._teach["endpoint"] = None
                    self._teach["endpoint_locked"] = False
                snap = self._teach_snapshot_unlocked()
            msg = "已删除终点，已解锁继续标定检查点/终点"
            self.log_event("info", f"[人手标定] {msg}")
            return {"ok": True, "teach": snap, "message": msg}

        if action == "delete_step":
            step_id = str(payload.get("step_id") or "").strip()
            with self._lock:
                if not isinstance(self._teach.get("steps"), list):
                    self._teach["steps"] = []
                pos = self._find_step_index_unlocked(step_id)
                if pos < 0:
                    return {"ok": False, "teach": self._teach_snapshot_unlocked(), "message": f"未找到步骤: {step_id}"}
                removed = self._teach["steps"].pop(pos)
                self._renumber_default_checkpoints_unlocked()
                self._sync_teach_derived_unlocked()
                snap = self._teach_snapshot_unlocked()
            msg = f"已删除步骤 {removed.get('name', step_id)}"
            self.log_event("info", f"[人手标定] {msg}")
            return {"ok": True, "teach": snap, "message": msg}

        if action == "delete_checkpoint":
            idx = _safe_int(payload.get("index"), -1)
            with self._lock:
                if not isinstance(self._teach.get("steps"), list):
                    self._teach["steps"] = []
                cp_positions = [i for i, s in enumerate(self._teach["steps"]) if s.get("has_pose") and s.get("role") != "end"]
                if idx < 0 or idx >= len(cp_positions):
                    return {"ok": False, "teach": self._teach_snapshot_unlocked(), "message": f"检查点索引越界: {idx}"}
                removed = self._teach["steps"].pop(cp_positions[idx])
                self._renumber_default_checkpoints_unlocked()
                self._sync_teach_derived_unlocked()
                snap = self._teach_snapshot_unlocked()
            msg = f"已删除检查点 {removed.get('name', idx + 1)}"
            self.log_event("info", f"[人手标定] {msg}")
            return {"ok": True, "teach": snap, "message": msg}

        if action == "move_step":
            step_id = str(payload.get("step_id") or "").strip()
            direction = str(payload.get("direction") or "").strip().lower()
            if direction not in ("up", "down"):
                return {"ok": False, "message": "direction 必须是 up 或 down"}
            with self._lock:
                if not isinstance(self._teach.get("steps"), list):
                    self._teach["steps"] = []
                pos = self._find_step_index_unlocked(step_id)
                if pos < 0:
                    return {"ok": False, "teach": self._teach_snapshot_unlocked(), "message": f"未找到步骤: {step_id}"}
                new_pos = pos - 1 if direction == "up" else pos + 1
                if 0 <= new_pos < len(self._teach["steps"]):
                    steps = self._teach["steps"]
                    steps[pos], steps[new_pos] = steps[new_pos], steps[pos]
                    self._sync_teach_derived_unlocked()
                snap = self._teach_snapshot_unlocked()
            return {"ok": True, "teach": snap, "message": f"已移动步骤 ({direction})"}

        if action == "reteach_pose":
            step_id = str(payload.get("step_id") or "").strip()
            with self._lock:
                if not isinstance(self._teach.get("steps"), list):
                    self._teach["steps"] = []
                snap_cur = self._teach_snapshot_unlocked()
                pos = self._find_step_index_unlocked(step_id)
                if pos < 0:
                    return {"ok": False, "teach": snap_cur, "message": f"未找到步骤: {step_id}"}
                pose = self._capture_live_pose_unlocked()
                if pose is None:
                    return {"ok": False, "teach": snap_cur, "message": "当前关节或末端位姿无效/过期，无法重示教姿态"}
                cur = dict(self._teach["steps"][pos])
                # Update ONLY pose fields, preserving skill/tool/params!
                cur.update(pose)
                cur["recorded_at"] = time.strftime("%H:%M:%S")
                norm_st = normalize_step_fields(cur, pos)
                self._teach["steps"][pos] = norm_st
                self._sync_teach_derived_unlocked()
                snap = self._teach_snapshot_unlocked()
            msg = f"已重示教步骤 {norm_st['name']} 的实时姿态 (XYZ={norm_st.get('tcp_mm')} mm)"
            self.log_event("info", f"[人手标定] {msg}")
            return sanitize_json({"ok": True, "step": norm_st, "waypoint": norm_st, "teach": snap, "message": msg})

        if action == "replace_steps":
            raw_steps = payload.get("steps")
            if not isinstance(raw_steps, list):
                return {"ok": False, "message": "steps 必须是数组"}
            norm_steps = [normalize_step_fields(s, idx) for idx, s in enumerate(raw_steps) if isinstance(s, dict)]
            with self._lock:
                self._teach["steps"] = norm_steps
                if "blockly_state" in payload:
                    bs = payload.get("blockly_state")
                    self._teach["blockly_state"] = bs if isinstance(bs, dict) else None
                self._sync_teach_derived_unlocked()
                snap = self._teach_snapshot_unlocked()
            return sanitize_json({"ok": True, "step_count": len(norm_steps), "teach": snap, "message": f"已同步 {len(norm_steps)} 个步骤"})

        if action == "clear_all":
            with self._lock:
                self._teach["steps"] = []
                self._teach["checkpoints"] = []
                self._teach["endpoint"] = None
                self._teach["endpoint_locked"] = False
                self._teach["blockly_state"] = None
                snap = self._teach_snapshot_unlocked()
            msg = "已清空全部步骤/检查点与终点"
            self.log_event("info", f"[人手标定] {msg}")
            return {"ok": True, "teach": snap, "message": msg}

        if action == "sync_live_tool_state":
            with self._lock:
                inferred = self._infer_tool_fields_from_live_unlocked(
                    explicit_open=bool(payload.get("explicit_open", False))
                )
            return sanitize_json({
                "ok": True,
                "live_tool": inferred,
                "message": f"已捕获当前工具状态: {inferred.get('tool')} / {inferred.get('tool_action')}",
            })

        if action == "update_step":
            step_id = str(payload.get("step_id") or "").strip()
            sync_live = bool(payload.get("sync_from_live_tool", False))
            with self._lock:
                if not isinstance(self._teach.get("steps"), list):
                    self._teach["steps"] = []
                pos = self._find_step_index_unlocked(step_id)
                if pos < 0:
                    return {"ok": False, "teach": self._teach_snapshot_unlocked(), "message": f"未找到步骤: {step_id}"}
                cur = dict(self._teach["steps"][pos])
                if sync_live:
                    cur.update(self._infer_tool_fields_from_live_unlocked())
                for k in (
                    "name", "skill", "role", "motion_type", "stop_at_point",
                    "task", "tool", "tool_action", "tool_params",
                    "hold_monitor", "on_fail", "dwell_s", "approach_offset_mm",
                ):
                    if k in payload and payload[k] is not None:
                        cur[k] = payload[k]
                norm_st = normalize_step_fields(cur, pos)
                self._teach["steps"][pos] = norm_st
                self._sync_teach_derived_unlocked()
                snap = self._teach_snapshot_unlocked()
            msg = f"已更新步骤 {norm_st.get('name', step_id)}: {norm_st.get('skill')}"
            self.log_event("info", f"[人手标定] {msg}")
            return sanitize_json({"ok": True, "step": norm_st, "waypoint": norm_st, "teach": snap, "message": msg})

        if action == "update_checkpoint":
            kind = str(payload.get("kind") or "cp").strip()
            idx = _safe_int(payload.get("index"), -1)
            sync_live = bool(payload.get("sync_from_live_tool", False))
            with self._lock:
                if not isinstance(self._teach.get("steps"), list):
                    self._teach["steps"] = []
                if kind == "end":
                    end_positions = [i for i, s in enumerate(self._teach["steps"]) if s.get("has_pose") and s.get("role") == "end"]
                    if not end_positions:
                        return {"ok": False, "teach": self._teach_snapshot_unlocked(), "message": "当前无终点可更新"}
                    pos = end_positions[-1]
                else:
                    cp_positions = [i for i, s in enumerate(self._teach["steps"]) if s.get("has_pose") and s.get("role") != "end"]
                    if idx < 0 or idx >= len(cp_positions):
                        return {"ok": False, "teach": self._teach_snapshot_unlocked(), "message": f"检查点索引越界: {idx}"}
                    pos = cp_positions[idx]
                cur = dict(self._teach["steps"][pos])
                if sync_live:
                    cur.update(self._infer_tool_fields_from_live_unlocked())
                for k in ("name", "skill", "motion_type", "stop_at_point", "task", "tool", "tool_action", "tool_params", "hold_monitor", "on_fail", "dwell_s", "approach_offset_mm"):
                    if k in payload and payload[k] is not None:
                        cur[k] = payload[k]
                norm_wp = normalize_step_fields(cur, pos)
                self._teach["steps"][pos] = norm_wp
                self._sync_teach_derived_unlocked()
                snap = self._teach_snapshot_unlocked()
            msg = f"已更新 {norm_wp.get('name', '点位')} 状态: {norm_wp.get('tool')} / {norm_wp.get('tool_action')}"
            self.log_event("info", f"[人手标定] {msg}")
            return sanitize_json({"ok": True, "step": norm_wp, "waypoint": norm_wp, "teach": snap, "message": msg})

        if action == "save_waypoints":
            with self._lock:
                session_name = str(payload.get("session_name") or self._teach["session_name"]).strip()
                if isinstance(payload.get("steps"), list):
                    steps_to_save = [normalize_step_fields(s, i) for i, s in enumerate(payload["steps"]) if isinstance(s, dict)]
                    self._teach["steps"] = steps_to_save
                    self._sync_teach_derived_unlocked()
                else:
                    steps_to_save = [dict(s) for s in (self._teach.get("steps") or [])]
                if "blockly_state" in payload:
                    bs = payload.get("blockly_state")
                    blockly_state = bs if isinstance(bs, dict) else None
                    self._teach["blockly_state"] = blockly_state
                else:
                    blockly_state = self._teach.get("blockly_state")
                cps = [dict(cp) for cp in self._teach["checkpoints"]]
                ep = dict(self._teach["endpoint"]) if isinstance(self._teach["endpoint"], dict) else None

            prof, tcp_vec = self.get_active_tool_tcp_offset(payload.get("tool_profile"))
            if isinstance(payload.get("tcp_offset_xyz"), list) and len(payload["tcp_offset_xyz"]) == 3:
                tcp_vec = payload["tcp_offset_xyz"]

            res = self.yaml_store.save_taught_waypoints(
                session_name,
                cps,
                ep,
                steps=steps_to_save if steps_to_save else None,
                blockly_state=blockly_state,
                tool_profile=prof or None,
                tcp_offset_xyz=tcp_vec,
            )
            self.invalidate_fs_cache()
            with self._lock:
                if res.get("ok"):
                    self._teach["last_saved_dir"] = str(res.get("dir", ""))
                snap = self._teach_snapshot_unlocked()
            self.log_event("info" if res.get("ok") else "warn", f"[人手标定] {res.get('message', '')}")
            res["teach"] = snap
            return sanitize_json(res)

        return {"ok": False, "message": f"未知标定动作: {action}"}

    def _teach_start_session_impl(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        # If currently in drag or spacemouse, transition to idle first
        with self._lock:
            cur_mode = str(self._teach.get("control_mode", "idle"))
            drag_active = bool(self._teach.get("drag_active", False))
        pm_sm = False
        try:
            pm_sm = bool(self.process_manager.statuses().get("spacemouse", {}).get("running", False))
        except Exception:
            pm_sm = False
        if cur_mode != "idle" or drag_active or pm_sm:
            idle_res = self._teach_set_mode_impl({"mode": "idle", "force": drag_active})
            if not idle_res.get("ok"):
                return {
                    "ok": False,
                    "teach": idle_res.get("teach"),
                    "message": f"开启新会话前无法切回锁臂模式: {idle_res.get('message', '')}",
                }

        with self._lock:
            j_rad = list(self._joints_rad)
            robot_fresh = self._is_robot_fresh_unlocked(2.0) if "robot" in self._last_rx else True
            robot_ready = robot_fresh and len(j_rad) == 6 and all(v is not None and math.isfinite(float(v)) for v in j_rad)
            if not robot_ready:
                return {
                    "ok": False,
                    "teach": self._teach_snapshot_unlocked(),
                    "message": "机械臂数据未在线或已过期，无法开启人手标定模式",
                }
            session_name = str(payload.get("session_name") or "").strip() or time.strftime("teach_%Y%m%d_%H%M%S")
            self._teach["active"] = True
            self._teach["session_name"] = session_name
            self._teach["control_mode"] = "idle"
            self._teach["drag_active"] = False
            self._teach["steps"] = []
            self._teach["checkpoints"] = []
            self._teach["endpoint"] = None
            self._teach["endpoint_locked"] = False
            self._teach["blockly_state"] = None
            self._teach["spacemouse_started_by_teach"] = False
            snap = self._teach_snapshot_unlocked()
        msg = f"已开启人手标定模式: {session_name}（当前已锁臂，可切换拖动或 SpaceMouse）"
        self.log_event("info", f"[人手标定] {msg}")
        return {"ok": True, "teach": snap, "message": msg}

    def _teach_stop_session_impl(self) -> Dict[str, Any]:
        mode_res = self._teach_set_mode_impl({"mode": "idle", "force": True})
        self.cleanup_module_cache("spacemouse")
        with self._lock:
            drag_still_active = bool(self._teach.get("drag_active", False))
            self._teach["active"] = False
            self._teach["control_mode"] = "hand_drag" if drag_still_active else "idle"
            self._teach["spacemouse_started_by_teach"] = False
            if hasattr(self, "_preview_ghost"):
                self._preview_ghost = None
            snap = self._teach_snapshot_unlocked()
        msg = "已结束人手标定，已终止关联进程并清理缓存"
        if not mode_res.get("ok"):
            msg += f"（提示: {mode_res.get('message', '')}）"
        self.log_event("info" if mode_res.get("ok") else "warn", f"[人手标定] {msg}")
        return {"ok": bool(mode_res.get("ok", True)), "teach": snap, "message": msg}

    def safe_shutdown(self) -> None:
        shut = getattr(self, "_shutting_down", None)
        if shut is not None:
            shut.set()
        mode_lock = getattr(self, "_mode_lock", None)
        if mode_lock is not None:
            with mode_lock:
                self._safe_shutdown_impl()
        else:
            self._safe_shutdown_impl()

    def _safe_shutdown_impl(self) -> None:
        with self._lock:
            drag_active = bool(self._teach.get("drag_active", False))
        if drag_active:
            try:
                dr = self._drag.stop_drag()
                if dr.get("ok"):
                    with self._lock:
                        self._teach["drag_active"] = False
                        self._teach["control_mode"] = "idle"
            except Exception:
                pass

    def call_emergency_stop(self) -> Dict[str, Any]:
        # 1. Immediate burst publish to RM65 move_stop_cmd
        for _ in range(3):
            self._publish_stop_once()
        details = ["已发送 3 次 /rm_driver/move_stop_cmd"]
        detail_lock = threading.Lock()

        def _append(txt: str) -> None:
            with detail_lock:
                details.append(txt)

        with self._lock:
            ts = dict(getattr(self, "_tool_state", {}) or {})
            active_tool = str(ts.get("active_tool_id") or "")
            tool_state_valid = bool(ts.get("state_valid", False))
            scr_running = bool(ts.get("screwdriver_running", False))
            scr_torque = bool(ts.get("screwdriver_torque", False))

        # 2. Immediately stop spacemouse + orchestrator estop + tool_manager stop concurrently
        threads: List[threading.Thread] = []

        def _stop_spacemouse() -> None:
            try:
                if self.process_manager.statuses().get("spacemouse", {}).get("running", False):
                    sr = self.process_manager.stop("spacemouse")
                    if sr.get("ok"):
                        self.cleanup_module_cache("spacemouse")
                    _append(f"SpaceMouse: {'已停' if sr.get('ok') else sr.get('message', '失败')}")
            except Exception as exc:
                _append(f"SpaceMouse 停止异常: {exc}")

        def _stop_orchestrator() -> None:
            if not self._cli_traj_rep.service_is_ready():
                return
            r_req = TrajectoryReplayControl.Request()
            r_req.action = "estop"
            try:
                r = self._call_service_sync(self._cli_traj_rep, r_req, timeout_s=0.8)
                _append(f"回放急停: {'OK' if (r and r.success) else '未确认'}")
            except Exception as exc:
                _append(f"回放急停异常: {exc}")

        def _stop_tools() -> None:
            if not self._cli_tool.service_is_ready():
                return
            # Screwdriver (USB, independent of RS485): never pull GPIO27 LOW after torque reached!
            if scr_running and not scr_torque:
                t_req = ToolControl.Request()
                t_req.target = "screwdriver"
                t_req.action = "stop"
                try:
                    t_resp = self._call_service_sync(self._cli_tool, t_req, timeout_s=0.8)
                    if t_resp is not None and t_resp.success:
                        _append("screwdriver 已停")
                except Exception:
                    pass
            elif scr_running and scr_torque:
                _append("螺丝刀已达扭力(保持防误送钉)")

            # Suction (RS485, shares rm_driver sub_opt2 with move_stop_cmd): only when mounted & valid.
            if tool_state_valid and active_tool == "suction_evs01":
                time.sleep(0.05)
                t_req = ToolControl.Request()
                t_req.target = "suction"
                t_req.action = "stop"
                try:
                    t_resp = self._call_service_sync(self._cli_tool, t_req, timeout_s=0.8)
                    if t_resp is not None and t_resp.success:
                        _append("suction 已停")
                except Exception:
                    pass

        for fn in (_stop_spacemouse, _stop_orchestrator, _stop_tools):
            th = threading.Thread(target=fn, daemon=True)
            th.start()
            threads.append(th)

        for th in threads:
            th.join(timeout=2.5)

        # 3. Then exit drag-teach mode if active (preserve drag_active=True on failure!)
        with self._lock:
            drag_active = bool(self._teach.get("drag_active", False))
        if drag_active:
            drag_ok = False
            try:
                dr = self._drag.stop_drag()
                drag_ok = bool(dr.get("ok"))
                _append("拖动示教已退出" if drag_ok else f"退出拖动未确认: {dr.get('message', '')}")
            except Exception as exc:
                _append(f"退出拖动异常: {exc}")
            with self._lock:
                self._teach["drag_active"] = not drag_ok
                self._teach["control_mode"] = "hand_drag" if not drag_ok else "idle"

        msg = "急停已触发 | " + " · ".join(details)
        self.log_event("error", msg)
        return {"ok": True, "message": msg}

    def get_ros_graph(self, force: bool = False) -> Dict[str, Any]:
        now_mono = time.monotonic()
        with self._graph_lock:
            cached_ref = self._graph_cache
            cached_ts = self._graph_last_ts

        if not force and cached_ref is not None and (now_mono - cached_ts) < 1.0:
            cached = dict(cached_ref)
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
        with self._graph_lock:
            self._graph_cache = graph
            self._graph_last_ts = now_mono
        return sanitize_json(graph)

    def snapshot(self) -> Dict[str, Any]:
        now_mono = time.monotonic()
        ros_graph = self.get_ros_graph(force=False)
        # Keep service_is_ready() and process_manager.statuses() OUTSIDE self._lock!
        orch_ready = False
        rec_ready = False
        sm_node_ready = False
        try:
            orch_ready = bool(self._cli_traj_rep.service_is_ready())
        except Exception:
            pass
        try:
            rec_ready = bool(self._cli_rec.service_is_ready())
        except Exception:
            pass
        try:
            sm_node_ready = bool(self._param_clients["spacemouse"]["get"].service_is_ready())
        except Exception:
            pass
        processes = self.process_manager.statuses()

        with self._lock:
            def _online(key: str, max_age: float = 1.5) -> bool:
                ts = self._last_rx.get(key)
                return ts is not None and (now_mono - ts) <= max_age

            robot_on = _online("robot", 1.5)
            agg_on = _online("aggregator", 1.5)
            tool_on = _online("tool_manager", 1.5)
            rec_on = _online("data_recorder", 2.5) or rec_ready
            sm_on = _online("spacemouse", 1.5)
            motion_cmd_on = _online("motion_cmd", 1.5)

            online = {
                "robot": robot_on,
                "aggregator": agg_on,
                "tool_manager": tool_on,
                "orchestrator": orch_ready,
                "data_recorder": rec_on,
                "spacemouse": sm_on,
                "spacenav_node": any(n in ("/spacenav_node", "/spacenav") for n in ros_graph.get("nodes", [])),
                "spacenavd_active": bool(ros_graph.get("spacenavd_active", False)),
                "spacemouse_node": sm_node_ready,
                "motion_cmd_active": bool(ros_graph.get("motion_cmd_active", False)),
            }

            snap = {
                "ts": time.strftime("%H:%M:%S"),
                "online": online,
                "tool_state": dict(self._tool_state) if tool_on else _default_tool_state(),
                "tool_bypass": dict(self._tool_bypass_cache),
                "recorder_status": dict(self._recorder_status) if rec_on else _default_recorder_status(),
                "task_runner": dict(self._task_runner) if orch_ready else _default_task_runner(),
                "robot": {
                    "joints_deg": list(self._joints_deg) if robot_on else [None] * 6,
                    "joints_rad": list(self._joints_rad) if robot_on else [None] * 6,
                    "tcp_pose": dict(self._tcp_pose) if robot_on else {"x": None, "y": None, "z": None, "qx": None, "qy": None, "qz": None, "qw": None},
                    "force_raw": list(self._force_raw) if (robot_on or agg_on) else [None] * 6,
                    "force_comp": list(self._force_comp) if agg_on else [None] * 6,
                    "force_zero": list(self._force_zero) if (robot_on or agg_on) else [None] * 6,
                    "gravity_comp_valid": self._gravity_comp_valid if agg_on else False,
                    "active_gravity_profile": self._active_gravity_profile if agg_on else "",
                    "arm_current_status": self._arm_current_status if robot_on else None,
                    "arm_status_name": self._arm_status_name if robot_on else "OFFLINE",
                    "joint_error_codes": list(self._joint_error_codes) if (robot_on or agg_on) else [0] * 6,
                    "estimated_mass_kg": self._estimated_mass_kg if robot_on else None,
                },
                "spacemouse": {
                    "twist": list(self._spacemouse_twist) if sm_on else [0.0] * 6,
                    "buttons": list(self._spacemouse_buttons) if sm_on else [],
                },
                "ghost": {
                    "cmd_active": motion_cmd_on,
                    "cmd_joints_rad": list(self._target_joints_rad) if motion_cmd_on else [None] * 6,
                    "cmd_joints_deg": list(self._target_joints_deg) if motion_cmd_on else [None] * 6,
                    "cmd_pose": dict(self._target_pose) if motion_cmd_on else {"x": None, "y": None, "z": None, "qx": None, "qy": None, "qz": None, "qw": None},
                    "preview": dict(self._preview_ghost) if self._preview_ghost is not None else None,
                },
                "teach": self._teach_snapshot_unlocked(),
                "events": list(self._events),
            }

        if snap["online"]["tool_manager"]:
            self._refresh_tool_bypass_async()

        fs_data = self._get_fs_cached()
        snap["ros_graph"] = ros_graph
        snap["processes"] = processes
        snap["gravity_profiles"] = fs_data["gravity_profiles"]
        snap["trajectories"] = fs_data["trajectories"]
        snap["recordings"] = fs_data["recordings"]
        snap["disk_free_gib"] = fs_data["disk_free_gib"]
        return sanitize_json(snap)
