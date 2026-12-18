"""ROS 2 Humble bridge node for rm_debug_ui (zero-dependency, thread-safe)."""

from collections import deque
import math
import threading
import time
from typing import Any, Dict, List, Optional

from geometry_msgs.msg import Pose, Twist, Wrench
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from sensor_msgs.msg import JointState, Joy
from std_msgs.msg import Empty

from rm_screw_interfaces.msg import RecorderStatus, SyncedRobotState, ToolSystemState
from rm_screw_interfaces.srv import RecordControl, SetToolProfile, ToolControl
from rm_task_orchestrator.srv import TrajectoryRecordControl, TrajectoryReplayControl


def sanitize_json(obj: Any) -> Any:
    """Recursively replace NaN/Inf floats with None (strict zero-fake-data JSON)."""
    if isinstance(obj, float):
        return obj if math.isfinite(obj) else None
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
    bool_keys = {"enable_safety_height_guard", "enable_auto_arch_replan", "require_deadman"}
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


class DebugUiRosBridge(Node):
    """Bridges ROS 2 topics/services/parameters to the thread-safe Web server."""

    def __init__(self, process_manager: Any, yaml_store: Any):
        super().__init__("rm_debug_ui_node")
        self.process_manager = process_manager
        self.yaml_store = yaml_store
        self._cb_group = ReentrantCallbackGroup()
        self._lock = threading.Lock()
        self._events: deque = deque(maxlen=100)

        self._last_rx: Dict[str, float] = {}
        self._tool_state: Dict[str, Any] = {
            "active_tool_id": "unknown",
            "quicklink_locked": False,
            "quicklink_power_on": False,
            "suction_vacuum_kpa": None,
            "suction_attached": False,
            "gripper_position": None,
            "gripper_grasped": False,
            "screwdriver_running": False,
            "state_valid": False,
        }
        self._recorder_status: Dict[str, Any] = {
            "is_recording": False,
            "active_bag_path": "",
            "synced_frames_written": 0,
            "camera_msgs_written": 0,
            "dropped_or_partial_frames": 0,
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

        # Subscriptions
        self.create_subscription(ToolSystemState, "/tool_manager/state", self._on_tool_state, 10, callback_group=self._cb_group)
        self.create_subscription(RecorderStatus, "/data_recorder/status", self._on_recorder_status, 10, callback_group=self._cb_group)
        self.create_subscription(SyncedRobotState, "/synced_robot_state", self._on_synced_state, 10, callback_group=self._cb_group)
        self.create_subscription(JointState, "/joint_states", self._on_joint_states, 20, callback_group=self._cb_group)
        self.create_subscription(Pose, "/rm_driver/udp_arm_position", self._on_arm_pose, 20, callback_group=self._cb_group)
        self.create_subscription(Wrench, "/rm_driver/udp_six_force", self._on_six_force, 20, callback_group=self._cb_group)
        self.create_subscription(Wrench, "/rm_driver/udp_six_zero_force", self._on_six_zero_force, 20, callback_group=self._cb_group)
        self.create_subscription(Twist, "/spacenav/twist", self._on_spacenav_twist, 20, callback_group=self._cb_group)
        self.create_subscription(Joy, "/spacenav/joy", self._on_spacenav_joy, 20, callback_group=self._cb_group)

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
                "state_valid": bool(msg.state_valid),
            }

    def _on_recorder_status(self, msg: RecorderStatus) -> None:
        with self._lock:
            self._mark("data_recorder")
            self._recorder_status = {
                "is_recording": bool(msg.is_recording),
                "active_bag_path": msg.active_bag_path,
                "synced_frames_written": int(msg.synced_frames_written),
                "camera_msgs_written": int(msg.camera_msgs_written),
                "dropped_or_partial_frames": int(msg.dropped_or_partial_frames),
                "status_text": msg.status_text,
            }

    def _on_synced_state(self, msg: SyncedRobotState) -> None:
        with self._lock:
            self._mark("aggregator")
            self._gravity_comp_valid = bool(msg.gravity_comp_valid)
            self._active_gravity_profile = msg.active_tool_profile
            if hasattr(msg, "six_force_gravity_comp"):
                fc = msg.six_force_gravity_comp
                self._force_comp = [fc.force.x, fc.force.y, fc.force.z, fc.torque.x, fc.torque.y, fc.torque.z]

    def _on_joint_states(self, msg: JointState) -> None:
        if len(msg.position) < 6:
            return
        with self._lock:
            self._mark("robot")
            vals = list(msg.position[:6])
            self._joints_rad = vals
            self._joints_deg = [math.degrees(v) for v in vals]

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

    def _on_six_force(self, msg: Wrench) -> None:
        with self._lock:
            self._mark("robot")
            self._force_raw = [msg.force.x, msg.force.y, msg.force.z, msg.torque.x, msg.torque.y, msg.torque.z]

    def _on_six_zero_force(self, msg: Wrench) -> None:
        with self._lock:
            self._mark("robot")
            self._force_zero = [msg.force.x, msg.force.y, msg.force.z, msg.torque.x, msg.torque.y, msg.torque.z]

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

    def _on_spacenav_joy(self, msg: Joy) -> None:
        with self._lock:
            self._mark("spacemouse")
            self._spacemouse_buttons = [int(b) for b in msg.buttons]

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
        try:
            resp = self._call_service_sync(self._cli_tool, req, timeout_s=6.0)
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

    def call_emergency_stop(self) -> Dict[str, Any]:
        # 1. Immediate burst publish to RM65 move_stop_cmd
        for _ in range(3):
            self._pub_stop.publish(Empty())
        details = ["已发送 3 次 /rm_driver/move_stop_cmd"]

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

    def snapshot(self) -> Dict[str, Any]:
        now_mono = time.monotonic()
        with self._lock:
            def _online(key: str, max_age: float = 1.5) -> bool:
                ts = self._last_rx.get(key)
                return ts is not None and (now_mono - ts) <= max_age

            online = {
                "robot": _online("robot", 1.5),
                "tool_manager": _online("tool_manager", 1.5),
                "orchestrator": self._cli_traj_rep.service_is_ready(),
                "data_recorder": _online("data_recorder", 2.5) or self._cli_rec.service_is_ready(),
                "spacemouse": _online("spacemouse", 1.5),
                "spacemouse_node": self._param_clients["spacemouse"]["get"].service_is_ready(),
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
                "events": list(self._events),
            }

        snap["processes"] = self.process_manager.statuses()
        snap["gravity_profiles"] = self.yaml_store.read_gravity_profiles()
        snap["trajectories"] = self.yaml_store.list_trajectories()
        snap["recordings"] = self.yaml_store.list_recordings()
        snap["disk_free_gib"] = self.yaml_store.disk_free_gib()
        return sanitize_json(snap)
