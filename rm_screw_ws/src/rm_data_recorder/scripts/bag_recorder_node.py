#!/usr/bin/env python3
from collections import deque
from datetime import datetime, timezone
import math
import os
import re
import shutil
import signal
import socket
import subprocess
import threading
import time
from typing import Deque, Dict, List, Optional, Tuple

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rm_data_recorder.paths import resolve_default_output_root_dir
from rm_screw_interfaces.msg import RecorderStatus, SyncedRobotState
from rm_screw_interfaces.srv import RecordControl
from sensor_msgs.msg import Image
import yaml


def sanitize_session_name(name: str) -> str:
    cleaned = re.sub(r"[^A-Za-z0-9_-]+", "_", name.strip()).strip("_")
    return cleaned


def _drain_stderr(pipe, tail: Deque[str]) -> None:
    """Continuously drain subprocess stderr into a bounded ring buffer to prevent pipe deadlock."""
    try:
        for line in iter(pipe.readline, ""):
            stripped = line.rstrip("\r\n")
            if stripped:
                tail.append(stripped)
    except (ValueError, OSError):
        pass
    finally:
        try:
            pipe.close()
        except Exception:
            pass


class BagRecorderNode(Node):
    """Lifecycle manager and health monitor for synchronized MCAP recording."""

    def __init__(self) -> None:
        super().__init__("bag_recorder_node")

        self.declare_parameter("output_root_dir", "")
        self.declare_parameter("min_free_disk_gb", 10.0)
        self.declare_parameter("enable_depth", False)
        self.declare_parameter("auto_start", False)
        self.declare_parameter("auto_session_name", "")
        self.declare_parameter("stop_timeout_sec", 15.0)
        self.declare_parameter("mcap_preset_profile", "fastwrite")
        self.declare_parameter("max_bag_size_mb", 1024)
        self.declare_parameter("tool_profile", "uncalibrated")
        self.declare_parameter("camera_names", ["cam_wrist", "cam_overhead"])
        self.declare_parameter("camera_enabled", [True, True])
        self.declare_parameter("camera_serials", ["", ""])
        self.declare_parameter(
            "reserved_topics",
            ["/tool_manager/state", "/spacenav/twist", "/spacenav/joy"],
        )
        self.declare_parameter("robot_state_stale_sec", 0.5)
        self.declare_parameter("camera_stale_sec", 1.0)
        self.declare_parameter("max_clock_skew_sec", 0.5)

        raw_root = str(self.get_parameter("output_root_dir").value)
        self._output_root_dir = resolve_default_output_root_dir(raw_root)
        self._min_free_disk_gb = float(self.get_parameter("min_free_disk_gb").value)
        self._default_enable_depth = bool(self.get_parameter("enable_depth").value)
        self._auto_start = bool(self.get_parameter("auto_start").value)
        self._auto_session_name = str(self.get_parameter("auto_session_name").value)
        self._stop_timeout_sec = float(self.get_parameter("stop_timeout_sec").value)
        self._mcap_preset_profile = str(self.get_parameter("mcap_preset_profile").value).strip()
        self._max_bag_size_mb = int(self.get_parameter("max_bag_size_mb").value)
        self._tool_profile = str(self.get_parameter("tool_profile").value)
        self._reserved_topics = [str(t) for t in self.get_parameter("reserved_topics").value]
        self._robot_stale_sec = float(self.get_parameter("robot_state_stale_sec").value)
        self._camera_stale_sec = float(self.get_parameter("camera_stale_sec").value)
        self._max_clock_skew_sec = float(self.get_parameter("max_clock_skew_sec").value)

        cam_names = [str(x) for x in self.get_parameter("camera_names").value]
        cam_enabled = [bool(x) for x in self.get_parameter("camera_enabled").value]
        cam_serials = [str(x) for x in self.get_parameter("camera_serials").value]
        self._cameras: List[Dict[str, object]] = []
        for idx, name in enumerate(cam_names):
            enabled = cam_enabled[idx] if idx < len(cam_enabled) else True
            serial = cam_serials[idx] if idx < len(cam_serials) else ""
            if enabled:
                self._cameras.append({"name": name, "serial_no": serial})

        self._lock = threading.Lock()
        self._proc: Optional[subprocess.Popen] = None
        self._stderr_tail: Deque[str] = deque(maxlen=200)
        self._stderr_thread: Optional[threading.Thread] = None
        self._is_recording = False
        self._session_name = ""
        self._session_dir = ""
        self._bag_dir = ""
        self._start_mono = 0.0
        self._start_iso = ""
        self._active_include_depth = self._default_enable_depth
        self._active_topics: List[str] = []

        self._robot_rx_times: Deque[float] = deque(maxlen=400)
        self._over_threshold_times: Deque[float] = deque(maxlen=400)
        self._last_robot_rx = 0.0
        self._last_robot_tool_profile = self._tool_profile
        self._total_robot_frames_session = 0
        self._over_threshold_frames_session = 0
        self._cam_last_rx: Dict[str, float] = {}
        self._cam_clock_skew: Dict[str, float] = {}

        self._status_pub = self.create_publisher(RecorderStatus, "/data_recorder/status", 10)
        self._srv = self.create_service(RecordControl, "/data_recorder/control", self._handle_control)

        self.create_subscription(
            SyncedRobotState, "/synced_robot_state", self._on_robot_state, 200
        )
        for cam in self._cameras:
            topic = f"/{cam['name']}/color/image_raw"
            self.create_subscription(
                Image,
                topic,
                lambda msg, t=topic: self._on_camera_image(t, msg),
                qos_profile_sensor_data,
            )

        self._status_timer = self.create_timer(1.0, self._publish_status)
        self._auto_start_timer = None
        if self._auto_start:
            self._auto_start_timer = self.create_timer(0.5, self._on_auto_start_once)

        self.get_logger().info(
            f"bag_recorder_node ready (output_root={self._output_root_dir}, "
            f"preset={self._mcap_preset_profile or 'default'}, max_bag_mb={self._max_bag_size_mb}, "
            f"default_depth={self._default_enable_depth}, auto_start={self._auto_start})"
        )

    def _on_auto_start_once(self) -> None:
        if self._auto_start_timer is not None:
            self._auto_start_timer.cancel()
            self._auto_start_timer = None
        ok, bag_path, msg = self.start_recording(
            session_name=self._auto_session_name,
            include_depth=self._default_enable_depth,
        )
        if ok:
            self.get_logger().info(f"Auto-started recording: {bag_path}")
        else:
            self.get_logger().error(f"Auto-start failed: {msg}")

    def _on_robot_state(self, msg: SyncedRobotState) -> None:
        now = time.monotonic()
        with self._lock:
            self._last_robot_rx = now
            self._robot_rx_times.append(now)
            if msg.timing_over_threshold:
                self._over_threshold_times.append(now)
            if self._is_recording:
                self._total_robot_frames_session += 1
                if msg.timing_over_threshold:
                    self._over_threshold_frames_session += 1
            if msg.active_tool_profile:
                self._last_robot_tool_profile = msg.active_tool_profile

    def _on_camera_image(self, topic: str, msg: Image) -> None:
        now_mono = time.monotonic()
        ros_now_sec = self.get_clock().now().nanoseconds * 1e-9
        msg_sec = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        skew = abs(ros_now_sec - msg_sec) if msg_sec > 0.0 else float("inf")
        with self._lock:
            self._cam_last_rx[topic] = now_mono
            self._cam_clock_skew[topic] = skew

    def _build_topic_list(self, include_depth: bool) -> List[str]:
        topics = [
            "/synced_robot_state",
            "/tf",
            "/tf_static",
        ]
        for cam in self._cameras:
            name = cam["name"]
            topics.append(f"/{name}/color/image_raw")
            topics.append(f"/{name}/color/camera_info")
            if include_depth:
                topics.append(f"/{name}/aligned_depth_to_color/image_raw")
                topics.append(f"/{name}/aligned_depth_to_color/camera_info")
        for rt in self._reserved_topics:
            if rt and rt not in topics:
                topics.append(rt)
        return topics

    def _get_free_disk_gb(self) -> float:
        os.makedirs(self._output_root_dir, exist_ok=True)
        usage = shutil.disk_usage(self._output_root_dir)
        return float(usage.free) / (1024.0 ** 3)

    def _write_session_meta(self, extra: Optional[Dict[str, object]] = None) -> None:
        if not self._session_dir:
            return
        meta = {
            "session_name": self._session_name,
            "session_dir": self._session_dir,
            "bag_dir": self._bag_dir,
            "storage_format": "mcap",
            "mcap_preset_profile": self._mcap_preset_profile or "default",
            "max_bag_size_mb": self._max_bag_size_mb,
            "start_time": self._start_iso,
            "include_depth": self._active_include_depth,
            "active_tool_profile": self._last_robot_tool_profile,
            "cameras": self._cameras,
            "topics": self._active_topics,
            "ros_distro": os.environ.get("ROS_DISTRO", "unknown"),
            "hostname": socket.gethostname(),
        }
        if extra:
            meta.update(extra)
        meta_path = os.path.join(self._session_dir, "session_meta.yaml")
        tmp_path = f"{meta_path}.tmp"
        with open(tmp_path, "w", encoding="utf-8") as f:
            yaml.safe_dump(meta, f, sort_keys=False, allow_unicode=True)
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp_path, meta_path)

    def start_recording(
        self, session_name: str = "", include_depth: bool = False
    ) -> Tuple[bool, str, str]:
        with self._lock:
            if self._is_recording:
                return (
                    False,
                    self._bag_dir,
                    f"Already recording session '{self._session_name}' at {self._bag_dir}",
                )

            free_gb = self._get_free_disk_gb()
            if free_gb < self._min_free_disk_gb:
                return (
                    False,
                    "",
                    f"Insufficient disk space: {free_gb:.2f} GB < limit {self._min_free_disk_gb:.2f} GB",
                )

            stamp_str = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
            clean_name = sanitize_session_name(session_name)
            folder_name = f"{stamp_str}_{clean_name}" if clean_name else stamp_str
            session_dir = os.path.join(self._output_root_dir, folder_name)
            if os.path.exists(session_dir):
                session_dir = f"{session_dir}_{int(time.time() * 1000) % 10000}"
            os.makedirs(session_dir, exist_ok=False)

            bag_dir = os.path.join(session_dir, "mcap_bag")
            topics = self._build_topic_list(include_depth=include_depth)
            cmd = ["ros2", "bag", "record", "-s", "mcap", "-o", bag_dir]
            if self._mcap_preset_profile:
                cmd.extend(["--storage-preset-profile", self._mcap_preset_profile])
            if self._max_bag_size_mb > 0:
                cmd.extend(["--max-bag-size", str(self._max_bag_size_mb * 1024 * 1024)])
            cmd.extend(topics)

            try:
                proc = subprocess.Popen(
                    cmd,
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.PIPE,
                    text=True,
                    start_new_session=True,
                )
            except Exception as exc:
                return False, "", f"Failed to launch ros2 bag record: {exc}"

            stderr_tail: Deque[str] = deque(maxlen=200)
            stderr_thread: Optional[threading.Thread] = None
            if proc.stderr is not None:
                stderr_thread = threading.Thread(
                    target=_drain_stderr,
                    args=(proc.stderr, stderr_tail),
                    daemon=True,
                )
                stderr_thread.start()

            time.sleep(0.35)
            ret = proc.poll()
            if ret is not None:
                if stderr_thread is not None:
                    stderr_thread.join(timeout=1.0)
                err_txt = "\n".join(stderr_tail).strip()
                return False, "", f"ros2 bag record exited early (code={ret}): {err_txt}"

            self._proc = proc
            self._stderr_tail = stderr_tail
            self._stderr_thread = stderr_thread
            self._is_recording = True
            self._session_name = clean_name or folder_name
            self._session_dir = session_dir
            self._bag_dir = bag_dir
            self._start_mono = time.monotonic()
            self._start_iso = datetime.now(timezone.utc).astimezone().isoformat(timespec="seconds")
            self._active_include_depth = bool(include_depth)
            self._active_topics = topics
            self._total_robot_frames_session = 0
            self._over_threshold_frames_session = 0
            self._write_session_meta({"status": "recording"})

            self.get_logger().info(
                f"Recording STARTED: bag={bag_dir}, include_depth={include_depth}, "
                f"preset={self._mcap_preset_profile or 'default'}, max_bag_mb={self._max_bag_size_mb}, "
                f"topics={len(topics)}"
            )
            return True, bag_dir, "Recording started"

    def stop_recording(self) -> Tuple[bool, str, str]:
        with self._lock:
            if not self._is_recording or self._proc is None:
                return False, "", "No active recording session"

            proc = self._proc
            stderr_thread = self._stderr_thread
            stderr_tail = self._stderr_tail
            bag_dir = self._bag_dir
            duration_sec = time.monotonic() - self._start_mono
            total_frames = self._total_robot_frames_session
            over_frames = self._over_threshold_frames_session

            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGINT)
            except ProcessLookupError:
                pass

            try:
                proc.wait(timeout=self._stop_timeout_sec)
            except subprocess.TimeoutExpired:
                self.get_logger().warn("ros2 bag record did not stop on SIGINT; sending SIGTERM")
                try:
                    os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
                except ProcessLookupError:
                    pass
                try:
                    proc.wait(timeout=5.0)
                except subprocess.TimeoutExpired:
                    try:
                        os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
                    except ProcessLookupError:
                        pass
                    try:
                        proc.wait(timeout=2.0)
                    except subprocess.TimeoutExpired:
                        pass

            if stderr_thread is not None:
                stderr_thread.join(timeout=1.0)

            stop_iso = datetime.now(timezone.utc).astimezone().isoformat(timespec="seconds")
            self._write_session_meta(
                {
                    "status": "stopped",
                    "stop_time": stop_iso,
                    "duration_sec": round(duration_sec, 3),
                    "total_robot_frames": total_frames,
                    "over_threshold_frames": over_frames,
                    "return_code": proc.returncode,
                }
            )
            if stderr_tail:
                self.get_logger().debug(f"ros2 bag stderr tail: {' | '.join(list(stderr_tail)[-5:])}")

            self._proc = None
            self._stderr_thread = None
            self._is_recording = False
            self.get_logger().info(
                f"Recording STOPPED: bag={bag_dir}, duration={duration_sec:.2f}s, "
                f"robot_frames={total_frames}, over_threshold={over_frames}"
            )
            return True, bag_dir, f"Recording stopped ({duration_sec:.2f}s)"

    def _handle_control(
        self, req: RecordControl.Request, res: RecordControl.Response
    ) -> RecordControl.Response:
        if req.start:
            ok, bag_path, msg = self.start_recording(
                session_name=req.session_name,
                include_depth=req.include_depth,
            )
        else:
            ok, bag_path, msg = self.stop_recording()
        res.success = ok
        res.bag_path = bag_path
        res.message = msg
        return res

    def _publish_status(self) -> None:
        now = time.monotonic()
        msg = RecorderStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "host"

        warnings: List[str] = []
        crashed_stderr_thread: Optional[threading.Thread] = None
        with self._lock:
            if self._is_recording and self._proc is not None and self._proc.poll() is not None:
                rc = self._proc.returncode
                duration_sec = max(0.0, now - self._start_mono)
                stop_iso = datetime.now(timezone.utc).astimezone().isoformat(timespec="seconds")
                tail_snapshot = list(self._stderr_tail)[-20:]
                self._write_session_meta(
                    {
                        "status": "crashed",
                        "stop_time": stop_iso,
                        "duration_sec": round(duration_sec, 3),
                        "total_robot_frames": self._total_robot_frames_session,
                        "over_threshold_frames": self._over_threshold_frames_session,
                        "return_code": rc,
                        "stderr_tail": tail_snapshot,
                    }
                )
                self.get_logger().error(
                    f"ros2 bag record exited unexpectedly (code={rc}): {' | '.join(tail_snapshot[-5:])}"
                )
                crashed_stderr_thread = self._stderr_thread
                self._stderr_thread = None
                self._proc = None
                self._is_recording = False
                warnings.append(f"ros2 bag record exited unexpectedly (code={rc})")

            msg.is_recording = self._is_recording
            msg.session_name = self._session_name
            msg.bag_path = self._bag_dir
            msg.duration_sec = (now - self._start_mono) if self._is_recording else 0.0
            msg.include_depth = self._active_include_depth if self._is_recording else self._default_enable_depth
            free_gb = self._get_free_disk_gb()
            msg.free_disk_gb = free_gb
            if free_gb < self._min_free_disk_gb:
                warnings.append(f"Low disk space: {free_gb:.2f} GB")

            msg.robot_state_online = (
                self._last_robot_rx > 0.0 and (now - self._last_robot_rx) <= self._robot_stale_sec
            )
            recent = [t for t in self._robot_rx_times if (now - t) <= 1.0]
            recent_over = [t for t in self._over_threshold_times if (now - t) <= 1.0]
            msg.robot_state_hz = float(len(recent)) if msg.robot_state_online else 0.0
            if self._is_recording and not msg.robot_state_online:
                warnings.append("/synced_robot_state offline during recording")
            if recent_over:
                warnings.append(
                    f"{len(recent_over)} robot frame(s) timing_over_threshold in last 1s"
                )

            online_cams: List[str] = []
            for topic, last_rx in self._cam_last_rx.items():
                if (now - last_rx) <= self._camera_stale_sec:
                    online_cams.append(topic)
                    skew = self._cam_clock_skew.get(topic, 0.0)
                    if not math.isfinite(skew):
                        warnings.append(f"Unstamped frame on {topic} (header.stamp=0)")
                    elif skew > self._max_clock_skew_sec:
                        warnings.append(
                            f"Clock skew on {topic}: {skew:.3f}s (check global_time_enabled)"
                        )
            msg.online_camera_topics = sorted(online_cams)

        if crashed_stderr_thread is not None:
            crashed_stderr_thread.join(timeout=1.0)

        msg.warnings = warnings
        self._status_pub.publish(msg)

    def destroy_node(self) -> bool:
        if self._is_recording:
            self.get_logger().info("Shutting down node; stopping active recording cleanly...")
            self.stop_recording()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = BagRecorderNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
