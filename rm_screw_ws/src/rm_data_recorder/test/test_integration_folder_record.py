#!/usr/bin/env python3
"""End-to-end integration test for independent per-topic folder recording on Jetson."""

import csv
from datetime import datetime
import os
import re
import signal
import subprocess
import sys
import tempfile
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Pose, Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rm_ros_interfaces.msg import (
    Armcurrentstatus,
    Jointcurrent,
    Jointenflag,
    Jointerrorcode,
    Jointspeed,
    Jointtemperature,
    Jointvoltage,
    Sixforce,
)
from rm_screw_interfaces.msg import RecorderStatus, ToolSystemState
from sensor_msgs.msg import CameraInfo, Image, JointState, Joy
from std_msgs.msg import UInt16
import yaml

from ament_index_python.packages import get_package_prefix
from rm_data_recorder.recorder_client import DataRecorderClient


class MockSensorRig(Node):
    def __init__(self) -> None:
        super().__init__("mock_sensor_rig_folder_test")
        self.pubs = {
            "joint_states": self.create_publisher(JointState, "/joint_states", 200),
            "joint_speed": self.create_publisher(Jointspeed, "/rm_driver/udp_joint_speed", 200),
            "arm_pos": self.create_publisher(Pose, "/rm_driver/udp_arm_position", 200),
            "six_force": self.create_publisher(Sixforce, "/rm_driver/udp_six_force", 200),
            "six_zero_force": self.create_publisher(Sixforce, "/rm_driver/udp_six_zero_force", 200),
            "arm_coord": self.create_publisher(UInt16, "/rm_driver/udp_arm_coordinate", 200),
            "joint_current": self.create_publisher(Jointcurrent, "/rm_driver/udp_joint_current", 200),
            "joint_voltage": self.create_publisher(Jointvoltage, "/rm_driver/udp_joint_voltage", 200),
            "joint_temp": self.create_publisher(Jointtemperature, "/rm_driver/udp_joint_temperature", 200),
            "joint_en": self.create_publisher(Jointenflag, "/rm_driver/udp_joint_en_flag", 200),
            "joint_err": self.create_publisher(Jointerrorcode, "/rm_driver/udp_joint_error_code", 200),
            "arm_status": self.create_publisher(Armcurrentstatus, "/rm_driver/udp_arm_current_status", 200),
            "tool_state": self.create_publisher(ToolSystemState, "/tool_manager/state", 50),
            "twist": self.create_publisher(Twist, "/spacenav/twist", 50),
            "joy": self.create_publisher(Joy, "/spacenav/joy", 50),
            "wrist_rgb": self.create_publisher(Image, "/cam_wrist/color/image_raw", 10),
            "wrist_rgb_info": self.create_publisher(CameraInfo, "/cam_wrist/color/camera_info", 10),
            "wrist_depth": self.create_publisher(Image, "/cam_wrist/aligned_depth_to_color/image_raw", 10),
            "wrist_depth_info": self.create_publisher(CameraInfo, "/cam_wrist/aligned_depth_to_color/camera_info", 10),
            "overhead_rgb": self.create_publisher(Image, "/cam_overhead/color/image_raw", 10),
            "overhead_rgb_info": self.create_publisher(CameraInfo, "/cam_overhead/color/camera_info", 10),
            "overhead_depth": self.create_publisher(Image, "/cam_overhead/aligned_depth_to_color/image_raw", 10),
            "overhead_depth_info": self.create_publisher(CameraInfo, "/cam_overhead/aligned_depth_to_color/camera_info", 10),
        }
        self.statuses = []
        self.create_subscription(RecorderStatus, "/data_recorder/status", self._on_status, 10)
        self._rgb_msgs = []
        for idx in range(5):
            rgb = np.zeros((480, 640, 3), dtype=np.uint8)
            rgb[:, :, 0] = (idx * 40) % 255
            rgb[:, :, 1] = 120
            rgb[:, :, 2] = 200
            msg = Image()
            msg.height = 480
            msg.width = 640
            msg.encoding = "rgb8"
            msg.step = 640 * 3
            msg.data = rgb.tobytes()
            self._rgb_msgs.append(msg)

        depth = np.full((480, 640), 1000, dtype=np.uint16)
        depth[10, 20] = 1543
        self._depth_msg = Image()
        self._depth_msg.height = 480
        self._depth_msg.width = 640
        self._depth_msg.encoding = "16UC1"
        self._depth_msg.step = 640 * 2
        self._depth_msg.data = depth.tobytes()

        self._cinfo_msg = CameraInfo()
        self._cinfo_msg.height = 480
        self._cinfo_msg.width = 640
        self._cinfo_msg.distortion_model = "plumb_bob"
        self._cinfo_msg.d = [0.0, 0.0, 0.0, 0.0, 0.0]
        self._cinfo_msg.k = [600.0, 0.0, 320.0, 0.0, 600.0, 240.0, 0.0, 0.0, 1.0]
        self._cinfo_msg.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        self._cinfo_msg.p = [600.0, 0.0, 320.0, 0.0, 0.0, 600.0, 240.0, 0.0, 0.0, 0.0, 1.0, 0.0]

    def _on_status(self, msg: RecorderStatus) -> None:
        self.statuses.append(msg)

    def publish_robot_tick(self, idx: int) -> None:
        stamp = self.get_clock().now().to_msg()

        js = JointState()
        js.header.stamp = stamp
        js.name = [f"joint{i}" for i in range(1, 7)]
        js.position = [0.1 * i + 0.001 * idx for i in range(6)]
        self.pubs["joint_states"].publish(js)

        spd = Jointspeed()
        spd.joint_speed = [float(i + 0.01 * idx) for i in range(6)]
        self.pubs["joint_speed"].publish(spd)

        pose = Pose()
        pose.position.x = 0.3 + 0.0001 * idx
        pose.position.y = -0.1
        pose.position.z = 0.45
        pose.orientation.x = 0.0
        pose.orientation.y = 0.70710678
        pose.orientation.z = 0.0
        pose.orientation.w = 0.70710678
        self.pubs["arm_pos"].publish(pose)

        sf = Sixforce()
        sf.force_fx = 1.25 + 0.01 * idx
        sf.force_fy = -0.5
        sf.force_fz = -9.81
        sf.force_mx = 0.02
        sf.force_my = -0.03
        sf.force_mz = 0.01
        self.pubs["six_force"].publish(sf)

        sz = Sixforce()
        sz.force_fx = 0.05
        sz.force_fy = -0.02
        sz.force_fz = -0.10
        sz.force_mx = 0.001
        sz.force_my = -0.002
        sz.force_mz = 0.001
        self.pubs["six_zero_force"].publish(sz)

        coord = UInt16()
        coord.data = 2
        self.pubs["arm_coord"].publish(coord)

        cur = Jointcurrent()
        cur.joint_current = [100.0 + i for i in range(6)]
        self.pubs["joint_current"].publish(cur)

        volt = Jointvoltage()
        volt.joint_voltage = [24.1 for _ in range(6)]
        self.pubs["joint_voltage"].publish(volt)

        temp = Jointtemperature()
        temp.joint_temperature = [35.5 + 0.5 * i for i in range(6)]
        self.pubs["joint_temp"].publish(temp)

        en = Jointenflag()
        en.joint_en_flag = [True] * 6
        self.pubs["joint_en"].publish(en)

        err = Jointerrorcode()
        err.joint_error = [0] * 6
        self.pubs["joint_err"].publish(err)

        st = Armcurrentstatus()
        st.arm_current_status = 1
        self.pubs["arm_status"].publish(st)

    def publish_optional_tick(self, idx: int) -> None:
        stamp = self.get_clock().now().to_msg()
        ts = ToolSystemState()
        ts.header.stamp = stamp
        ts.active_tool_id = "screwdriver"
        ts.quicklink_locked = True
        ts.quicklink_power_on = True
        ts.screwdriver_running = (idx % 2 == 0)
        ts.state_valid = True
        self.pubs["tool_state"].publish(ts)

        tw = Twist()
        tw.linear.z = -0.02
        tw.angular.z = 0.1
        self.pubs["twist"].publish(tw)

        joy = Joy()
        joy.header.stamp = stamp
        joy.axes = [0.0, 0.0, -0.2, 0.0, 0.0, 0.5]
        joy.buttons = [1, 0]
        self.pubs["joy"].publish(joy)

    def publish_camera_tick(self, idx: int, with_depth: bool = True) -> None:
        stamp = self.get_clock().now().to_msg()
        img = self._rgb_msgs[idx % len(self._rgb_msgs)]
        cinfo = self._cinfo_msg
        for prefix, cam_frame in [("wrist", "cam_wrist_color_optical_frame"), ("overhead", "cam_overhead_color_optical_frame")]:
            img.header.stamp = stamp
            img.header.frame_id = cam_frame
            self.pubs[f"{prefix}_rgb"].publish(img)

            cinfo.header.stamp = stamp
            cinfo.header.frame_id = cam_frame
            self.pubs[f"{prefix}_rgb_info"].publish(cinfo)

            if with_depth:
                self._depth_msg.header.stamp = stamp
                self._depth_msg.header.frame_id = cam_frame
                self.pubs[f"{prefix}_depth"].publish(self._depth_msg)
                self.pubs[f"{prefix}_depth_info"].publish(cinfo)


def print_tree(root_dir: str) -> None:
    print(f"=== SESSION DIRECTORY TREE: {root_dir} ===")
    for cur, dirs, files in os.walk(root_dir):
        dirs.sort()
        files.sort()
        rel = os.path.relpath(cur, root_dir)
        depth = 0 if rel == "." else rel.count(os.sep) + 1
        indent = "  " * depth
        if rel != ".":
            print(f"{indent}{os.path.basename(cur)}/")
            indent = "  " * (depth + 1)
        if os.path.basename(cur) in ("rgb", "depth") and len(files) > 4:
            for f in files[:2]:
                print(f"{indent}{f}")
            print(f"{indent}... ({len(files)} files total)")
            print(f"{indent}{files[-1]}")
        else:
            for f in files:
                print(f"{indent}{f}")


def main() -> int:
    rclpy.init()
    node = MockSensorRig()
    client = DataRecorderClient(node)

    with tempfile.TemporaryDirectory(prefix="rm_folder_integ_") as tmpdir:
        exe_path = os.path.join(
            get_package_prefix("rm_data_recorder"),
            "lib",
            "rm_data_recorder",
            "folder_recorder_node",
        )
        proc = subprocess.Popen(
            [
                exe_path,
                "--ros-args",
                "-p",
                f"output_root_dir:={tmpdir}",
                "-p",
                "min_free_disk_gb:=0.05",
                "-p",
                "tool_profile:=screwdriver",
                "-p",
                "jpeg_quality:=95",
                "-p",
                "png_compression:=1",
            ],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            start_new_session=True,
        )
        try:
            # Warm up discovery and ensure FastDDS service endpoints match symmetrically
            assert client.wait_for_service(timeout_sec=5.0), "Service not available"
            deadline = time.monotonic() + 5.0
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.05)
                if node.statuses:
                    break
            # Stream 2 warmup ticks before starting recording so DDS endpoints are active
            for w in range(2):
                node.publish_robot_tick(0)
                node.publish_camera_tick(w, with_depth=True)
                time.sleep(0.03)
                rclpy.spin_once(node, timeout_sec=0.02)

            # Test 1: 200Hz x 1.5s (300 robot ticks) + 30Hz cameras (RGB only, include_depth=False)
            ok, session_dir, msg = client.start_recording("screw_demo_01", include_depth=False)
            assert ok, f"start_recording failed: {msg}"

            rel_path = os.path.relpath(session_dir, tmpdir)
            assert re.match(
                r"^\d{4}/\d{2}/\d{4}-\d{2}-\d{2}_\d{2}-\d{2}-\d{2}_screw_demo_01$",
                rel_path.replace(os.sep, "/"),
            ), f"Unexpected session path format: {rel_path}"

            t0 = time.monotonic()
            robot_count = 300
            cam_idx = 0
            next_cam_t = t0
            for i in range(robot_count):
                target = t0 + i * 0.005
                rem = target - time.monotonic()
                if rem > 0.001:
                    time.sleep(rem - 0.0005)
                while time.monotonic() < target:
                    pass
                node.publish_robot_tick(i)
                if i % 10 == 0:
                    node.publish_optional_tick(i // 10)
                now = time.monotonic()
                if now >= next_cam_t:
                    node.publish_camera_tick(cam_idx, with_depth=True)
                    cam_idx += 1
                    next_cam_t += 1.0 / 30.0
                if i % 50 == 0:
                    rclpy.spin_once(node, timeout_sec=0.0)

            time.sleep(0.15)
            for _ in range(10):
                rclpy.spin_once(node, timeout_sec=0.02)

            stop_ok, stop_dir, stop_msg = client.stop_recording()
            assert stop_ok, f"stop_recording failed: {stop_msg}"
            assert stop_dir == session_dir

            with open(os.path.join(session_dir, "session_meta.yaml"), "r", encoding="utf-8") as f:
                meta = yaml.safe_load(f)

            assert meta["status"] == "stopped"
            assert meta["storage_format"] == "folder_csv_jpeg"
            assert meta["include_depth"] is False

            expected_robot_streams = [
                "joint_states",
                "joint_speed",
                "end_effector_pose",
                "six_force_raw",
                "six_force_zero",
                "force_coordinate",
                "joint_current",
                "joint_voltage",
                "joint_temperature",
                "joint_en_flag",
                "joint_error_code",
                "arm_status",
            ]
            for key in expected_robot_streams:
                st = meta["streams"][key]
                assert st["count"] == robot_count, f"{key}: expected {robot_count}, got {st['count']}"
                assert st["dropped_count"] == 0, f"{key}: dropped {st['dropped_count']}"

                csv_path = os.path.join(session_dir, key, "data.csv")
                with open(csv_path, "r", encoding="utf-8") as f:
                    rows = list(csv.reader(f))
                assert len(rows) == robot_count + 1
                mono_vals = [int(r[2]) for r in rows[1:]]
                wall_vals = [int(r[1]) for r in rows[1:]]
                assert all(mono_vals[j] <= mono_vals[j + 1] for j in range(len(mono_vals) - 1))
                assert all(wall_vals[j] <= wall_vals[j + 1] for j in range(len(wall_vals) - 1))

            for key in ["tool_state", "spacemouse_twist", "spacemouse_joy"]:
                assert meta["streams"][key]["count"] == 30
                assert meta["streams"][key]["dropped_count"] == 0

            for cam in ["cam_wrist", "cam_overhead"]:
                assert not os.path.exists(os.path.join(session_dir, cam, "depth")), "depth/ should not exist"
                assert os.path.isfile(os.path.join(session_dir, cam, "rgb_camera_info.yaml"))
                rgb_ts_path = os.path.join(session_dir, cam, "rgb_timestamps.csv")
                with open(rgb_ts_path, "r", encoding="utf-8") as f:
                    rgb_rows = list(csv.reader(f))
                assert meta["streams"][cam + "/rgb"]["dropped_count"] == 0
                assert len(rgb_rows) - 1 == cam_idx, f"{cam} rgb rows={len(rgb_rows)-1}, sent={cam_idx}"
                first_img = os.path.join(session_dir, cam, rgb_rows[1][4])
                decoded = cv2.imread(first_img, cv2.IMREAD_COLOR)
                assert decoded is not None and decoded.shape == (480, 640, 3)

            print("TEST 1 PASS: 200Hz x 12 robot topics (300/300 each, 0 drops) + 2x30Hz RGB + 3 optional topics")
            print_tree(session_dir)
            print("\n=== SAMPLE CSV SNIPPETS ===")
            for sample_rel in [
                "six_force_raw/data.csv",
                "end_effector_pose/data.csv",
                "joint_states/data.csv",
                "cam_wrist/rgb_timestamps.csv",
                "session_meta.yaml",
            ]:
                print(f"--- {sample_rel} ---")
                with open(os.path.join(session_dir, sample_rel), "r", encoding="utf-8") as f:
                    lines = f.read().splitlines()
                limit = 30 if sample_rel == "session_meta.yaml" else 4
                for ln in lines[:limit]:
                    print(ln)

            # Test 2: include_depth=True + silence produces 0 fake rows
            ok2, session_dir2, msg2 = client.start_recording("depth_and_silence", include_depth=True)
            assert ok2, f"start_recording2 failed: {msg2}"
            for i in range(10):
                node.publish_robot_tick(i)
                node.publish_camera_tick(i, with_depth=True)
                time.sleep(0.033)
                rclpy.spin_once(node, timeout_sec=0.0)

            # Complete silence for 0.4s
            time.sleep(0.4)
            stop_ok2, _, stop_msg2 = client.stop_recording()
            assert stop_ok2, stop_msg2

            with open(os.path.join(session_dir2, "session_meta.yaml"), "r", encoding="utf-8") as f:
                meta2 = yaml.safe_load(f)
            assert meta2["streams"]["joint_states"]["count"] == 10, "Fake rows emitted during silence!"
            assert meta2["streams"]["cam_wrist/depth"]["count"] == 10

            depth_ts = os.path.join(session_dir2, "cam_wrist", "depth_timestamps.csv")
            with open(depth_ts, "r", encoding="utf-8") as f:
                d_rows = list(csv.reader(f))
            d_img = cv2.imread(os.path.join(session_dir2, "cam_wrist", d_rows[1][4]), cv2.IMREAD_UNCHANGED)
            assert d_img is not None and d_img.dtype == np.uint16
            assert int(d_img[10, 20]) == 1543
            assert int(d_img[0, 0]) == 1000
            print("\nTEST 2 PASS: include_depth=True (exact uint16 PNG 1543mm) + 0 fake rows during silence")
        finally:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGINT)
                proc.wait(timeout=5)
            except Exception:
                try:
                    os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
                except Exception:
                    pass
            node.destroy_node()
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
