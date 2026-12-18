#!/usr/bin/env python3
"""End-to-end ROS 2 integration test for rm_spacemouse_teleop with trace CSV telemetry."""

import csv
import math
import os
import signal
import subprocess
import sys
import tempfile
import time

from ament_index_python.packages import get_package_prefix
import rclpy
from geometry_msgs.msg import Pose, Twist
from rclpy.node import Node
from rm_ros_interfaces.msg import Cartepos, Jointpos
from sensor_msgs.msg import JointState, Joy
from std_msgs.msg import Empty
import yaml


class MockArmAndSpaceMouse(Node):
    def __init__(self, initial_q) -> None:
        super().__init__("mock_arm_spacemouse_test")
        self.q = list(initial_q)
        self.movej_msgs = []
        self.movep_msgs = []
        self.stop_times = []

        self.pub_js = self.create_publisher(JointState, "/joint_states", 50)
        self.pub_pose = self.create_publisher(Pose, "/rm_driver/udp_arm_position", 50)
        self.pub_twist = self.create_publisher(Twist, "/spacenav/twist", 10)
        self.pub_joy = self.create_publisher(Joy, "/spacenav/joy", 10)

        self.create_subscription(Jointpos, "/rm_driver/movej_canfd_cmd", self._on_movej, 20)
        self.create_subscription(Cartepos, "/rm_driver/movep_canfd_cmd", self._on_movep, 20)
        self.create_subscription(Empty, "/rm_driver/move_stop_cmd", self._on_stop, 20)

    def _on_movej(self, msg: Jointpos) -> None:
        self.movej_msgs.append((time.monotonic(), list(msg.joint), msg.dof, msg.follow))
        if len(msg.joint) >= 6:
            self.q = [float(x) for x in msg.joint[:6]]
            self.publish_joint_state()

    def _on_movep(self, msg: Cartepos) -> None:
        self.movep_msgs.append((time.monotonic(), msg.pose))

    def _on_stop(self, _msg: Empty) -> None:
        self.stop_times.append(time.monotonic())

    def publish_joint_state(self) -> None:
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = [f"joint{i}" for i in range(1, 7)]
        js.position = list(self.q)
        self.pub_js.publish(js)

    def publish_pose(self, x: float, y: float, z: float) -> None:
        p = Pose()
        p.position.x = x
        p.position.y = y
        p.position.z = z
        p.orientation.w = 1.0
        self.pub_pose.publish(p)

    def publish_spacemouse(self, vx=0.0, vy=0.0, vz=0.0, wx=0.0, wy=0.0, wz=0.0, btn0=0, btn1=0) -> None:
        tw = Twist()
        tw.linear.x = float(vx)
        tw.linear.y = float(vy)
        tw.linear.z = float(vz)
        tw.angular.x = float(wx)
        tw.angular.y = float(wy)
        tw.angular.z = float(wz)
        self.pub_twist.publish(tw)

        joy = Joy()
        joy.header.stamp = self.get_clock().now().to_msg()
        joy.axes = [float(vx), float(vy), float(vz), float(wx), float(wy), float(wz)]
        joy.buttons = [int(btn0), int(btn1)]
        self.pub_joy.publish(joy)


def stop_proc(proc: subprocess.Popen) -> None:
    if proc.poll() is not None:
        return
    try:
        os.killpg(os.getpgid(proc.pid), signal.SIGINT)
        proc.wait(timeout=5)
    except Exception:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
        except Exception:
            pass


def main() -> int:
    rclpy.init()
    exe_path = os.path.join(
        get_package_prefix("rm_spacemouse_teleop"),
        "lib",
        "rm_spacemouse_teleop",
        "spacemouse_teleop_node",
    )

    # Part 1: movej_canfd closed-loop integration test
    node = MockArmAndSpaceMouse([0.0, 0.3, 1.2, 0.0, 1.64, 0.0])
    try:
        with tempfile.TemporaryDirectory(prefix="rm_teleop_integ_") as tmpdir:
            wp_path = os.path.join(tmpdir, "taught_waypoints.yaml")
            trace_path = os.path.join(tmpdir, "teleop_trace.csv")

            proc = subprocess.Popen(
                [
                    exe_path,
                    "--ros-args",
                    "-p", "backend_mode:=movej_canfd",
                    "-p", "control_frame:=base",
                    "-p", "control_rate_hz:=50.0",
                    "-p", "watchdog_timeout_ms:=150.0",
                    "-p", "require_deadman:=true",
                    "-p", "min_z_m:=-0.5",
                    "-p", f"waypoints_file:={wp_path}",
                    "-p", f"trace_csv_path:={trace_path}",
                ],
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
                start_new_session=True,
            )
            try:
                time.sleep(0.5)
                for _ in range(5):
                    node.publish_joint_state()
                    rclpy.spin_once(node, timeout_sec=0.02)

                # 1. Deadman released + twist active -> must send 0 movej cmds
                for _ in range(10):
                    node.publish_joint_state()
                    node.publish_spacemouse(vx=0.9, btn0=0, btn1=0)
                    time.sleep(0.02)
                    rclpy.spin_once(node, timeout_sec=0.0)
                assert len(node.movej_msgs) == 0, f"Moved without deadman: {len(node.movej_msgs)}"

                # 2. Deadman held + pure +X -> closed-loop motion for 0.8s
                for _ in range(40):
                    node.publish_joint_state()
                    node.publish_spacemouse(vx=0.8, btn0=1, btn1=0)
                    time.sleep(0.02)
                    rclpy.spin_once(node, timeout_sec=0.01)

                active_cmds = len(node.movej_msgs)
                assert active_cmds >= 25, f"Too few movej cmds: {active_cmds}"
                for _, joints, dof, follow in node.movej_msgs:
                    assert dof == 6 and len(joints) == 6 and follow is False
                    assert all(abs(j) < 6.3 for j in joints), f"Expected radians, got {joints}"

                # 3. Watchdog test: hold btn0=1 via joy, STOP publishing twist for 0.35s
                t_last_twist = time.monotonic()
                pre_stop_count = len(node.stop_times)
                pre_movej_count = len(node.movej_msgs)
                while time.monotonic() - t_last_twist < 0.35:
                    joy = Joy()
                    joy.header.stamp = node.get_clock().now().to_msg()
                    joy.axes = [0.0] * 6
                    joy.buttons = [1, 0]
                    node.pub_joy.publish(joy)
                    time.sleep(0.02)
                    rclpy.spin_once(node, timeout_sec=0.01)

                assert len(node.stop_times) > pre_stop_count, "Watchdog failed to publish move_stop_cmd"
                watchdog_delay = node.stop_times[pre_stop_count] - t_last_twist
                assert 0.13 <= watchdog_delay <= 0.35, f"Unexpected watchdog delay: {watchdog_delay:.3f}s"
                post_wd_count = len(node.movej_msgs)
                time.sleep(0.1)
                rclpy.spin_once(node, timeout_sec=0.02)
                assert len(node.movej_msgs) == post_wd_count, "Arm kept receiving cmds after watchdog trip"

                # 4. Waypoint button rising-edge debounce (held for 4 msgs -> must save 1 waypoint)
                for _ in range(4):
                    node.publish_spacemouse(btn0=0, btn1=1)
                    time.sleep(0.02)
                    rclpy.spin_once(node, timeout_sec=0.01)
                node.publish_spacemouse(btn0=0, btn1=0)
                time.sleep(0.05)
                rclpy.spin_once(node, timeout_sec=0.02)

                with open(wp_path, "r", encoding="utf-8") as f:
                    wp_data = yaml.safe_load(f)
                assert len(wp_data["waypoints"]) == 1, f"Expected 1 waypoint, got {wp_data}"
                assert len(wp_data["waypoints"][0]["joint_positions_rad"]) == 6

                stop_proc(proc)

                # Analyze trace.csv
                with open(trace_path, "r", encoding="utf-8") as f:
                    rows = list(csv.DictReader(f))
                active_rows = [r for r in rows if r["deadman"] == "1" and r["watchdog_ok"] == "1"]
                x_vals = [float(r["x"]) for r in active_rows]
                y_vals = [float(r["y"]) for r in active_rows]
                z_vals = [float(r["z"]) for r in active_rows]
                dx_mm = (x_vals[-1] - x_vals[0]) * 1000.0
                max_y_drift_mm = max(abs(y - y_vals[0]) for y in y_vals) * 1000.0
                max_z_drift_mm = max(abs(z - z_vals[0]) for z in z_vals) * 1000.0

                assert dx_mm > 10.0, f"dx_mm={dx_mm}"
                assert max_y_drift_mm < 0.5, f"max_y_drift_mm={max_y_drift_mm}"
                assert max_z_drift_mm < 0.5, f"max_z_drift_mm={max_z_drift_mm}"

                print(
                    f"PART 1 PASS (movej_canfd): active_cmds={active_cmds}, dx={dx_mm:.2f}mm, "
                    f"max_y_drift={max_y_drift_mm:.4f}mm, max_z_drift={max_z_drift_mm:.4f}mm, "
                    f"watchdog_trip={watchdog_delay*1000:.1f}ms, waypoints_saved=1"
                )
            finally:
                stop_proc(proc)
    finally:
        node.destroy_node()

    # Part 2: movep_canfd backend smoke + Z limit test
    node2 = MockArmAndSpaceMouse([0.0] * 6)
    try:
        with tempfile.TemporaryDirectory(prefix="rm_teleop_movep_") as tmpdir:
            proc2 = subprocess.Popen(
                [
                    exe_path,
                    "--ros-args",
                    "-p", "backend_mode:=movep_canfd",
                    "-p", "control_rate_hz:=50.0",
                    "-p", "min_z_m:=0.30",
                    "-p", f"waypoints_file:={os.path.join(tmpdir, 'wp.yaml')}",
                ],
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
                start_new_session=True,
            )
            try:
                time.sleep(0.5)
                for _ in range(30):
                    node2.publish_pose(0.3, 0.0, 0.31)
                    node2.publish_spacemouse(vz=-1.0, wz=0.5, btn0=1, btn1=0)
                    time.sleep(0.02)
                    rclpy.spin_once(node2, timeout_sec=0.01)
                assert len(node2.movep_msgs) >= 15
                min_z = min(p.position.z for _, p in node2.movep_msgs)
                assert min_z >= 0.30 - 1e-6, f"movep violated min_z_m: {min_z}"
                last_q = node2.movep_msgs[-1][1].orientation
                qnorm = math.sqrt(last_q.x**2 + last_q.y**2 + last_q.z**2 + last_q.w**2)
                assert abs(qnorm - 1.0) < 1e-4
                print(
                    f"PART 2 PASS (movep_canfd): cmds={len(node2.movep_msgs)}, "
                    f"min_z={min_z:.4f}m (>=0.3000m), quat_norm={qnorm:.6f}"
                )
            finally:
                stop_proc(proc2)
    finally:
        node2.destroy_node()

    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
