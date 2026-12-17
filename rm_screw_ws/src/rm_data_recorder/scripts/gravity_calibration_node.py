#!/usr/bin/env python3
import os
import sys
import threading
import time
from typing import List, Optional

from ament_index_python.packages import get_package_share_directory
import numpy as np
import rclpy
from rclpy.node import Node
from rm_data_recorder.gravity_calibrator import (
    average_quaternions_xyzw,
    solve_gravity_parameters,
    update_gravity_yaml,
)
from rm_ros_interfaces.msg import Movej
from rm_screw_interfaces.msg import SyncedRobotState
from rm_screw_interfaces.srv import SetToolProfile
from std_msgs.msg import Bool
import yaml


class GravityCalibrationNode(Node):
    """Manual offline multi-pose gravity compensator calibration CLI node."""

    def __init__(self) -> None:
        super().__init__("gravity_calibration_node")

        share_dir = get_package_share_directory("rm_data_recorder")
        default_poses = os.path.join(share_dir, "config", "gravity_calib_poses.yaml")
        default_params = os.path.join(share_dir, "config", "gravity_comp_params.yaml")

        self.declare_parameter("tool_profile", "empty_quicklink")
        self.declare_parameter("poses_file", default_poses)
        self.declare_parameter("params_file", default_params)
        self.declare_parameter("dry_run", False)
        self.declare_parameter("yes", False)
        self.declare_parameter("apply_to_aggregator", True)
        self.declare_parameter("move_timeout_sec", 20.0)
        self.declare_parameter("sample_timeout_sec", 5.0)

        self.tool_profile = str(self.get_parameter("tool_profile").value)
        self.poses_file = os.path.abspath(
            os.path.expanduser(str(self.get_parameter("poses_file").value))
        )
        self.params_file = os.path.abspath(
            os.path.expanduser(str(self.get_parameter("params_file").value))
        )
        self.dry_run = bool(self.get_parameter("dry_run").value)
        self.auto_confirm = bool(self.get_parameter("yes").value)
        self.apply_to_aggregator = bool(self.get_parameter("apply_to_aggregator").value)
        self.move_timeout_sec = float(self.get_parameter("move_timeout_sec").value)
        self.sample_timeout_sec = float(self.get_parameter("sample_timeout_sec").value)

        self._lock = threading.Lock()
        self._latest_state: Optional[SyncedRobotState] = None
        self._collecting = False
        self._collected_quats: List[List[float]] = []
        self._collected_forces: List[List[float]] = []
        self._collected_torques: List[List[float]] = []
        self._movej_event = threading.Event()
        self._movej_ok = False

        self._movej_pub = self.create_publisher(Movej, "/rm_driver/movej_cmd", 10)
        self.create_subscription(SyncedRobotState, "/synced_robot_state", self._on_state, 50)
        self.create_subscription(Bool, "/rm_driver/movej_result", self._on_movej_result, 10)
        self._set_tool_cli = self.create_client(
            SetToolProfile, "/robot_state_aggregator/set_tool_profile"
        )

    def _on_state(self, msg: SyncedRobotState) -> None:
        with self._lock:
            self._latest_state = msg
            if self._collecting and msg.raw_six_force_valid and msg.end_effector_pose_valid:
                q = msg.end_effector_pose.orientation
                f = msg.raw_six_force
                self._collected_quats.append([q.x, q.y, q.z, q.w])
                self._collected_forces.append([f[0], f[1], f[2]])
                self._collected_torques.append([f[3], f[4], f[5]])

    def _on_movej_result(self, msg: Bool) -> None:
        self._movej_ok = bool(msg.data)
        self._movej_event.set()

    def _spin_sleep(self, duration_sec: float) -> None:
        deadline = time.monotonic() + duration_sec
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)

    def _move_to_pose(self, joints_rad: List[float], speed_percent: int) -> bool:
        self._movej_event.clear()
        self._movej_ok = False
        cmd = Movej()
        cmd.joint = [float(v) for v in joints_rad]
        cmd.speed = int(max(1, min(100, speed_percent)))
        cmd.block = True
        cmd.trajectory_connect = 0
        cmd.dof = 6
        self._movej_pub.publish(cmd)

        deadline = time.monotonic() + self.move_timeout_sec
        while rclpy.ok() and not self._movej_event.is_set():
            if time.monotonic() >= deadline:
                self.get_logger().error("MoveJ timed out waiting for /rm_driver/movej_result")
                return False
            rclpy.spin_once(self, timeout_sec=0.05)

        if not self._movej_ok:
            self.get_logger().error("MoveJ reported failure (movej_result=false)")
            return False
        return True

    def _collect_samples(self, count: int) -> Optional[tuple]:
        with self._lock:
            self._collected_quats.clear()
            self._collected_forces.clear()
            self._collected_torques.clear()
            self._collecting = True

        deadline = time.monotonic() + self.sample_timeout_sec
        while rclpy.ok():
            with self._lock:
                cur_n = len(self._collected_quats)
            if cur_n >= count:
                break
            if time.monotonic() >= deadline:
                with self._lock:
                    self._collecting = False
                self.get_logger().error(
                    f"Timed out collecting samples ({cur_n}/{count} valid frames received)"
                )
                return None
            rclpy.spin_once(self, timeout_sec=0.02)

        with self._lock:
            self._collecting = False
            quats = np.asarray(self._collected_quats[:count], dtype=np.float64)
            forces = np.asarray(self._collected_forces[:count], dtype=np.float64)
            torques = np.asarray(self._collected_torques[:count], dtype=np.float64)

        avg_quat = average_quaternions_xyzw(quats).tolist()
        avg_force = np.mean(forces, axis=0).tolist()
        avg_torque = np.mean(torques, axis=0).tolist()
        return avg_quat, avg_force, avg_torque

    def run(self) -> int:
        with open(self.poses_file, "r", encoding="utf-8") as f:
            cfg = yaml.safe_load(f)
        poses = cfg["poses_rad"]
        speed = int(cfg.get("speed_percent", 15))
        settle_sec = float(cfg.get("settle_sec", 1.0))
        samples_per_pose = int(cfg.get("samples_per_pose", 80))
        max_force_rms = float(cfg.get("max_force_rms_n", 0.5))
        max_torque_rms = float(cfg.get("max_torque_rms_nm", 0.05))

        self.get_logger().info(
            f"Manual Gravity Calibration: profile='{self.tool_profile}', "
            f"poses={len(poses)}, speed={speed}%, samples/pose={samples_per_pose}, "
            f"dry_run={self.dry_run}"
        )

        if not self.auto_confirm:
            ans = input(
                f"\n[SAFETY] Confirm workspace around RM65-6F is clear for {len(poses)} calibration poses "
                f"(tool='{self.tool_profile}')? Type 'YES' to start: "
            ).strip()
            if ans != "YES":
                self.get_logger().warn("Calibration aborted by user before motion.")
                return 1

        # Wait briefly for /synced_robot_state to confirm connection
        self._spin_sleep(0.5)
        with self._lock:
            if self._latest_state is None:
                self.get_logger().error("No /synced_robot_state messages received. Is aggregator running?")
                return 2

        pose_quats = []
        pose_forces = []
        pose_torques = []

        for idx, joints in enumerate(poses):
            self.get_logger().info(f"Moving to pose {idx + 1}/{len(poses)}: {joints}")
            if not self._move_to_pose(joints, speed):
                return 3
            self._spin_sleep(settle_sec)
            sampled = self._collect_samples(samples_per_pose)
            if sampled is None:
                return 4
            q_avg, f_avg, m_avg = sampled
            pose_quats.append(q_avg)
            pose_forces.append(f_avg)
            pose_torques.append(m_avg)
            self.get_logger().info(
                f"Pose {idx + 1} sampled: F={[round(x, 4) for x in f_avg]}, "
                f"M={[round(x, 4) for x in m_avg]}"
            )

        res = solve_gravity_parameters(
            pose_quats,
            pose_forces,
            pose_torques,
            max_force_rms_n=max_force_rms,
            max_torque_rms_nm=max_torque_rms,
        )
        self.get_logger().info(res.message)

        if not res.passed:
            self.get_logger().error("Calibration failed threshold/conditioning check; YAML NOT updated.")
            return 5

        if self.dry_run:
            self.get_logger().info("Dry-run enabled; skipping YAML write.")
            return 0

        update_gravity_yaml(self.params_file, self.tool_profile, res)
        self.get_logger().info(f"Updated gravity YAML: {self.params_file}")

        if self.apply_to_aggregator and self._set_tool_cli.wait_for_service(timeout_sec=2.0):
            req = SetToolProfile.Request()
            req.tool_profile = self.tool_profile
            req.reload_yaml = True
            fut = self._set_tool_cli.call_async(req)
            rclpy.spin_until_future_complete(self, fut, timeout_sec=3.0)
            if fut.done() and fut.result() is not None:
                self.get_logger().info(f"Aggregator updated: {fut.result().message}")

        return 0


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GravityCalibrationNode()
    rc = 1
    try:
        rc = node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(rc)


if __name__ == "__main__":
    main()
