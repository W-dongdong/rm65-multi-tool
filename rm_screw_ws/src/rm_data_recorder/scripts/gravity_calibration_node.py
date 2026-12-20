#!/usr/bin/env python3
"""Universal safe high-altitude gravity calibration node for RM65-6FB."""

import math
import os
from pathlib import Path
import shutil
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
from rm_data_recorder.gravity_pose_planner import (
    SafePosePlan,
    generate_safe_wrist_poses,
    update_device_info_gravity_md,
)
from rm_data_recorder.paths import resolve_repo_root
from rm_ros_interfaces.msg import Movej
from rm_screw_interfaces.msg import SyncedRobotState
from rm_screw_interfaces.srv import SetToolProfile
from std_msgs.msg import Bool
import yaml


class GravityCalibrationNode(Node):
    """Reusable multi-pose gravity compensator calibration CLI node."""

    def __init__(self) -> None:
        super().__init__("gravity_calibration_node")

        share_dir = get_package_share_directory("rm_data_recorder")
        default_poses = os.path.join(share_dir, "config", "gravity_calib_poses.yaml")
        repo_root = resolve_repo_root()
        src_params = str(repo_root / "rm_screw_ws/src/rm_data_recorder/config/gravity_comp_params.yaml")
        default_params = src_params if os.path.exists(src_params) else os.path.join(share_dir, "config", "gravity_comp_params.yaml")
        default_md = str(repo_root / "docs/HARDWARE_DEVICE_INFO.md")

        self.declare_parameter("tool_profile", "empty_quicklink")
        self.declare_parameter("poses_file", default_poses)
        self.declare_parameter("params_file", default_params)
        self.declare_parameter("auto_safe_poses", True)
        self.declare_parameter("tool_length_m", 0.28)
        self.declare_parameter("min_flange_z_m", 0.50)
        self.declare_parameter("min_tip_z_m", 0.40)
        self.declare_parameter("max_tip_z_m", 0.98)
        self.declare_parameter("speed_percent", 15)
        self.declare_parameter("settle_sec", 1.5)
        self.declare_parameter("samples_per_pose", 80)
        self.declare_parameter("max_force_rms_n", 0.5)
        self.declare_parameter("max_torque_rms_nm", 0.05)
        self.declare_parameter("dry_run", False)
        self.declare_parameter("plan_only", False)
        self.declare_parameter("yes", False)
        self.declare_parameter("apply_to_aggregator", True)
        self.declare_parameter("return_to_start", True)
        self.declare_parameter("sync_install_yaml", True)
        self.declare_parameter("device_info_md", default_md)
        self.declare_parameter("move_timeout_sec", 120.0)
        self.declare_parameter("sample_timeout_sec", 8.0)

        self.tool_profile = str(self.get_parameter("tool_profile").value)
        self.poses_file = os.path.abspath(os.path.expanduser(str(self.get_parameter("poses_file").value)))
        self.params_file = os.path.abspath(os.path.expanduser(str(self.get_parameter("params_file").value)))
        self.auto_safe_poses = bool(self.get_parameter("auto_safe_poses").value)
        self.tool_length_m = float(self.get_parameter("tool_length_m").value)
        self.min_flange_z_m = float(self.get_parameter("min_flange_z_m").value)
        self.min_tip_z_m = float(self.get_parameter("min_tip_z_m").value)
        self.max_tip_z_m = float(self.get_parameter("max_tip_z_m").value)
        self.speed_percent = int(self.get_parameter("speed_percent").value)
        self.settle_sec = float(self.get_parameter("settle_sec").value)
        self.samples_per_pose = int(self.get_parameter("samples_per_pose").value)
        self.max_force_rms_n = float(self.get_parameter("max_force_rms_n").value)
        self.max_torque_rms_nm = float(self.get_parameter("max_torque_rms_nm").value)
        self.dry_run = bool(self.get_parameter("dry_run").value)
        self.auto_confirm = bool(self.get_parameter("yes").value)
        self.apply_to_aggregator = bool(self.get_parameter("apply_to_aggregator").value)
        self.return_to_start = bool(self.get_parameter("return_to_start").value)
        self.sync_install_yaml = bool(self.get_parameter("sync_install_yaml").value)
        self.device_info_md = os.path.expanduser(str(self.get_parameter("device_info_md").value))
        self.move_timeout_sec = float(self.get_parameter("move_timeout_sec").value)
        self.sample_timeout_sec = float(self.get_parameter("sample_timeout_sec").value)
        self._install_params_file = os.path.join(share_dir, "config", "gravity_comp_params.yaml")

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
        self._sub_movej_result = self.create_subscription(Bool, "/rm_driver/movej_result", self._on_movej_result, 10)
        self._set_tool_cli = self.create_client(SetToolProfile, "/robot_state_aggregator/set_tool_profile")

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
        with self._lock:
            self._movej_ok = bool(msg.data)
        self._movej_event.set()

    def _spin_sleep(self, duration_sec: float) -> None:
        deadline = time.monotonic() + duration_sec
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)

    def _wait_dds_ready(self, timeout_sec: float = 5.0) -> bool:
        deadline = time.monotonic() + timeout_sec
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            with self._lock:
                has_state = self._latest_state is not None
            has_cmd_sub = self._movej_pub.get_subscription_count() > 0
            has_res_pub = self.count_publishers("/rm_driver/movej_result") > 0
            if has_state and has_cmd_sub and has_res_pub:
                break
        with self._lock:
            has_state_now = self._latest_state is not None
        self.get_logger().info(
            f"DDS ready: state={has_state_now}, "
            f"movej_cmd_subs={self._movej_pub.get_subscription_count()}, "
            f"movej_res_pubs={self.count_publishers('/rm_driver/movej_result')}"
        )
        self._spin_sleep(0.3)
        with self._lock:
            return self._latest_state is not None

    def _move_to_pose(self, joints_rad: List[float], speed_percent: int) -> bool:
        with self._lock:
            st = self._latest_state
        if st is not None and st.joint_positions_valid and len(st.joint_positions) == 6:
            diffs = [abs(float(st.joint_positions[i]) - float(joints_rad[i])) for i in range(6)]
            if all(np.isfinite(d) for d in diffs) and max(diffs) < 0.02:
                self.get_logger().info(
                    f"Already at target pose (max_err={max(diffs):.4f} rad < 0.02); skipping MoveJ"
                )
                return True
        self._movej_event.clear()
        with self._lock:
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

        with self._lock:
            movej_ok = self._movej_ok
        if not movej_ok:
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
        if not self._wait_dds_ready(5.0):
            self.get_logger().error("No /synced_robot_state messages received. Is aggregator running?")
            return 2

        pose_plan: Optional[SafePosePlan] = None
        if self.auto_safe_poses:
            with self._lock:
                st = self._latest_state
            anchor = (0.0, 17.0, 10.0)
            if st is not None and st.joint_positions_valid and len(st.joint_positions) == 6 and all(np.isfinite(x) for x in st.joint_positions[:3]):
                j1, j2, j3 = [math.degrees(float(x)) for x in st.joint_positions[:3]]
                # Anchor around current high-altitude pose when already raised; otherwise use safe default
                if st.end_effector_pose_valid and st.end_effector_pose.position.z >= self.min_flange_z_m:
                    anchor = (round(j1, 1), round(j2, 1), round(j3, 1))
            pose_plan = generate_safe_wrist_poses(
                anchor_j123_deg=anchor,
                tool_length_m=self.tool_length_m,
                min_flange_z_m=self.min_flange_z_m,
                min_tip_z_m=self.min_tip_z_m,
                max_tip_z_m=self.max_tip_z_m,
            )
            poses = pose_plan.poses_rad
            speed = self.speed_percent
            settle_sec = self.settle_sec
            samples_per_pose = self.samples_per_pose
            max_force_rms = self.max_force_rms_n
            max_torque_rms = self.max_torque_rms_nm
            self.get_logger().info(
                f"Auto safe poses ready (anchor J1-3={anchor}, tool={self.tool_length_m*1000:.0f}mm, "
                f"flange_z>={pose_plan.min_flange_z_m*1000:.0f}mm, "
                f"tip_z=[{pose_plan.min_tip_z_m*1000:.0f},{pose_plan.max_tip_z_m*1000:.0f}]mm, "
                f"cond=({pose_plan.cond_force:.1f},{pose_plan.cond_torque:.1f}))"
            )
        else:
            with open(self.poses_file, "r", encoding="utf-8") as f:
                cfg = yaml.safe_load(f)
            poses = cfg["poses_rad"]
            speed = int(cfg.get("speed_percent", self.speed_percent))
            settle_sec = float(cfg.get("settle_sec", self.settle_sec))
            samples_per_pose = int(cfg.get("samples_per_pose", self.samples_per_pose))
            max_force_rms = float(cfg.get("max_force_rms_n", self.max_force_rms_n))
            max_torque_rms = float(cfg.get("max_torque_rms_nm", self.max_torque_rms_nm))

        self.get_logger().info(
            f"Universal Gravity Calibration: profile='{self.tool_profile}', "
            f"poses={len(poses)}, speed={speed}%, samples/pose={samples_per_pose}, "
            f"auto_safe_poses={self.auto_safe_poses}, dry_run={self.dry_run}"
        )

        if bool(self.get_parameter("plan_only").value):
            for idx, joints in enumerate(poses):
                self.get_logger().info(
                    f"[plan_only] pose {idx + 1}: J(deg)={[round(math.degrees(float(x)), 1) for x in joints]}"
                )
            self.get_logger().info("[plan_only] No motion executed.")
            return 0

        if not self.auto_confirm:
            ans = input(
                f"\n[SAFETY] Confirm workspace around RM65-6FB is clear for {len(poses)} calibration poses "
                f"(tool='{self.tool_profile}')? Type 'YES' to start: "
            ).strip()
            if ans != "YES":
                self.get_logger().warn("Calibration aborted by user before motion.")
                return 1

        pose_quats, pose_forces, pose_torques = [], [], []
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
                f"Pose {idx + 1} sampled: quat={[round(x, 5) for x in q_avg]}, "
                f"F={[round(x, 4) for x in f_avg]}, M={[round(x, 4) for x in m_avg]}"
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

        if self.sync_install_yaml and os.path.abspath(self.params_file) != os.path.abspath(self._install_params_file):
            if os.path.isdir(os.path.dirname(self._install_params_file)):
                shutil.copy2(self.params_file, self._install_params_file)
                self.get_logger().info(f"Synced gravity YAML -> {self._install_params_file}")

        if self.apply_to_aggregator and self._set_tool_cli.wait_for_service(timeout_sec=2.0):
            req = SetToolProfile.Request()
            req.tool_profile = self.tool_profile
            req.reload_yaml = True
            fut = self._set_tool_cli.call_async(req)
            rclpy.spin_until_future_complete(self, fut, timeout_sec=3.0)
            if fut.done() and fut.result() is not None:
                self.get_logger().info(f"Aggregator updated: {fut.result().message}")

        post_fc = None
        if self.return_to_start and poses:
            self.get_logger().info("Returning gently to pose 1/8 for post-calibration check...")
            if self._move_to_pose(poses[0], speed):
                self._spin_sleep(1.5)
                with self._lock:
                    st = self._latest_state
                if st is not None and st.gravity_comp_valid and len(st.compensated_six_force) == 6:
                    post_fc = [float(x) for x in st.compensated_six_force]
                    self.get_logger().info(f"Post-calib live force_comp: {[round(x, 4) for x in post_fc]}")

        if self.device_info_md:
            update_device_info_gravity_md(
                self.device_info_md, self.tool_profile, res, pose_plan=pose_plan, post_force_comp=post_fc
            )
            self.get_logger().info(f"Updated Markdown log: {self.device_info_md}")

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
