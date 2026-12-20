#!/usr/bin/env python3
"""Dedicated small-angle, zero-tool-roll gravity calibration for tethered tools (e.g. screwdriver).

Unlike the large-angle 8-pose wrist calibrator (which spins J6 by 270 deg and J4 by 180 deg),
this script keeps J1, J2, J3, and J6 100% FROZEN (delta J6 = 0 deg) and only performs gentle
J4/J5 tilts (~+-18 deg) around the arm's current pose. Because small tilts have weak lever arm
for separating sensor zero-bias from gravity, it reuses the verified sensor zero-bias
(force_bias, torque_bias) averaged from the calibrated large-angle profiles
(empty_quicklink, suction_evs01, gripper_90d), reducing conditioning from ~165 down to ~4-5.
"""

import argparse
import math
import os
from pathlib import Path
import shutil
import sys
import threading
import time
from typing import List, Optional, Sequence, Tuple

import numpy as np

from rm_data_recorder.gravity_calibrator import (
    G_STANDARD,
    average_quaternions_xyzw,
    estimate_sensor_bias_from_yaml,
    solve_gravity_known_bias,
    solve_gravity_parameters,
    update_gravity_yaml,
)
from rm_data_recorder.gravity_pose_planner import (
    fk_rm65_6fb,
    rot_to_quat_xyzw,
    update_device_info_gravity_md,
)
from rm_data_recorder.paths import resolve_repo_root

# Gentle wrist tilts (dJ4_deg, dJ5_deg) with dJ1=dJ2=dJ3=dJ6=0 deg
DEFAULT_SMALL_TILTS_DEG: List[Tuple[float, float]] = [
    (0.0, 0.0),
    (0.0, 8.0),
    (16.0, 0.0),
    (16.0, -18.0),
    (0.0, -18.0),
    (-16.0, -18.0),
    (-16.0, 0.0),
]

RM65_LIMITS_DEG: List[Tuple[float, float]] = [
    (-178.0, 178.0),
    (-130.0, 130.0),
    (-135.0, 135.0),
    (-178.0, 178.0),
    (-128.0, 128.0),
    (-360.0, 360.0),
]


def build_small_angle_poses(
    anchor_q_deg: Sequence[float],
    tilts_deg: Sequence[Tuple[float, float]] = DEFAULT_SMALL_TILTS_DEG,
    tool_length_m: float = 0.32,
    min_flange_z_m: float = 0.48,
    min_tip_z_m: float = 0.30,
    max_step_deg: float = 22.0,
) -> dict:
    """Build & FK-verify small-angle zero-roll wrist poses anchored at anchor_q_deg."""
    if len(anchor_q_deg) != 6:
        raise ValueError("Expected 6 anchor joint angles")
    poses_deg: List[List[float]] = []
    min_fz = float("inf")
    min_tz = float("inf")
    max_tz = -float("inf")
    prev_q = list(anchor_q_deg)
    max_step_seen = 0.0

    for idx, (d4, d5) in enumerate(tilts_deg):
        q = [
            float(anchor_q_deg[0]),
            float(anchor_q_deg[1]),
            float(anchor_q_deg[2]),
            float(anchor_q_deg[3]) + float(d4),
            float(anchor_q_deg[4]) + float(d5),
            float(anchor_q_deg[5]),  # J6 strictly frozen!
        ]
        for j_idx, (lo, hi) in enumerate(RM65_LIMITS_DEG):
            if not (lo <= q[j_idx] <= hi):
                raise ValueError(f"Pose {idx+1} J{j_idx+1}={q[j_idx]:.2f} deg outside [{lo}, {hi}]")
        step_deg = max(abs(q[j] - prev_q[j]) for j in range(6))
        if idx > 0:
            max_step_seen = max(max_step_seen, step_deg)
            if step_deg > max_step_deg + 1e-6:
                raise ValueError(f"Pose {idx+1} step {step_deg:.1f} deg exceeds max_step_deg={max_step_deg:.1f}")

        # Verify 15-step interpolated trajectory between prev_q and q
        steps = 1 if idx == 0 else 15
        for s in range(steps + 1):
            alpha = s / float(steps) if steps > 0 else 1.0
            qm = [prev_q[j] + alpha * (q[j] - prev_q[j]) for j in range(6)]
            p_flange, p_tip, _ = fk_rm65_6fb([math.radians(x) for x in qm], tcp_z_m=tool_length_m)
            fz, tz = float(p_flange[2]), float(p_tip[2])
            min_fz = min(min_fz, fz)
            min_tz = min(min_tz, tz)
            max_tz = max(max_tz, tz)
            if fz < min_flange_z_m:
                raise ValueError(f"Pose {idx+1} interp flange Z={fz*1000:.1f}mm < {min_flange_z_m*1000:.0f}mm")
            if tz < min_tip_z_m:
                raise ValueError(f"Pose {idx+1} interp tip Z={tz*1000:.1f}mm < {min_tip_z_m*1000:.0f}mm")

        poses_deg.append(q)
        prev_q = q

    poses_rad = [[math.radians(v) for v in q] for q in poses_deg]
    # Synthetic conditioning check with known bias
    quats, fs, ms = [], [], []
    gb_syn = np.array([0.0, 0.0, -2.0 * G_STANDARD])
    for qr in poses_rad:
        _, _, rot = fk_rm65_6fb(qr, tcp_z_m=tool_length_m)
        quats.append(rot_to_quat_xyzw(rot))
        fg = rot.T @ gb_syn
        fs.append(fg.tolist())
        ms.append(np.cross([0.0, 0.0, 0.10], fg).tolist())
    syn_res = solve_gravity_known_bias(
        quats, fs, ms, force_bias=[0.0, 0.0, 0.0], torque_bias=[0.0, 0.0, 0.0], max_cond=500.0
    )
    return {
        "poses_deg": poses_deg,
        "poses_rad": poses_rad,
        "min_flange_z_m": min_fz,
        "min_tip_z_m": min_tz,
        "max_tip_z_m": max_tz,
        "max_step_deg": max_step_seen,
        "cond_force": syn_res.condition_number_force,
        "cond_torque": syn_res.condition_number_torque,
    }


def main() -> int:
    repo_root = resolve_repo_root()
    ws_src = repo_root / "rm_screw_ws/src"
    ws_inst = repo_root / "rm_screw_ws/install"
    src_params = ws_src / "rm_data_recorder/config/gravity_comp_params.yaml"
    inst_params = ws_inst / "rm_data_recorder/share/rm_data_recorder/config/gravity_comp_params.yaml"
    default_params = str(src_params if src_params.exists() else inst_params)
    default_inst_params = str(inst_params)
    default_md = str(repo_root / "docs/HARDWARE_DEVICE_INFO.md")

    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--profile", default="screwdriver")
    ap.add_argument("--tool-length-m", type=float, default=0.32)
    ap.add_argument("--speed-percent", type=int, default=10)
    ap.add_argument("--settle-sec", type=float, default=1.8)
    ap.add_argument("--samples-per-pose", type=int, default=80)
    ap.add_argument("--move-timeout-sec", type=float, default=60.0)
    ap.add_argument("--max-force-rms-n", type=float, default=1.5)
    ap.add_argument("--max-torque-rms-nm", type=float, default=0.15)
    ap.add_argument("--params-file", default=default_params)
    ap.add_argument("--install-params-file", default=default_inst_params)
    ap.add_argument("--device-info-md", default=default_md)
    ap.add_argument("--plan-only", action="store_true")
    ap.add_argument("--yes", action="store_true")
    args = ap.parse_args()

    import rclpy
    from rclpy.node import Node
    from rm_ros_interfaces.msg import Movej
    from rm_screw_interfaces.msg import SyncedRobotState
    from rm_screw_interfaces.srv import SetToolProfile
    from std_msgs.msg import Bool

    f_bias, t_bias, ref_names = estimate_sensor_bias_from_yaml(args.params_file)
    print(f"[INFO] Loaded sensor zero-bias from {ref_names}:")
    print(f"       force_bias ={[round(v, 4) for v in f_bias]} N")
    print(f"       torque_bias={[round(v, 5) for v in t_bias]} N*m")

    rclpy.init()

    class SmallAngleCalibNode(Node):
        def __init__(self) -> None:
            super().__init__("gravity_calib_small_angle_node")
            self._lock = threading.Lock()
            self._latest_state: Optional[SyncedRobotState] = None
            self._move_event = threading.Event()
            self._move_ok: Optional[bool] = None
            self._collecting = False
            self._target_samples = 0
            self._quats: List[List[float]] = []
            self._forces: List[List[float]] = []
            self._torques: List[List[float]] = []

            self.pub_movej = self.create_publisher(Movej, "/rm_driver/movej_cmd", 10)
            self.create_subscription(Bool, "/rm_driver/movej_result", self._on_movej_res, 10)
            self.create_subscription(SyncedRobotState, "/synced_robot_state", self._on_state, 50)
            self.cli_profile = self.create_client(SetToolProfile, "/robot_state_aggregator/set_tool_profile")

        def _on_movej_res(self, msg: Bool) -> None:
            with self._lock:
                self._move_ok = bool(msg.data)
            self._move_event.set()

        def _on_state(self, msg: SyncedRobotState) -> None:
            with self._lock:
                self._latest_state = msg
                if self._collecting and len(self._forces) < self._target_samples:
                    if (
                        msg.end_effector_pose_valid
                        and msg.raw_six_force_valid
                        and len(msg.raw_six_force) == 6
                    ):
                        o = msg.end_effector_pose.orientation
                        self._quats.append([float(o.x), float(o.y), float(o.z), float(o.w)])
                        self._forces.append([float(v) for v in msg.raw_six_force[:3]])
                        self._torques.append([float(v) for v in msg.raw_six_force[3:6]])

        def wait_ready(self, timeout_s: float = 6.0) -> bool:
            dl = time.monotonic() + timeout_s
            while rclpy.ok() and time.monotonic() < dl:
                rclpy.spin_once(self, timeout_sec=0.05)
                with self._lock:
                    has_st = self._latest_state is not None
                if (
                    has_st
                    and self.pub_movej.get_subscription_count() > 0
                    and self.count_publishers("/rm_driver/movej_result") > 0
                ):
                    time.sleep(0.25)
                    self.get_logger().info(
                        f"DDS ready: state=True, movej_cmd_subs={self.pub_movej.get_subscription_count()}, "
                        f"movej_res_pubs={self.count_publishers('/rm_driver/movej_result')}"
                    )
                    return True
            return False

        def spin_sleep(self, sec: float) -> None:
            dl = time.monotonic() + sec
            while rclpy.ok() and time.monotonic() < dl:
                rclpy.spin_once(self, timeout_sec=0.05)

        def move_to(self, q_rad: List[float], speed: int, timeout_s: float) -> bool:
            with self._lock:
                st = self._latest_state
            if (
                st is not None
                and st.joint_positions_valid
                and len(st.joint_positions) == 6
                and all(math.isfinite(float(x)) for x in st.joint_positions)
            ):
                max_err = max(abs(float(st.joint_positions[i]) - float(q_rad[i])) for i in range(6))
                if max_err < 0.02:
                    self.get_logger().info(f"Already at pose (max_err={max_err:.4f} rad); skipping MoveJ")
                    return True
            self._move_event.clear()
            with self._lock:
                self._move_ok = None
            msg = Movej()
            msg.joint = [float(v) for v in q_rad]
            msg.speed = int(speed)
            msg.block = True
            msg.dof = 6
            msg.trajectory_connect = 0
            self.pub_movej.publish(msg)
            dl = time.monotonic() + timeout_s
            while rclpy.ok() and not self._move_event.is_set() and time.monotonic() < dl:
                rclpy.spin_once(self, timeout_sec=0.05)
            if not self._move_event.is_set():
                self.get_logger().error(f"MoveJ timed out after {timeout_s:.1f}s")
                return False
            with self._lock:
                move_ok = bool(self._move_ok)
            if not move_ok:
                self.get_logger().error("MoveJ returned failure (movej_result=false)")
                return False
            return True

        def collect(self, count: int, timeout_s: float = 10.0):
            with self._lock:
                self._quats.clear()
                self._forces.clear()
                self._torques.clear()
                self._target_samples = count
                self._collecting = True
            dl = time.monotonic() + timeout_s
            while rclpy.ok() and time.monotonic() < dl:
                rclpy.spin_once(self, timeout_sec=0.02)
                with self._lock:
                    got = len(self._forces)
                if got >= count:
                    break
            with self._lock:
                self._collecting = False
                if len(self._forces) < count:
                    self.get_logger().error(f"Only collected {len(self._forces)}/{count} samples")
                    return None
                qs = np.asarray(self._quats[:count], dtype=np.float64)
                fs = np.asarray(self._forces[:count], dtype=np.float64)
                ts = np.asarray(self._torques[:count], dtype=np.float64)
            return average_quaternions_xyzw(qs).tolist(), np.mean(fs, axis=0).tolist(), np.mean(ts, axis=0).tolist()

    node = SmallAngleCalibNode()
    rc = 0
    try:
        if not node.wait_ready(6.0):
            node.get_logger().error("DDS not ready (/synced_robot_state or /rm_driver/movej_* missing)")
            return 2

        with node._lock:
            st0 = node._latest_state
        if (
            st0 is None
            or not st0.joint_positions_valid
            or len(st0.joint_positions) != 6
            or not all(math.isfinite(float(x)) for x in st0.joint_positions)
        ):
            node.get_logger().error("Initial /synced_robot_state joint_positions invalid; aborting.")
            return 2
        anchor_deg = [math.degrees(float(x)) for x in st0.joint_positions]
        plan = build_small_angle_poses(anchor_deg, tool_length_m=args.tool_length_m)

        node.get_logger().info(
            f"Small-angle zero-roll plan for '{args.profile}' (J1-3 & J6 FROZEN, dJ6=0 deg): "
            f"poses={len(plan['poses_deg'])}, speed={args.speed_percent}%, "
            f"max_step={plan['max_step_deg']:.1f}deg, "
            f"flange_z>={plan['min_flange_z_m']*1000:.0f}mm, "
            f"tip_z=[{plan['min_tip_z_m']*1000:.0f},{plan['max_tip_z_m']*1000:.0f}]mm, "
            f"cond_known_bias=({plan['cond_force']:.1f},{plan['cond_torque']:.1f})"
        )
        for idx, qd in enumerate(plan["poses_deg"]):
            node.get_logger().info(
                f"  pose {idx+1}/{len(plan['poses_deg'])}: J(deg)={[round(x, 2) for x in qd]} "
                f"(dJ4={qd[3]-anchor_deg[3]:+.1f}, dJ5={qd[4]-anchor_deg[4]:+.1f}, dJ6={qd[5]-anchor_deg[5]:+.1f})"
            )

        if args.plan_only:
            node.get_logger().info("[plan_only] No motion executed.")
            return 0

        if not args.yes:
            ans = input(f"Confirm gentle small-angle calibration for '{args.profile}' (type YES): ").strip()
            if ans != "YES":
                node.get_logger().warn("Aborted by user.")
                return 1

        pose_quats, pose_forces, pose_torques = [], [], []
        for idx, qr in enumerate(plan["poses_rad"]):
            node.get_logger().info(f"Moving to pose {idx+1}/{len(plan['poses_rad'])}...")
            if not node.move_to(qr, args.speed_percent, args.move_timeout_sec):
                return 3
            node.spin_sleep(args.settle_sec)
            sampled = node.collect(args.samples_per_pose)
            if sampled is None:
                return 4
            qa, fa, ma = sampled
            pose_quats.append(qa)
            pose_forces.append(fa)
            pose_torques.append(ma)
            node.get_logger().info(
                f"Pose {idx+1} sampled: quat={[round(x, 5) for x in qa]}, "
                f"F={[round(x, 4) for x in fa]}, M={[round(x, 4) for x in ma]}"
            )

        res = solve_gravity_known_bias(
            pose_quats,
            pose_forces,
            pose_torques,
            force_bias=f_bias,
            torque_bias=t_bias,
            max_force_rms_n=args.max_force_rms_n,
            max_torque_rms_nm=args.max_torque_rms_nm,
            max_cond=500.0,
        )
        res_free = solve_gravity_parameters(
            pose_quats,
            pose_forces,
            pose_torques,
            max_force_rms_n=args.max_force_rms_n,
            max_torque_rms_nm=args.max_torque_rms_nm,
        )
        node.get_logger().info(f"[KNOWN-BIAS PRIMARY] {res.message}")
        node.get_logger().info(
            f"[KNOWN-BIAS DETAILS] gravity_base={[round(v, 4) for v in res.gravity_base]} N, "
            f"com_sensor={[round(v, 4) for v in res.com_sensor]} m"
        )
        node.get_logger().info(f"[FREE-12 DIAGNOSTIC] {res_free.message}")

        if not res.passed:
            node.get_logger().error("Calibration failed threshold check; YAML NOT updated.")
            return 5

        update_gravity_yaml(args.params_file, args.profile, res)
        node.get_logger().info(f"Updated src YAML: {args.params_file}")
        if args.install_params_file and os.path.isdir(os.path.dirname(args.install_params_file)):
            shutil.copy2(args.params_file, args.install_params_file)
            node.get_logger().info(f"Synced install YAML: {args.install_params_file}")

        if node.cli_profile.wait_for_service(timeout_sec=2.0):
            req = SetToolProfile.Request()
            req.tool_profile = args.profile
            req.reload_yaml = True
            fut = node.cli_profile.call_async(req)
            dl = time.monotonic() + 3.0
            while rclpy.ok() and not fut.done() and time.monotonic() < dl:
                rclpy.spin_once(node, timeout_sec=0.05)
            if fut.done() and fut.result() is not None:
                node.get_logger().info(f"Aggregator updated: {fut.result().message}")

        node.get_logger().info("Returning gently to pose 1...")
        node.move_to(plan["poses_rad"][0], args.speed_percent, args.move_timeout_sec)
        node.spin_sleep(1.0)
        live_comp = None
        with node._lock:
            st = node._latest_state
            if st is not None and st.gravity_comp_valid and len(st.compensated_six_force) == 6:
                live_comp = [round(float(v), 4) for v in st.compensated_six_force]
        node.get_logger().info(f"Post-calib live force_comp: {live_comp}")

        # Update Markdown device info log with clear small-angle method note
        if args.device_info_md:
            from rm_data_recorder.gravity_pose_planner import SafePosePlan
            safe_plan_meta = SafePosePlan(
                poses_deg=plan["poses_deg"],
                poses_rad=plan["poses_rad"],
                tool_length_m=args.tool_length_m,
                min_flange_z_m=plan["min_flange_z_m"],
                min_tip_z_m=plan["min_tip_z_m"],
                max_tip_z_m=plan["max_tip_z_m"],
                cond_force=res.condition_number_force,
                cond_torque=res.condition_number_torque,
            )
            update_device_info_gravity_md(
                args.device_info_md,
                args.profile,
                res,
                pose_plan=safe_plan_meta,
                post_force_comp=live_comp,
            )
            node.get_logger().info(f"Updated Markdown log: {args.device_info_md}")
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return rc


if __name__ == "__main__":
    sys.exit(main())
