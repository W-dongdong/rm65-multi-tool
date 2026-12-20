"""Reusable safe high-altitude wrist pose planner & Markdown logger for RM65-6FB."""

from dataclasses import dataclass
from datetime import datetime, timezone
import math
import os
from pathlib import Path
import re
from typing import List, Optional, Sequence, Tuple

import numpy as np

from rm_data_recorder.gravity_calibrator import CalibrationResult, solve_gravity_parameters


def _t_rpy_xyz(xyz: Sequence[float], rpy: Sequence[float]) -> np.ndarray:
    x, y, z = xyz
    r, p, yw = rpy
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(yw), math.sin(yw)
    rot = np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=np.float64,
    )
    t = np.eye(4, dtype=np.float64)
    t[:3, :3] = rot
    t[:3, 3] = [x, y, z]
    return t


def _rz(angle_rad: float) -> np.ndarray:
    c, s = math.cos(angle_rad), math.sin(angle_rad)
    t = np.eye(4, dtype=np.float64)
    t[0, 0], t[0, 1] = c, -s
    t[1, 0], t[1, 1] = s, c
    return t


def rot_to_quat_xyzw(rot: np.ndarray) -> List[float]:
    """Convert 3x3 rotation matrix to normalized quaternion [x, y, z, w]."""
    tr = float(np.trace(rot))
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        q = [(rot[2, 1] - rot[1, 2]) / s, (rot[0, 2] - rot[2, 0]) / s, (rot[1, 0] - rot[0, 1]) / s, 0.25 * s]
    elif rot[0, 0] > rot[1, 1] and rot[0, 0] > rot[2, 2]:
        s = math.sqrt(1.0 + rot[0, 0] - rot[1, 1] - rot[2, 2]) * 2.0
        q = [0.25 * s, (rot[0, 1] + rot[1, 0]) / s, (rot[0, 2] + rot[2, 0]) / s, (rot[2, 1] - rot[1, 2]) / s]
    elif rot[1, 1] > rot[2, 2]:
        s = math.sqrt(1.0 + rot[1, 1] - rot[0, 0] - rot[2, 2]) * 2.0
        q = [(rot[0, 1] + rot[1, 0]) / s, 0.25 * s, (rot[1, 2] + rot[2, 1]) / s, (rot[0, 2] - rot[2, 0]) / s]
    else:
        s = math.sqrt(1.0 + rot[2, 2] - rot[0, 0] - rot[1, 1]) * 2.0
        q = [(rot[0, 2] + rot[2, 0]) / s, (rot[1, 2] + rot[2, 1]) / s, 0.25 * s, (rot[1, 0] - rot[0, 1]) / s]
    arr = np.asarray(q, dtype=np.float64)
    arr /= np.linalg.norm(arr)
    return arr.tolist()


def fk_rm65_6fb(q_rad: Sequence[float], tcp_z_m: float = 0.28) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Compute RM65-6FB FK matching rm_65_6fb.urdf (returns flange_xyz, tip_xyz, R_3x3)."""
    joints = (
        ((0.0, 0.0, 0.2405), (0.0, 0.0, 0.0)),
        ((0.0, 0.0, 0.0), (1.5708, -1.5708, 0.0)),
        ((0.256, 0.0, 0.0), (0.0, 0.0, 1.5708)),
        ((0.0, -0.21, 0.0), (1.5708, 0.0, 0.0)),
        ((0.0, 0.0, 0.0), (-1.5708, 0.0, 0.0)),
        ((0.0, -0.161, 0.0), (1.5708, 0.0, 0.0)),
    )
    t = np.eye(4, dtype=np.float64)
    for (xyz, rpy), qi in zip(joints, q_rad):
        t = t @ _t_rpy_xyz(xyz, rpy) @ _rz(float(qi))
    p_flange = t[:3, 3].copy()
    p_tip = (t @ np.array([0.0, 0.0, float(tcp_z_m), 1.0], dtype=np.float64))[:3].copy()
    return p_flange, p_tip, t[:3, :3].copy()


@dataclass
class SafePosePlan:
    poses_deg: List[List[float]]
    poses_rad: List[List[float]]
    tool_length_m: float
    min_flange_z_m: float
    min_tip_z_m: float
    max_tip_z_m: float
    cond_force: float
    cond_torque: float


def generate_safe_wrist_poses(
    anchor_j123_deg: Sequence[float] = (0.0, 17.0, 10.0),
    tool_length_m: float = 0.28,
    min_flange_z_m: float = 0.50,
    min_tip_z_m: float = 0.40,
    max_tip_z_m: float = 0.98,
    interp_steps: int = 20,
) -> SafePosePlan:
    """Generate and FK-verify 8 safe high-altitude wrist-only gravity calibration poses."""
    j1, j2, j3 = float(anchor_j123_deg[0]), float(anchor_j123_deg[1]), float(anchor_j123_deg[2])
    # Try progressively gentler upper pitch if a long tool exceeds max_tip_z_m
    candidates = [
        (25.0, 35.0, 45.0, 85.0),
        (30.0, 40.0, 50.0, 85.0),
        (35.0, 45.0, 55.0, 85.0),
        (40.0, 50.0, 60.0, 80.0),
        (45.0, 55.0, 65.0, 75.0),
    ]
    last_err = ""
    for j5_hi, j5_mid, j5_roll, j5_low in candidates:
        poses_deg = [
            [j1, j2, j3, 0.0, j5_low, 0.0],
            [j1, j2, j3, 0.0, j5_mid, 0.0],
            [j1, j2, j3, 0.0, j5_hi, 0.0],
            [j1, j2, j3, 0.0, j5_mid, 180.0],
            [j1, j2, j3, 90.0, j5_roll, 0.0],
            [j1, j2, j3, -90.0, j5_roll, 0.0],
            [j1, j2, j3, 60.0, j5_low, 90.0],
            [j1, j2, j3, -60.0, j5_low, -90.0],
        ]
        poses_rad = [[round(math.radians(v), 6) for v in row] for row in poses_deg]

        min_fz = float("inf")
        min_tz = float("inf")
        max_tz = float("-inf")
        quats = []
        fs = []
        ms = []
        g_b = np.array([0.0, 0.0, -9.80665 * 0.8], dtype=np.float64)
        com = np.array([0.0, 0.0, max(0.03, tool_length_m * 0.35)], dtype=np.float64)
        for q in poses_rad:
            pf, pt, rot = fk_rm65_6fb(q, tcp_z_m=tool_length_m)
            min_fz = min(min_fz, float(pf[2]))
            min_tz = min(min_tz, float(pt[2]))
            max_tz = max(max_tz, float(pt[2]))
            quats.append(rot_to_quat_xyzw(rot))
            fg = rot.T @ g_b
            fs.append(fg.tolist())
            ms.append(np.cross(com, fg).tolist())

        # Check interpolated midpoints between consecutive poses
        for i in range(len(poses_rad) - 1):
            q0 = np.asarray(poses_rad[i], dtype=np.float64)
            q1 = np.asarray(poses_rad[i + 1], dtype=np.float64)
            for a in np.linspace(0.0, 1.0, max(2, interp_steps + 1)):
                pf, pt, _ = fk_rm65_6fb((1.0 - a) * q0 + a * q1, tcp_z_m=tool_length_m)
                min_fz = min(min_fz, float(pf[2]))
                min_tz = min(min_tz, float(pt[2]))
                max_tz = max(max_tz, float(pt[2]))

        if min_fz < min_flange_z_m or min_tz < min_tip_z_m or max_tz > max_tip_z_m:
            last_err = (
                f"bounds violated: flange_z>={min_fz:.3f} (req {min_flange_z_m}), "
                f"tip_z=[{min_tz:.3f}, {max_tz:.3f}] (req [{min_tip_z_m}, {max_tip_z_m}])"
            )
            continue

        syn = solve_gravity_parameters(quats, fs, ms)
        if not syn.passed or syn.condition_number_force >= 10.0 or syn.condition_number_torque >= 25.0:
            last_err = f"conditioning failed: cond=({syn.condition_number_force:.1f}, {syn.condition_number_torque:.1f})"
            continue

        return SafePosePlan(
            poses_deg=poses_deg,
            poses_rad=poses_rad,
            tool_length_m=float(tool_length_m),
            min_flange_z_m=min_fz,
            min_tip_z_m=min_tz,
            max_tip_z_m=max_tz,
            cond_force=float(syn.condition_number_force),
            cond_torque=float(syn.condition_number_torque),
        )

    raise ValueError(f"Could not generate safe wrist poses for tool_length_m={tool_length_m}: {last_err}")


def update_device_info_gravity_md(
    md_path: str,
    tool_profile: str,
    result: CalibrationResult,
    pose_plan: Optional[SafePosePlan] = None,
    post_force_comp: Optional[Sequence[float]] = None,
) -> None:
    """Atomically insert or replace a tool profile subsection under Section 5 of HARDWARE_DEVICE_INFO.md."""
    p = Path(os.path.expanduser(md_path))
    if not p.exists():
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text("# 机械臂与末端设备实测信息记录 (`HARDWARE_DEVICE_INFO.md`)\n\n## 5. 重力补偿标定记录\n\n", encoding="utf-8")

    text = p.read_text(encoding="utf-8")
    if "## 5. 重力补偿标定记录" not in text:
        text = text.rstrip() + "\n\n---\n\n## 5. 重力补偿标定记录\n\n"

    ts = datetime.now(timezone.utc).astimezone().isoformat(timespec="seconds")
    status_label = "**已标定通过**" if result.passed else "**未通过阈值**"
    lines = [
        f"### `{tool_profile}` — {status_label}",
        f"- **标定时间**：`{ts}`",
        f"- **姿态数**：`{result.pose_count}`",
    ]
    if pose_plan is not None:
        lines.append(
            f"- **安全高度校验**（估算工具长 `{pose_plan.tool_length_m * 1000:.0f} mm`）："
            f"法兰最低 `Z ≥ {pose_plan.min_flange_z_m * 1000:.0f} mm`，"
            f"尖端 `Z ∈ [{pose_plan.min_tip_z_m * 1000:.0f}, {pose_plan.max_tip_z_m * 1000:.0f}] mm`"
        )
    lines += [
        "",
        "| 指标 | 实测值 |",
        "| :--- | :--- |",
        f"| 估算质量 (`estimated_mass_kg`) | **`{result.mass_kg:.4f} kg`** |",
        f"| 基座系重力 (`gravity_base`, N) | `{[round(v, 4) for v in result.gravity_base]}` |",
        f"| 传感器系质心 (`com_sensor`, m) | `{[round(v, 4) for v in result.com_sensor]}` |",
        f"| 力零偏 (`force_bias`, N) | `{[round(v, 4) for v in result.force_bias]}` |",
        f"| 力矩零偏 (`torque_bias`, N·m) | `{[round(v, 4) for v in result.torque_bias]}` |",
        f"| 残余力 RMS (`residual_force_rms`) | **`{result.residual_force_rms:.4f} N`** |",
        f"| 残余力矩 RMS (`residual_torque_rms`) | **`{result.residual_torque_rms:.5f} N·m`** |",
        f"| 姿态条件数 (`cond`) | `({result.condition_number_force:.1f}, {result.condition_number_torque:.1f})` |",
    ]
    if post_force_comp is not None and len(post_force_comp) == 6:
        lines.append(
            f"- **标定后实时净力 (`force_comp`)**：`{[round(float(v), 4) for v in post_force_comp]}`"
        )
    block = "\n".join(lines) + "\n\n"

    pat = re.compile(
        rf"^###[^\n]*`{re.escape(tool_profile)}`[\s\S]*?(?=^### |^## |\Z)",
        re.MULTILINE,
    )
    if pat.search(text):
        text = pat.sub(block, text, count=1)
    else:
        sec5 = re.search(r"^## 5\. 重力补偿标定记录[^\n]*\n", text, re.MULTILINE)
        if sec5:
            next_h2 = re.search(r"^## ", text[sec5.end():], re.MULTILINE)
            if next_h2:
                insert_at = sec5.end() + next_h2.start()
                before_raw = text[:insert_at].rstrip()
                marker_m = re.search(r"\n<!--\s*[A-Z0-9_]+\s+BEGIN\s*-->\s*$", before_raw)
                if marker_m:
                    insert_at = marker_m.start() + 1
                    before = text[:insert_at].rstrip()
                    after = text[insert_at:].lstrip("\n")
                else:
                    before = before_raw
                    after = text[insert_at:].lstrip("\n")
                text = f"{before}\n\n{block}{after}"
            else:
                text = text.rstrip() + "\n\n" + block
        else:
            text = text.rstrip() + "\n\n" + block

    tmp = p.with_suffix(".md.tmp")
    tmp.write_text(text, encoding="utf-8")
    os.replace(tmp, p)
