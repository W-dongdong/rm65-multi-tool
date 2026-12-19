from dataclasses import dataclass
from datetime import datetime, timezone
import os
import tempfile
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

import numpy as np
import yaml

G_STANDARD = 9.80665


@dataclass
class CalibrationResult:
    force_bias: List[float]
    gravity_base: List[float]
    com_sensor: List[float]
    torque_bias: List[float]
    mass_kg: float
    residual_force_rms: float
    residual_torque_rms: float
    condition_number_force: float
    condition_number_torque: float
    pose_count: int
    passed: bool
    message: str


def quat_xyzw_to_rot_matrix(quat_xyzw: Sequence[float]) -> np.ndarray:
    x, y, z, w = [float(v) for v in quat_xyzw]
    norm = np.sqrt(x * x + y * y + z * z + w * w)
    if not np.isfinite(norm) or norm < 1e-9:
        raise ValueError("Invalid quaternion norm")
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def average_quaternions_xyzw(quats_xyzw: np.ndarray) -> np.ndarray:
    """Markley eigenvector method for quaternion averaging on S^3."""
    if quats_xyzw.ndim != 2 or quats_xyzw.shape[1] != 4 or quats_xyzw.shape[0] == 0:
        raise ValueError("Expected non-empty Nx4 quaternion array")
    norms = np.linalg.norm(quats_xyzw, axis=1, keepdims=True)
    if np.any(norms < 1e-9) or not np.all(np.isfinite(norms)):
        raise ValueError("Quaternion array contains invalid values")
    q_norm = quats_xyzw / norms
    acc = q_norm.T @ q_norm
    eigvals, eigvecs = np.linalg.eigh(acc)
    avg = eigvecs[:, np.argmax(eigvals)]
    if avg[3] < 0.0:
        avg = -avg
    return avg / np.linalg.norm(avg)


def skew(v: Sequence[float]) -> np.ndarray:
    vx, vy, vz = float(v[0]), float(v[1]), float(v[2])
    return np.array(
        [
            [0.0, -vz, vy],
            [vz, 0.0, -vx],
            [-vy, vx, 0.0],
        ],
        dtype=np.float64,
    )


def solve_gravity_parameters(
    quaternions_xyzw: Sequence[Sequence[float]],
    forces_raw: Sequence[Sequence[float]],
    torques_raw: Sequence[Sequence[float]],
    max_force_rms_n: float = 0.5,
    max_torque_rms_nm: float = 0.05,
    min_pose_count: int = 4,
    max_cond: float = 1e4,
) -> CalibrationResult:
    """Two-step Linear Least Squares identification for arbitrary-pose 6-axis gravity comp."""
    n = len(quaternions_xyzw)
    if n != len(forces_raw) or n != len(torques_raw):
        raise ValueError("Input sequence lengths must match")
    if n < min_pose_count:
        raise ValueError(f"Need at least {min_pose_count} poses, got {n}")

    a_force_blocks = []
    b_force_blocks = []
    rot_matrices: List[np.ndarray] = []

    for i in range(n):
        r_bs = quat_xyzw_to_rot_matrix(quaternions_xyzw[i])
        rot_matrices.append(r_bs)
        a_force_blocks.append(np.hstack([np.eye(3, dtype=np.float64), r_bs.T]))
        b_force_blocks.append(np.asarray(forces_raw[i], dtype=np.float64).reshape(3))

    a_force = np.vstack(a_force_blocks)
    b_force = np.concatenate(b_force_blocks)
    cond_force = float(np.linalg.cond(a_force))
    if not np.isfinite(cond_force) or cond_force > max_cond:
        return CalibrationResult(
            force_bias=[0.0, 0.0, 0.0],
            gravity_base=[0.0, 0.0, 0.0],
            com_sensor=[0.0, 0.0, 0.0],
            torque_bias=[0.0, 0.0, 0.0],
            mass_kg=0.0,
            residual_force_rms=float("inf"),
            residual_torque_rms=float("inf"),
            condition_number_force=cond_force,
            condition_number_torque=float("inf"),
            pose_count=n,
            passed=False,
            message=f"Ill-conditioned pose set (cond_force={cond_force:.2f} > {max_cond:.1f}); "
            "add larger wrist orientation diversity.",
        )

    x_force, _, _, _ = np.linalg.lstsq(a_force, b_force, rcond=None)
    f0 = x_force[:3]
    g_b = x_force[3:6]
    force_res = (a_force @ x_force - b_force).reshape(n, 3)
    force_rms = float(np.sqrt(np.mean(np.sum(force_res**2, axis=1))))
    mass_kg = float(np.linalg.norm(g_b) / G_STANDARD)

    a_torque_blocks = []
    b_torque_blocks = []
    for i in range(n):
        f_g = rot_matrices[i].T @ g_b
        a_torque_blocks.append(np.hstack([np.eye(3, dtype=np.float64), -skew(f_g)]))
        b_torque_blocks.append(np.asarray(torques_raw[i], dtype=np.float64).reshape(3))

    a_torque = np.vstack(a_torque_blocks)
    b_torque = np.concatenate(b_torque_blocks)
    cond_torque = float(np.linalg.cond(a_torque))
    if not np.isfinite(cond_torque) or cond_torque > max_cond:
        return CalibrationResult(
            force_bias=[float(v) for v in f0],
            gravity_base=[float(v) for v in g_b],
            com_sensor=[0.0, 0.0, 0.0],
            torque_bias=[0.0, 0.0, 0.0],
            mass_kg=mass_kg,
            residual_force_rms=force_rms,
            residual_torque_rms=float("inf"),
            condition_number_force=cond_force,
            condition_number_torque=cond_torque,
            pose_count=n,
            passed=False,
            message=f"Ill-conditioned torque identification (cond_torque={cond_torque:.2f}); "
            "payload gravity may be near zero or poses lack pitch/roll diversity.",
        )

    x_torque, _, _, _ = np.linalg.lstsq(a_torque, b_torque, rcond=None)
    m0 = x_torque[:3]
    com = x_torque[3:6]
    torque_res = (a_torque @ x_torque - b_torque).reshape(n, 3)
    torque_rms = float(np.sqrt(np.mean(np.sum(torque_res**2, axis=1))))

    passed = (force_rms <= max_force_rms_n) and (torque_rms <= max_torque_rms_nm)
    status_note = "PASSED" if passed else "FAILED_THRESHOLD"
    msg = (
        f"{status_note}: poses={n}, mass={mass_kg:.4f}kg, "
        f"force_rms={force_rms:.4f} (limit {max_force_rms_n:.4f}), "
        f"torque_rms={torque_rms:.5f} (limit {max_torque_rms_nm:.5f}), "
        f"cond=({cond_force:.1f}, {cond_torque:.1f})"
    )
    return CalibrationResult(
        force_bias=[float(v) for v in f0],
        gravity_base=[float(v) for v in g_b],
        com_sensor=[float(v) for v in com],
        torque_bias=[float(v) for v in m0],
        mass_kg=mass_kg,
        residual_force_rms=force_rms,
        residual_torque_rms=torque_rms,
        condition_number_force=cond_force,
        condition_number_torque=cond_torque,
        pose_count=n,
        passed=passed,
        message=msg,
    )


def update_gravity_yaml(
    yaml_path: str,
    tool_profile: str,
    result: CalibrationResult,
    calibrated_at: Optional[str] = None,
) -> None:
    """Atomically update a single tool profile in gravity_comp_params.yaml."""
    if os.path.exists(yaml_path):
        with open(yaml_path, "r", encoding="utf-8") as f:
            data = yaml.safe_load(f) or {}
    else:
        data = {}

    if not isinstance(data, dict):
        raise ValueError(f"Invalid YAML root in {yaml_path}")
    profiles = data.setdefault("profiles", {})
    if not isinstance(profiles, dict):
        raise ValueError(f"Invalid 'profiles' map in {yaml_path}")

    timestamp_str = calibrated_at or datetime.now(timezone.utc).astimezone().isoformat(timespec="seconds")
    profiles[tool_profile] = {
        "calibrated": bool(result.passed),
        "force_bias": [round(v, 8) for v in result.force_bias],
        "gravity_base": [round(v, 8) for v in result.gravity_base],
        "com_sensor": [round(v, 8) for v in result.com_sensor],
        "torque_bias": [round(v, 8) for v in result.torque_bias],
        "estimated_mass_kg": round(result.mass_kg, 6),
        "residual_force_rms": round(result.residual_force_rms, 6),
        "residual_torque_rms": round(result.residual_torque_rms, 6),
        "calibrated_at": timestamp_str,
    }

    target_dir = os.path.dirname(os.path.abspath(yaml_path))
    os.makedirs(target_dir, exist_ok=True)
    fd, tmp_path = tempfile.mkstemp(prefix=".grav_", suffix=".yaml", dir=target_dir)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as tmp_file:
            yaml.safe_dump(data, tmp_file, sort_keys=False, allow_unicode=True)
        os.replace(tmp_path, yaml_path)
    finally:
        if os.path.exists(tmp_path):
            os.remove(tmp_path)


def estimate_sensor_bias_from_yaml(
    yaml_path: str,
    ref_profiles: Sequence[str] = ("empty_quicklink", "suction_evs01", "gripper_90d"),
) -> Tuple[List[float], List[float], List[str]]:
    """Average verified sensor zero-bias (force_bias, torque_bias) across calibrated profiles."""
    with open(yaml_path, "r", encoding="utf-8") as f:
        profiles = (yaml.safe_load(f) or {}).get("profiles", {})
    f_list, t_list, used = [], [], []
    for name in ref_profiles:
        p = profiles.get(name, {})
        if isinstance(p, dict) and p.get("calibrated", False):
            fb = p.get("force_bias")
            tb = p.get("torque_bias")
            if isinstance(fb, list) and len(fb) == 3 and isinstance(tb, list) and len(tb) == 3:
                f_list.append([float(v) for v in fb])
                t_list.append([float(v) for v in tb])
                used.append(name)
    if not used:
        raise ValueError(f"No calibrated reference profiles found in {yaml_path} among {ref_profiles}")
    return (
        np.mean(np.asarray(f_list, dtype=np.float64), axis=0).tolist(),
        np.mean(np.asarray(t_list, dtype=np.float64), axis=0).tolist(),
        used,
    )


def solve_gravity_known_bias(
    quaternions_xyzw: Sequence[Sequence[float]],
    forces_raw: Sequence[Sequence[float]],
    torques_raw: Sequence[Sequence[float]],
    force_bias: Sequence[float],
    torque_bias: Sequence[float],
    max_force_rms_n: float = 1.5,
    max_torque_rms_nm: float = 0.15,
    min_pose_count: int = 4,
    max_cond: float = 500.0,
) -> CalibrationResult:
    """Small-angle gravity + CoM identification using known sensor zero-bias (f0, m0).

    Avoids large tool-head rotation (keeps delta J6 = 0 deg) while keeping conditioning low:
      g_b = mean(R_i @ (F_i - f0))
      com = lstsq(-skew(R_i^T g_b), M_i - m0)
    """
    n = len(quaternions_xyzw)
    if n != len(forces_raw) or n != len(torques_raw):
        raise ValueError("Input sequence lengths must match")
    if n < min_pose_count:
        raise ValueError(f"Need at least {min_pose_count} poses, got {n}")

    f0 = np.asarray(force_bias, dtype=np.float64).reshape(3)
    m0 = np.asarray(torque_bias, dtype=np.float64).reshape(3)
    rot_matrices = [quat_xyzw_to_rot_matrix(q) for q in quaternions_xyzw]

    g_samples = [
        rot_matrices[i] @ (np.asarray(forces_raw[i], dtype=np.float64).reshape(3) - f0)
        for i in range(n)
    ]
    g_b = np.mean(np.vstack(g_samples), axis=0)
    mass_kg = float(np.linalg.norm(g_b) / G_STANDARD)
    f_res = np.vstack([
        (f0 + rot_matrices[i].T @ g_b) - np.asarray(forces_raw[i], dtype=np.float64).reshape(3)
        for i in range(n)
    ])
    force_rms = float(np.sqrt(np.mean(np.sum(f_res ** 2, axis=1))))

    a_torque = np.vstack([-skew(rot_matrices[i].T @ g_b) for i in range(n)])
    b_torque = np.concatenate([
        np.asarray(torques_raw[i], dtype=np.float64).reshape(3) - m0 for i in range(n)
    ])
    cond_torque = float(np.linalg.cond(a_torque))
    if not np.isfinite(cond_torque) or cond_torque > max_cond:
        return CalibrationResult(
            force_bias=[float(v) for v in f0],
            gravity_base=[float(v) for v in g_b],
            com_sensor=[0.0, 0.0, 0.0],
            torque_bias=[float(v) for v in m0],
            mass_kg=mass_kg,
            residual_force_rms=force_rms,
            residual_torque_rms=float("inf"),
            condition_number_force=1.0,
            condition_number_torque=cond_torque,
            pose_count=n,
            passed=False,
            message=f"Ill-conditioned known-bias torque solve (cond_torque={cond_torque:.2f} > {max_cond:.1f})",
        )

    com, _, _, _ = np.linalg.lstsq(a_torque, b_torque, rcond=None)
    t_res = (a_torque @ com - b_torque).reshape(n, 3)
    torque_rms = float(np.sqrt(np.mean(np.sum(t_res ** 2, axis=1))))
    passed = (force_rms <= max_force_rms_n) and (torque_rms <= max_torque_rms_nm)
    status = "PASSED" if passed else "FAILED_THRESHOLD"
    msg = (
        f"{status} (known-bias small-angle): poses={n}, mass={mass_kg:.4f}kg, "
        f"force_rms={force_rms:.4f} (limit {max_force_rms_n:.4f}), "
        f"torque_rms={torque_rms:.5f} (limit {max_torque_rms_nm:.5f}), "
        f"cond=(1.0, {cond_torque:.1f})"
    )
    return CalibrationResult(
        force_bias=[float(v) for v in f0],
        gravity_base=[float(v) for v in g_b],
        com_sensor=[float(v) for v in com],
        torque_bias=[float(v) for v in m0],
        mass_kg=mass_kg,
        residual_force_rms=force_rms,
        residual_torque_rms=torque_rms,
        condition_number_force=1.0,
        condition_number_torque=cond_torque,
        pose_count=n,
        passed=passed,
        message=msg,
    )
