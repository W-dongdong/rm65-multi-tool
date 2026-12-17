import os
import tempfile

import numpy as np
import pytest
import yaml

from rm_data_recorder.gravity_calibrator import (
    quat_xyzw_to_rot_matrix,
    solve_gravity_parameters,
    update_gravity_yaml,
)


def _axis_angle_to_quat_xyzw(axis, angle_rad):
    axis = np.asarray(axis, dtype=np.float64)
    axis = axis / np.linalg.norm(axis)
    s = np.sin(angle_rad / 2.0)
    c = np.cos(angle_rad / 2.0)
    return [float(axis[0] * s), float(axis[1] * s), float(axis[2] * s), float(c)]


def _synthetic_poses():
    return [
        [0.0, 0.0, 0.0, 1.0],
        _axis_angle_to_quat_xyzw([1, 0, 0], 0.9),
        _axis_angle_to_quat_xyzw([0, 1, 0], 1.1),
        _axis_angle_to_quat_xyzw([1, 1, 0.3], 1.7),
        _axis_angle_to_quat_xyzw([-0.5, 1.0, 0.2], 2.1),
        _axis_angle_to_quat_xyzw([0.2, -0.7, 1.0], 2.5),
        _axis_angle_to_quat_xyzw([1.0, 0.0, 0.0], 3.0),
        _axis_angle_to_quat_xyzw([0.0, 1.0, 0.5], -1.2),
    ]


def test_noiseless_recovery():
    f0_true = np.array([2.4, -1.3, 4.1])
    g_b_true = np.array([0.12, -0.05, -14.71])  # ~1.5 kg
    com_true = np.array([0.015, -0.025, 0.095])
    m0_true = np.array([-0.08, 0.11, -0.03])

    quats = _synthetic_poses()
    forces = []
    torques = []
    for q in quats:
        r_bs = quat_xyzw_to_rot_matrix(q)
        f_g = r_bs.T @ g_b_true
        forces.append((f0_true + f_g).tolist())
        torques.append((m0_true + np.cross(com_true, f_g)).tolist())

    res = solve_gravity_parameters(quats, forces, torques)
    assert res.passed
    assert np.allclose(res.force_bias, f0_true, atol=1e-6)
    assert np.allclose(res.gravity_base, g_b_true, atol=1e-6)
    assert np.allclose(res.com_sensor, com_true, atol=1e-6)
    assert np.allclose(res.torque_bias, m0_true, atol=1e-6)
    assert res.residual_force_rms < 1e-6
    assert res.residual_torque_rms < 1e-6


def test_noisy_recovery_within_threshold():
    rng = np.random.default_rng(42)
    f0_true = np.array([1.0, -0.5, 2.0])
    g_b_true = np.array([0.0, 0.0, -9.80665])
    com_true = np.array([0.0, 0.01, 0.07])
    m0_true = np.array([0.02, -0.03, 0.01])

    quats = _synthetic_poses()
    forces = []
    torques = []
    for q in quats:
        r_bs = quat_xyzw_to_rot_matrix(q)
        f_g = r_bs.T @ g_b_true
        forces.append((f0_true + f_g + rng.normal(0.0, 0.03, size=3)).tolist())
        torques.append((m0_true + np.cross(com_true, f_g) + rng.normal(0.0, 0.002, size=3)).tolist())

    res = solve_gravity_parameters(quats, forces, torques)
    assert res.passed
    assert np.allclose(res.gravity_base, g_b_true, atol=0.1)
    assert np.allclose(res.com_sensor, com_true, atol=0.01)


def test_ill_conditioned_identical_poses_rejected():
    quats = [[0.0, 0.0, 0.0, 1.0]] * 6
    forces = [[0.0, 0.0, -9.8]] * 6
    torques = [[0.0, 0.0, 0.0]] * 6
    res = solve_gravity_parameters(quats, forces, torques)
    assert not res.passed


def test_yaml_atomic_round_trip():
    quats = _synthetic_poses()
    f0_true = np.array([0.5, 0.5, 0.5])
    g_b_true = np.array([0.0, 0.0, -9.80665])
    com_true = np.array([0.0, 0.0, 0.05])
    m0_true = np.array([0.01, 0.02, 0.03])

    forces, torques = [], []
    for q in quats:
        f_g = quat_xyzw_to_rot_matrix(q).T @ g_b_true
        forces.append((f0_true + f_g).tolist())
        torques.append((m0_true + np.cross(com_true, f_g)).tolist())

    res = solve_gravity_parameters(quats, forces, torques)
    assert res.passed

    with tempfile.TemporaryDirectory() as tmpdir:
        yaml_path = os.path.join(tmpdir, "gravity.yaml")
        with open(yaml_path, "w", encoding="utf-8") as f:
            yaml.safe_dump({"profiles": {"empty_quicklink": {"calibrated": False}}}, f)

        update_gravity_yaml(yaml_path, "screwdriver", res, calibrated_at="2026-12-08T00:00:00+08:00")
        loaded = yaml.safe_load(open(yaml_path, "r", encoding="utf-8"))
        assert loaded["profiles"]["empty_quicklink"]["calibrated"] is False
        assert loaded["profiles"]["screwdriver"]["calibrated"] is True
        assert np.allclose(loaded["profiles"]["screwdriver"]["gravity_base"], g_b_true, atol=1e-5)
