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


def test_generate_safe_wrist_poses_multi_length():
    from rm_data_recorder.gravity_pose_planner import generate_safe_wrist_poses
    for tl in (0.08, 0.28, 0.32):
        plan = generate_safe_wrist_poses(tool_length_m=tl, min_flange_z_m=0.50, min_tip_z_m=0.40, max_tip_z_m=0.98)
        assert len(plan.poses_rad) == 8
        assert plan.min_flange_z_m >= 0.50
        assert plan.min_tip_z_m >= 0.40
        assert plan.max_tip_z_m <= 0.98
        assert plan.cond_force < 10.0
        assert plan.cond_torque < 25.0


def test_update_device_info_gravity_md_roundtrip(tmp_path):
    from rm_data_recorder.gravity_calibrator import CalibrationResult
    from rm_data_recorder.gravity_pose_planner import generate_safe_wrist_poses, update_device_info_gravity_md
    md = tmp_path / "HARDWARE_DEVICE_INFO.md"
    md.write_text("# Test\n\n## 5. 重力补偿标定记录\n\n### `suction_evs01` — old\nold body\n", encoding="utf-8")
    plan = generate_safe_wrist_poses(tool_length_m=0.28)
    res = CalibrationResult(
        force_bias=[1.0, 2.0, 3.0],
        gravity_base=[0.0, 0.0, -10.0],
        com_sensor=[0.0, 0.0, 0.08],
        torque_bias=[0.0, 0.0, 0.0],
        mass_kg=1.02,
        residual_force_rms=0.12,
        residual_torque_rms=0.01,
        condition_number_force=3.0,
        condition_number_torque=10.0,
        pose_count=8,
        passed=True,
        message="PASSED",
    )
    update_device_info_gravity_md(str(md), "suction_evs01", res, pose_plan=plan, post_force_comp=[0.1, -0.1, 0.0, 0.0, 0.0, 0.0])
    update_device_info_gravity_md(str(md), "empty_quicklink", res, pose_plan=plan)
    content = md.read_text(encoding="utf-8")
    assert "old body" not in content
    assert "`suction_evs01`" in content
    assert "`empty_quicklink`" in content
    assert "1.0200 kg" in content


def test_rs485_probe_decoders():
    import importlib.util
    from pathlib import Path
    probe_path = Path(__file__).resolve().parents[2] / "rm_tool_manager" / "scripts" / "rs485_probe.py"
    spec = importlib.util.spec_from_file_location("rs485_probe", str(probe_path))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    assert mod.decode_regs([0, 36, 1, 11, 0, 83, 0, 5], 4) == [36, 0x010B, 83, 5]
    assert mod.decode_regs([36, 0x010B, 83, 5], 4) == [36, 0x010B, 83, 5]
    assert mod.decode_coils([3], 2) == [1, 1]
    assert mod.decode_coils([1, 0], 2) == [1, 0]
    assert mod.parse_id_list("83,80-82") == [83, 80, 81, 82]


def test_gravity_subtract_profiles():
    import importlib.util
    from pathlib import Path

    p = Path(__file__).resolve().parent.parent / "scripts" / "gravity_subtract.py"
    spec = importlib.util.spec_from_file_location("gravity_subtract", str(p))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    g = mod.G_STANDARD
    base = {"calibrated": True, "estimated_mass_kg": 0.4, "gravity_base": [0, 0, -0.4 * g],
            "com_sensor": [0.0, 0.0, 0.03], "force_bias": [1, 2, 3], "torque_bias": [0.1, 0.2, 0.3]}
    tool_m, tool_c = 0.7, np.array([0.002, -0.001, 0.12])
    m_c = 0.4 + tool_m
    c_c = (0.4 * np.array([0, 0, 0.03]) + tool_m * tool_c) / m_c
    comb = {"calibrated": True, "estimated_mass_kg": m_c, "gravity_base": [0, 0, -m_c * g],
            "com_sensor": c_c.tolist(), "force_bias": [1.1, 2, 3], "torque_bias": [0.1, 0.2, 0.3]}
    r = mod.subtract_profiles(comb, base)
    assert abs(r["mass_kg"] - tool_m) < 1e-6
    assert np.allclose(r["com_sensor"], tool_c, atol=1e-6)
    assert np.allclose(r["gravity_base"], [0, 0, -tool_m * g], atol=1e-4)
    assert abs(r["force_bias_drift"][0] - 0.1) < 1e-6
    base_bad = dict(base, calibrated=False)
    try:
        mod.subtract_profiles(comb, base_bad)
        assert False, "should reject uncalibrated"
    except ValueError:
        pass


def test_known_bias_small_angle_recovery():
    import math
    from rm_data_recorder.gravity_calibrator import solve_gravity_known_bias
    from rm_data_recorder.gravity_pose_planner import fk_rm65_6fb, rot_to_quat_xyzw

    rng = np.random.default_rng(7)
    anchor = [0.37, 20.46, 21.23, 6.82, 81.94, -269.04]
    tilts = [(0, 0), (0, -18), (0, 8), (18, -6), (-18, -6), (15, -18), (-15, -18)]
    f0 = np.array([3.508, -6.095, 1.496])
    m0 = np.array([-0.1507, -0.0762, 0.1447])
    gb_true = np.array([0.0, 0.0, -2.1 * 9.80665])
    com_true = np.array([0.015, -0.025, 0.11])

    qs, fs, ms = [], [], []
    for d4, d5 in tilts:
        q = [anchor[0], anchor[1], anchor[2], anchor[3] + d4, anchor[4] + d5, anchor[5]]
        _, _, rot = fk_rm65_6fb([math.radians(x) for x in q], tcp_z_m=0.32)
        qs.append(rot_to_quat_xyzw(rot))
        fg = rot.T @ gb_true
        fs.append((f0 + fg + rng.normal(0.0, 0.12, 3)).tolist())
        ms.append((m0 + np.cross(com_true, fg) + rng.normal(0.0, 0.008, 3)).tolist())

    res = solve_gravity_known_bias(qs, fs, ms, force_bias=f0, torque_bias=m0)
    assert res.passed, res.message
    assert abs(res.mass_kg - 2.1) < 0.02, res.mass_kg
    assert np.allclose(res.com_sensor, com_true, atol=0.003), res.com_sensor
    assert res.condition_number_torque < 20.0, res.condition_number_torque


def test_update_device_info_gravity_md_inserts_inside_section_5(tmp_path):
    from rm_data_recorder.gravity_calibrator import CalibrationResult
    from rm_data_recorder.gravity_pose_planner import update_device_info_gravity_md

    md = tmp_path / "HARDWARE_DEVICE_INFO.md"
    md.write_text(
        "# Test\n\n"
        "## 5. 重力补偿标定记录\n\n"
        "### `suction_evs01` — existing\n"
        "Note mentioning inline ### `screwdriver` should not match\n\n"
        "<!-- SCREWDRIVER_ESP32 BEGIN -->\n"
        "## 6. 定制电动螺丝刀\n"
        "sec6 body\n",
        encoding="utf-8",
    )
    res = CalibrationResult(
        force_bias=[1.0, 2.0, 3.0],
        gravity_base=[0.0, 0.0, -20.0],
        com_sensor=[0.0, 0.0, 0.08],
        torque_bias=[0.0, 0.0, 0.0],
        mass_kg=2.04,
        residual_force_rms=0.20,
        residual_torque_rms=0.05,
        condition_number_force=4.0,
        condition_number_torque=12.0,
        pose_count=7,
        passed=True,
        message="PASSED",
    )
    update_device_info_gravity_md(str(md), "screwdriver", res)
    content = md.read_text(encoding="utf-8")
    idx_new = content.index("### `screwdriver` —")
    idx_marker = content.index("<!-- SCREWDRIVER_ESP32 BEGIN -->")
    idx_sec6 = content.index("## 6. 定制电动螺丝刀")
    assert idx_new < idx_marker < idx_sec6
    assert "Note mentioning inline ### `screwdriver` should not match" in content
