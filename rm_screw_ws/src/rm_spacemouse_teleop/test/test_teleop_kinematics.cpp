#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <string>

#include <ament_index_cpp/get_package_share_directory.hpp>

#include "rm_spacemouse_teleop/teleop_kinematics.hpp"

namespace rm_spacemouse_teleop
{
namespace
{

std::string get_rm65_urdf()
{
  return ament_index_cpp::get_package_share_directory("rm_description") + "/urdf/rm_65_6fb.urdf";
}

double rotation_error_deg(const Eigen::Quaterniond & q1, const Eigen::Quaterniond & q2)
{
  const Eigen::Matrix3d dR = q1.normalized().toRotationMatrix() * q2.normalized().toRotationMatrix().transpose();
  const Eigen::AngleAxisd aa(dR);
  return std::abs(aa.angle()) * 180.0 / M_PI;
}

TEST(TeleopKinematicsTest, PureXPushToLimitNeverDriftsYOrZ)
{
  KinematicsConfig cfg;
  cfg.control_frame = "base";
  cfg.min_z_m = -0.5;
  TeleopKinematics kin(cfg);
  std::string err;
  ASSERT_TRUE(kin.load_urdf_file(get_rm65_urdf(), err)) << err;

  Eigen::Matrix<double, 6, 1> q;
  q << 0.0, 0.3, 1.2, 0.0, 1.64, 0.0;

  Eigen::Vector3d p0;
  Eigen::Matrix3d R0;
  ASSERT_TRUE(kin.compute_fk(q, p0, R0));
  const Eigen::Quaterniond quat0(R0);

  Eigen::Matrix<double, 6, 1> twist;
  twist << 0.10, 0.0, 0.0, 0.0, 0.0, 0.0;  // pure +X at 100 mm/s

  double max_y_drift_mm = 0.0;
  double max_z_drift_mm = 0.0;
  double max_rot_err_deg = 0.0;
  double min_sigma = 1e9;
  int first_limit_tick = -1;
  std::string stop_reason = "none";
  Eigen::Vector3d p_at_limit = p0;
  double post_limit_motion_mm = 0.0;

  const double dt = 0.02;
  for (int tick = 0; tick < 800; ++tick) {
    StepDiagnostics diag = kin.compute_movej_step(q, twist, dt);
    q = diag.q_next;

    const double dy_mm = std::abs(diag.p_next.y() - p0.y()) * 1000.0;
    const double dz_mm = std::abs(diag.p_next.z() - p0.z()) * 1000.0;
    const double rerr = rotation_error_deg(diag.quat_next, quat0);
    max_y_drift_mm = std::max(max_y_drift_mm, dy_mm);
    max_z_drift_mm = std::max(max_z_drift_mm, dz_mm);
    max_rot_err_deg = std::max(max_rot_err_deg, rerr);
    min_sigma = std::min(min_sigma, diag.sigma_min);

    if (first_limit_tick < 0 && (diag.joint_limit_hit || diag.singularity_hit)) {
      first_limit_tick = tick;
      stop_reason = diag.singularity_hit ? "singularity" : ("joint_" + std::to_string(diag.limiting_joint + 1) + "_limit");
      p_at_limit = diag.p_next;
    } else if (first_limit_tick >= 0 && tick > first_limit_tick + 2) {
      post_limit_motion_mm = std::max(
        post_limit_motion_mm, (diag.p_next - p_at_limit).norm() * 1000.0);
    }
  }

  Eigen::Vector3d p_end;
  Eigen::Matrix3d R_end;
  ASSERT_TRUE(kin.compute_fk(q, p_end, R_end));
  const double dx_total_mm = (p_end.x() - p0.x()) * 1000.0;

  std::cout << std::fixed << std::setprecision(4)
            << "[TELEMETRY Pure+X] dx_total_mm=" << dx_total_mm
            << ", max_y_drift_mm=" << max_y_drift_mm
            << ", max_z_drift_mm=" << max_z_drift_mm
            << ", max_rot_err_deg=" << max_rot_err_deg
            << ", min_sigma=" << min_sigma
            << ", first_limit_tick=" << first_limit_tick
            << ", stop_reason=" << stop_reason
            << ", post_limit_motion_mm=" << post_limit_motion_mm << std::endl;

  // Measure final 20 ticks residual motion to prove asymptotic stop at workspace boundary
  Eigen::Vector3d p_last20 = p_end;
  for (int t = 0; t < 20; ++t) {
    StepDiagnostics d2 = kin.compute_movej_step(q, twist, dt);
    q = d2.q_next;
  }
  Eigen::Vector3d p_after20;
  Eigen::Matrix3d R_after20;
  ASSERT_TRUE(kin.compute_fk(q, p_after20, R_after20));
  const double tail20_motion_mm = (p_after20 - p_last20).norm() * 1000.0;
  std::cout << "[TELEMETRY Pure+X tail20_motion_mm=" << tail20_motion_mm << "]" << std::endl;

  EXPECT_GT(dx_total_mm, 30.0);
  EXPECT_TRUE(first_limit_tick >= 0 || min_sigma <= cfg.sigma_stop + 5e-4);
  EXPECT_LT(tail20_motion_mm, 0.05);
  EXPECT_LT(max_y_drift_mm, 0.5);
  EXPECT_LT(max_z_drift_mm, 0.5);
  EXPECT_LT(max_rot_err_deg, 0.2);
  EXPECT_LT(post_limit_motion_mm, 0.1);
}

TEST(TeleopKinematicsTest, PureYPushToLimitNeverDriftsXOrZ)
{
  KinematicsConfig cfg;
  cfg.control_frame = "base";
  cfg.min_z_m = -0.5;
  TeleopKinematics kin(cfg);
  std::string err;
  ASSERT_TRUE(kin.load_urdf_file(get_rm65_urdf(), err)) << err;

  Eigen::Matrix<double, 6, 1> q;
  q << 0.0, 0.3, 1.2, 0.0, 1.64, 0.0;

  Eigen::Vector3d p0;
  Eigen::Matrix3d R0;
  ASSERT_TRUE(kin.compute_fk(q, p0, R0));
  const Eigen::Quaterniond quat0(R0);

  Eigen::Matrix<double, 6, 1> twist;
  twist << 0.0, 0.08, 0.0, 0.0, 0.0, 0.0;  // pure +Y

  double max_x_drift_mm = 0.0;
  double max_z_drift_mm = 0.0;
  double max_rot_err_deg = 0.0;
  int first_limit_tick = -1;
  std::string stop_reason = "none";

  const double dt = 0.02;
  for (int tick = 0; tick < 500; ++tick) {
    StepDiagnostics diag = kin.compute_movej_step(q, twist, dt);
    q = diag.q_next;

    max_x_drift_mm = std::max(max_x_drift_mm, std::abs(diag.p_next.x() - p0.x()) * 1000.0);
    max_z_drift_mm = std::max(max_z_drift_mm, std::abs(diag.p_next.z() - p0.z()) * 1000.0);
    max_rot_err_deg = std::max(max_rot_err_deg, rotation_error_deg(diag.quat_next, quat0));

    if (first_limit_tick < 0 && (diag.joint_limit_hit || diag.singularity_hit)) {
      first_limit_tick = tick;
      stop_reason = diag.singularity_hit ? "singularity" : ("joint_" + std::to_string(diag.limiting_joint + 1) + "_limit");
    }
  }

  Eigen::Vector3d p_end;
  Eigen::Matrix3d R_end;
  ASSERT_TRUE(kin.compute_fk(q, p_end, R_end));
  const double dy_total_mm = (p_end.y() - p0.y()) * 1000.0;

  std::cout << std::fixed << std::setprecision(4)
            << "[TELEMETRY Pure+Y] dy_total_mm=" << dy_total_mm
            << ", max_x_drift_mm=" << max_x_drift_mm
            << ", max_z_drift_mm=" << max_z_drift_mm
            << ", max_rot_err_deg=" << max_rot_err_deg
            << ", first_limit_tick=" << first_limit_tick
            << ", stop_reason=" << stop_reason << std::endl;

  EXPECT_GT(dy_total_mm, 30.0);
  EXPECT_GE(first_limit_tick, 0);
  EXPECT_LT(max_x_drift_mm, 0.5);
  EXPECT_LT(max_z_drift_mm, 0.5);
  EXPECT_LT(max_rot_err_deg, 0.2);
}

TEST(TeleopKinematicsTest, ZTableSoftLimitAndInstantRecovery)
{
  KinematicsConfig cfg;
  cfg.control_frame = "base";
  TeleopKinematics kin(cfg);
  std::string err;
  ASSERT_TRUE(kin.load_urdf_file(get_rm65_urdf(), err)) << err;

  Eigen::Matrix<double, 6, 1> q;
  q << 0.0, 0.3, 1.2, 0.0, 1.64, 0.0;
  Eigen::Vector3d p0;
  Eigen::Matrix3d R0;
  ASSERT_TRUE(kin.compute_fk(q, p0, R0));

  cfg.min_z_m = p0.z() - 0.04;  // 4 cm below start
  kin.set_config(cfg);

  Eigen::Matrix<double, 6, 1> down_twist;
  down_twist << 0.0, 0.0, -0.08, 0.0, 0.0, 0.0;

  double min_z_observed = 1e9;
  double max_xy_drift_mm = 0.0;
  bool z_hit = false;
  for (int tick = 0; tick < 80; ++tick) {
    StepDiagnostics diag = kin.compute_movej_step(q, down_twist, 0.02);
    q = diag.q_next;
    min_z_observed = std::min(min_z_observed, diag.p_next.z());
    const double xy_mm = std::hypot(diag.p_next.x() - p0.x(), diag.p_next.y() - p0.y()) * 1000.0;
    max_xy_drift_mm = std::max(max_xy_drift_mm, xy_mm);
    z_hit = z_hit || diag.z_limit_hit;
  }

  // Immediate reverse +Z recovery check
  Eigen::Matrix<double, 6, 1> up_twist;
  up_twist << 0.0, 0.0, 0.05, 0.0, 0.0, 0.0;
  StepDiagnostics rec = kin.compute_movej_step(q, up_twist, 0.02);
  const double dz_recovery_mm = (rec.p_next.z() - rec.p_cur.z()) * 1000.0;

  std::cout << std::fixed << std::setprecision(4)
            << "[TELEMETRY ZLimit] min_z_limit_m=" << cfg.min_z_m
            << ", min_z_observed_m=" << min_z_observed
            << ", max_xy_drift_mm=" << max_xy_drift_mm
            << ", dz_recovery_first_tick_mm=" << dz_recovery_mm << std::endl;

  EXPECT_TRUE(z_hit);
  EXPECT_GE(min_z_observed, cfg.min_z_m - 0.0005);
  EXPECT_LT(max_xy_drift_mm, 0.5);
  EXPECT_GT(dz_recovery_mm, 0.5);
}

TEST(TeleopKinematicsTest, VerticalDownRollPitchYawZeroGimbalLock)
{
  KinematicsConfig cfg;
  cfg.control_frame = "base";
  cfg.min_z_m = -0.5;
  TeleopKinematics kin(cfg);
  std::string err;
  ASSERT_TRUE(kin.load_urdf_file(get_rm65_urdf(), err)) << err;

  Eigen::Matrix<double, 6, 1> q;
  q << 0.0, 0.3, 1.2, 0.0, 1.64, 0.0;

  Eigen::Vector3d p0;
  Eigen::Matrix3d R0;
  ASSERT_TRUE(kin.compute_fk(q, p0, R0));

  for (int axis = 0; axis < 3; ++axis) {
    Eigen::Matrix<double, 6, 1> q_run = q;
    Eigen::Matrix3d R_start;
    Eigen::Vector3d p_start;
    ASSERT_TRUE(kin.compute_fk(q_run, p_start, R_start));
    kin.reset_locks();

    Eigen::Matrix<double, 6, 1> twist = Eigen::Matrix<double, 6, 1>::Zero();
    twist(3 + axis) = 0.35;  // 0.35 rad/s around X (roll), Y (pitch), Z (yaw)

    double max_pos_drift_mm = 0.0;
    double max_dq_rad = 0.0;
    for (int tick = 0; tick < 40; ++tick) {
      StepDiagnostics diag = kin.compute_movej_step(q_run, twist, 0.02);
      q_run = diag.q_next;
      max_pos_drift_mm = std::max(max_pos_drift_mm, (diag.p_next - p_start).norm() * 1000.0);
      max_dq_rad = std::max(max_dq_rad, diag.dq_final.cwiseAbs().maxCoeff());
    }

    Eigen::Vector3d p_end;
    Eigen::Matrix3d R_end;
    ASSERT_TRUE(kin.compute_fk(q_run, p_end, R_end));
    const Eigen::AngleAxisd aa(R_end * R_start.transpose());
    const double angle_deg = std::abs(aa.angle()) * 180.0 / M_PI;
    const double axis_align = std::abs(aa.axis()(axis));

    std::cout << std::fixed << std::setprecision(4)
              << "[TELEMETRY RotAxis=" << axis << "] angle_deg=" << angle_deg
              << ", axis_alignment=" << axis_align
              << ", max_tcp_pos_drift_mm=" << max_pos_drift_mm
              << ", max_dq_rad=" << max_dq_rad << std::endl;

    EXPECT_GT(angle_deg, 14.0);
    EXPECT_GT(axis_align, 0.995);
    EXPECT_LT(max_pos_drift_mm, 0.5);
    EXPECT_LT(max_dq_rad, 0.05);
  }
}

TEST(TeleopKinematicsTest, JointLimitUniformScaleZeroDrift)
{
  KinematicsConfig cfg;
  cfg.control_frame = "base";
  cfg.min_z_m = -0.5;
  TeleopKinematics kin(cfg);
  std::string err;
  ASSERT_TRUE(kin.load_urdf_file(get_rm65_urdf(), err)) << err;

  // Start close to joint1 upper limit (+3.106 - 0.05 = +3.056) and push pure +X/+Y
  Eigen::Matrix<double, 6, 1> q;
  q << 2.98, 0.3, 1.2, 0.0, 1.64, 0.0;
  Eigen::Vector3d p0;
  Eigen::Matrix3d R0;
  ASSERT_TRUE(kin.compute_fk(q, p0, R0));

  // Compute exact Jacobian column 0 to push pure +X/+Y in the direction that drives joint1 toward +3.106
  Eigen::Matrix<double, 6, 6> J0;
  ASSERT_TRUE(kin.compute_jacobian(q, J0));
  const double y_sign = (J0(1, 0) >= 0.0) ? 1.0 : -1.0;
  Eigen::Matrix<double, 6, 1> twist;
  twist << 0.0, y_sign * 0.08, 0.0, 0.0, 0.0, 0.0;

  double max_x_drift_mm = 0.0;
  double max_z_drift_mm = 0.0;
  bool jlimit_hit = false;
  int limiting_j = -1;
  Eigen::Vector3d p_at_hit = p0;
  double post_hit_drift_mm = 0.0;

  for (int tick = 0; tick < 120; ++tick) {
    StepDiagnostics diag = kin.compute_movej_step(q, twist, 0.02);
    q = diag.q_next;
    max_x_drift_mm = std::max(max_x_drift_mm, std::abs(diag.p_next.x() - p0.x()) * 1000.0);
    max_z_drift_mm = std::max(max_z_drift_mm, std::abs(diag.p_next.z() - p0.z()) * 1000.0);
    if (!jlimit_hit && diag.joint_limit_hit) {
      jlimit_hit = true;
      limiting_j = diag.limiting_joint;
      p_at_hit = diag.p_next;
    } else if (jlimit_hit) {
      post_hit_drift_mm = std::max(post_hit_drift_mm, (diag.p_next - p_at_hit).norm() * 1000.0);
    }
  }

  std::cout << std::fixed << std::setprecision(4)
            << "[TELEMETRY JointLimit] jlimit_hit=" << jlimit_hit
            << ", limiting_joint=" << (limiting_j + 1)
            << ", max_x_drift_mm=" << max_x_drift_mm
            << ", max_z_drift_mm=" << max_z_drift_mm
            << ", post_hit_drift_mm=" << post_hit_drift_mm << std::endl;

  EXPECT_TRUE(jlimit_hit);
  EXPECT_LT(max_x_drift_mm, 0.5);
  EXPECT_LT(max_z_drift_mm, 0.5);
  EXPECT_LT(post_hit_drift_mm, 0.2);
}

TEST(TeleopKinematicsTest, TcpOffsetChangeRebuildsKdlChainAndResetsLocks)
{
  KinematicsConfig cfg;
  cfg.tcp_offset_xyz = {0.0, 0.0, 0.0};
  TeleopKinematics kin(cfg);
  std::string err;
  ASSERT_TRUE(kin.load_urdf_file(get_rm65_urdf(), err)) << err;

  Eigen::Matrix<double, 6, 1> q;
  q << 0.0, 0.3, 1.2, 0.0, 1.64, 0.0;

  Eigen::Vector3d p_flange;
  Eigen::Matrix3d R_flange;
  ASSERT_TRUE(kin.compute_fk(q, p_flange, R_flange));

  // Engage position lock at flange pose
  Eigen::Matrix<double, 6, 1> zero_twist = Eigen::Matrix<double, 6, 1>::Zero();
  (void)kin.compute_movej_step(q, zero_twist, 0.02);

  // Hot-update TCP offset to measured gripper_90d (0.318m)
  cfg.tcp_offset_xyz = {0.0, 0.0, 0.318};
  kin.set_config(cfg);

  Eigen::Vector3d p_tcp;
  Eigen::Matrix3d R_tcp;
  ASSERT_TRUE(kin.compute_fk(q, p_tcp, R_tcp));
  const Eigen::Vector3d expected = p_flange + R_flange * Eigen::Vector3d(0.0, 0.0, 0.318);
  EXPECT_NEAR((p_tcp - expected).norm(), 0.0, 1e-6);

  // If lock had not been reset, zero-twist step would command velocity toward old p_flange!
  StepDiagnostics d_after = kin.compute_movej_step(q, zero_twist, 0.02);
  EXPECT_NEAR(d_after.v_cmd.head<3>().norm(), 0.0, 1e-6);
  EXPECT_NEAR((d_after.p_cur - expected).norm(), 0.0, 1e-6);

  // Resetting back to zero returns exact flange pose
  cfg.tcp_offset_xyz = {0.0, 0.0, 0.0};
  kin.set_config(cfg);
  Eigen::Vector3d p_back;
  Eigen::Matrix3d R_back;
  ASSERT_TRUE(kin.compute_fk(q, p_back, R_back));
  EXPECT_NEAR((p_back - p_flange).norm(), 0.0, 1e-6);
}

TEST(TeleopKinematicsTest, MinZBelowLimitDoesNotJumpUpwardMoveJAndMoveP)
{
  KinematicsConfig cfg;
  cfg.control_frame = "base";
  TeleopKinematics kin(cfg);
  std::string err;
  ASSERT_TRUE(kin.load_urdf_file(get_rm65_urdf(), err)) << err;

  Eigen::Matrix<double, 6, 1> q;
  q << 0.0, 0.3, 1.2, 0.0, 1.64, 0.0;
  Eigen::Vector3d p0;
  Eigen::Matrix3d R0;
  ASSERT_TRUE(kin.compute_fk(q, p0, R0));

  // Place min_z_m 0.15m ABOVE current Z to simulate starting below limit
  cfg.min_z_m = p0.z() + 0.15;
  kin.set_config(cfg);

  // movej zero twist: must lock at p0.z(), NOT command upward velocity
  StepDiagnostics dj_zero = kin.compute_movej_step(q, Eigen::Matrix<double, 6, 1>::Zero(), 0.02);
  EXPECT_NEAR(dj_zero.v_cmd.z(), 0.0, 1e-6);
  EXPECT_NEAR(dj_zero.p_next.z(), p0.z(), 1e-5);

  // movej downward twist: must block vz < 0 and flag z_limit_hit
  Eigen::Matrix<double, 6, 1> down_twist;
  down_twist << 0.0, 0.0, -0.05, 0.0, 0.0, 0.0;
  StepDiagnostics dj_down = kin.compute_movej_step(q, down_twist, 0.02);
  EXPECT_TRUE(dj_down.z_limit_hit);
  EXPECT_NEAR(dj_down.v_cmd.z(), 0.0, 1e-6);
  EXPECT_NEAR(dj_down.p_next.z(), p0.z(), 1e-5);

  // movej upward twist: allowed to lift smoothly out
  Eigen::Matrix<double, 6, 1> up_twist;
  up_twist << 0.0, 0.0, 0.05, 0.0, 0.0, 0.0;
  StepDiagnostics dj_up = kin.compute_movej_step(q, up_twist, 0.02);
  EXPECT_GT(dj_up.p_next.z(), p0.z() + 0.0005);

  // movep zero twist: must NOT jump upward to min_z_m
  const Eigen::Quaterniond q0(R0);
  StepDiagnostics dp_zero =
    kin.compute_movep_step(p0, q0, p0, q0, false, Eigen::Matrix<double, 6, 1>::Zero(), 0.02);
  EXPECT_NEAR(dp_zero.p_next.z(), p0.z(), 1e-6);

  // movep downward twist: must block downward motion and stay at p0.z()
  StepDiagnostics dp_down =
    kin.compute_movep_step(p0, q0, p0, q0, true, down_twist, 0.02);
  EXPECT_TRUE(dp_down.z_limit_hit);
  EXPECT_NEAR(dp_down.p_next.z(), p0.z(), 1e-6);

  // movep upward twist: allowed to lift smoothly out by ~1mm
  StepDiagnostics dp_up =
    kin.compute_movep_step(p0, q0, p0, q0, true, up_twist, 0.02);
  EXPECT_NEAR(dp_up.p_next.z() - p0.z(), 0.001, 1e-6);
}

TEST(TeleopKinematicsTest, ControlFrameSwitchResetsLocks)
{
  KinematicsConfig cfg;
  cfg.control_frame = "base";
  cfg.min_z_m = -0.5;
  TeleopKinematics kin(cfg);
  std::string err;
  ASSERT_TRUE(kin.load_urdf_file(get_rm65_urdf(), err)) << err;

  Eigen::Matrix<double, 6, 1> q1;
  q1 << 0.0, 0.3, 1.2, 0.0, 1.64, 0.0;
  (void)kin.compute_movej_step(q1, Eigen::Matrix<double, 6, 1>::Zero(), 0.02);

  // Switch to tool frame while jumping to a different pose q2: locks must reset cleanly
  cfg.control_frame = "tool";
  kin.set_config(cfg);

  Eigen::Matrix<double, 6, 1> q2;
  q2 << 0.4, 0.1, 1.0, 0.2, 1.3, 0.1;
  StepDiagnostics d_tool = kin.compute_movej_step(q2, Eigen::Matrix<double, 6, 1>::Zero(), 0.02);
  EXPECT_NEAR(d_tool.v_cmd.head<3>().norm(), 0.0, 1e-6);
  EXPECT_NEAR(d_tool.v_cmd.tail<3>().norm(), 0.0, 1e-6);
}

TEST(TeleopKinematicsTest, SingularityGuardAllowsDlsEscapeMotion)
{
  KinematicsConfig cfg;
  cfg.control_frame = "base";
  cfg.min_z_m = -0.5;
  cfg.sigma_stop = 0.02;
  cfg.sigma_warn = 0.06;
  TeleopKinematics kin(cfg);
  std::string err;
  ASSERT_TRUE(kin.load_urdf_file(get_rm65_urdf(), err)) << err;

  // Near wrist singularity (joint5 very close to 0 -> J4 and J6 align)
  Eigen::Matrix<double, 6, 1> q_sing;
  q_sing << 0.0, 0.35, 1.0, 0.0, 0.01, 0.0;
  Eigen::Matrix<double, 6, 6> J_sing;
  ASSERT_TRUE(kin.compute_jacobian(q_sing, J_sing));
  const double sigma0 = Eigen::JacobiSVD<Eigen::Matrix<double, 6, 6>>(J_sing).singularValues()(5);
  ASSERT_LE(sigma0, cfg.sigma_stop);

  // Test multiple Cartesian/angular commands and verify at least one escape command moves
  // (increases sigma_min) instead of freezing permanently.
  bool escaped = false;
  for (int axis = 0; axis < 6 && !escaped; ++axis) {
    for (double sgn : {-1.0, 1.0}) {
      kin.reset_locks();
      Eigen::Matrix<double, 6, 1> twist = Eigen::Matrix<double, 6, 1>::Zero();
      twist(axis) = (axis < 3) ? (sgn * 0.08) : (sgn * 0.35);
      StepDiagnostics d = kin.compute_movej_step(q_sing, twist, 0.02);
      EXPECT_TRUE(d.singularity_hit);
      if (d.scale_sing > 0.0 && d.dq_final.norm() > 1e-6) {
        Eigen::Matrix<double, 6, 6> J_after;
        ASSERT_TRUE(kin.compute_jacobian(d.q_next, J_after));
        const double sigma_after =
          Eigen::JacobiSVD<Eigen::Matrix<double, 6, 6>>(J_after).singularValues()(5);
        EXPECT_GT(sigma_after, sigma0);
        escaped = true;
        break;
      }
    }
  }
  EXPECT_TRUE(escaped);
}

TEST(SpaceMouseShaperTest, DeadzoneAsymmetricFilterAndClamp)
{
  ShaperConfig scfg;
  scfg.deadzone = 0.1;
  scfg.alpha_up = 0.25;
  scfg.alpha_down = 0.70;
  scfg.max_linear_vel_m_s = 0.10;
  SpaceMouseShaper shaper(scfg);

  Eigen::Matrix<double, 6, 1> in_dz;
  in_dz << 0.09, -0.05, 0.10, 0.0, 0.0, -0.08;
  EXPECT_DOUBLE_EQ(shaper.shape(in_dz).norm(), 0.0);

  Eigen::Matrix<double, 6, 1> full_x;
  full_x << 2.0, 0.0, 0.0, 0.0, 0.0, 0.0;  // intentionally > 1.0 to test clamp
  const auto out1 = shaper.shape(full_x);
  EXPECT_NEAR(out1(0), 0.025, 1e-6);  // 0.25 * 0.10
  for (int i = 0; i < 20; ++i) {
    shaper.shape(full_x);
  }
  const auto out_sat = shaper.shape(full_x);
  EXPECT_LE(out_sat(0), 0.10 + 1e-9);

  // Release: alpha_down=0.70 drops value by 70% on first zero sample
  const auto out_rel = shaper.shape(Eigen::Matrix<double, 6, 1>::Zero());
  EXPECT_LT(out_rel(0), 0.35 * out_sat(0));
}

}  // namespace
}  // namespace rm_spacemouse_teleop
