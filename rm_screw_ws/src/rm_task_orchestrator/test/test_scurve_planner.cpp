#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <set>
#include <string>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>

#include "rm_task_orchestrator/scurve_trajectory_planner.hpp"

namespace fs = std::filesystem;

namespace rm_task_orchestrator
{
namespace
{

std::string get_rm65_urdf()
{
  return ament_index_cpp::get_package_share_directory("rm_description") + "/urdf/rm_65_6fb.urdf";
}

class TempDirGuard
{
public:
  TempDirGuard()
  {
    const auto ns = std::chrono::steady_clock::now().time_since_epoch().count();
    path_ = fs::temp_directory_path() / ("rm_traj_test_" + std::to_string(ns));
    fs::create_directories(path_);
  }
  ~TempDirGuard()
  {
    std::error_code ec;
    fs::remove_all(path_, ec);
  }
  const fs::path & path() const { return path_; }

private:
  fs::path path_;
};

TEST(SCurvePlannerTest, ZeroCheckpointsDirect6AxisTimeSync)
{
  SCurveTrajectoryPlanner planner;
  std::string err;
  ASSERT_TRUE(planner.load_urdf_file(get_rm65_urdf(), err)) << err;

  const std::array<double, 6> q_start{0.0, 0.3, 1.2, 0.0, 1.64, 0.0};
  const std::array<double, 6> q_end{0.8, -0.2, 0.7, 0.5, 1.1, -0.9};

  PlannedTrajectory traj;
  ASSERT_TRUE(planner.plan_point_to_point(q_start, q_end, 0.02, 1.0, traj, err)) << err;

  const auto & m = traj.metrics;
  const auto & lim = planner.limits();

  std::cout << std::fixed << std::setprecision(4)
            << "[TELEMETRY 0-Checkpoint SCurve] duration=" << m.duration_sec
            << "s, samples=" << m.num_samples
            << ", all_axes_time_synced=" << m.all_axes_time_synced
            << ", final_pos_err_rad=" << m.final_pos_err_rad
            << ", final_vel_norm=" << m.final_vel_norm
            << ", final_acc_norm=" << m.final_acc_norm
            << ", max_v0=" << m.max_abs_vel[0]
            << ", max_a0=" << m.max_abs_acc[0]
            << ", max_j0=" << m.max_abs_jerk[0] << std::endl;

  EXPECT_TRUE(m.all_axes_time_synced);
  EXPECT_LT(m.final_pos_err_rad, 1e-4);
  EXPECT_LT(m.final_vel_norm, 1e-4);
  EXPECT_LT(m.final_acc_norm, 1e-4);
  for (std::size_t j = 0; j < 6; ++j) {
    EXPECT_LE(m.max_abs_vel[j], lim.max_joint_vel[j] + 1e-5);
    EXPECT_LE(m.max_abs_acc[j], lim.max_joint_acc[j] + 1e-5);
    EXPECT_LE(m.max_abs_jerk[j], lim.max_joint_jerk[j] + 0.05);
  }
}

TEST(SCurvePlannerTest, MultiCheckpointSmoothFlyThrough)
{
  SCurveTrajectoryPlanner planner;
  std::string err;
  ASSERT_TRUE(planner.load_urdf_file(get_rm65_urdf(), err)) << err;

  TaughtWaypoint w0;
  w0.name = "start";
  w0.role = "start";
  w0.motion_type = "joint_scurve";
  w0.stop_at_point = true;
  w0.q = {0.0, 0.2, 1.1, 0.0, 1.6, 0.0};

  TaughtWaypoint w1;
  w1.name = "cp1";
  w1.role = "checkpoint";
  w1.motion_type = "joint_scurve";
  w1.stop_at_point = false;
  w1.q = {0.3, 0.35, 1.0, 0.15, 1.45, -0.2};

  TaughtWaypoint w2;
  w2.name = "cp2";
  w2.role = "checkpoint";
  w2.motion_type = "joint_scurve";
  w2.stop_at_point = false;
  w2.q = {0.6, 0.50, 0.9, 0.30, 1.30, -0.4};

  TaughtWaypoint w3;
  w3.name = "end";
  w3.role = "end";
  w3.motion_type = "joint_scurve";
  w3.stop_at_point = true;
  w3.q = {0.9, 0.45, 1.05, 0.40, 1.25, -0.6};

  PlannedTrajectory traj;
  ASSERT_TRUE(planner.plan_trajectory({w0, w1, w2, w3}, 0.02, 1.0, traj, err)) << err;

  double cp1_pass_vel_j0 = 0.0;
  for (const auto & s : traj.samples) {
    if (s.segment_idx == 0 && std::abs(s.q[0] - w1.q[0]) < 0.01) {
      cp1_pass_vel_j0 = std::max(cp1_pass_vel_j0, std::abs(s.qd[0]));
    }
  }

  const auto & m = traj.metrics;
  const auto & lim = planner.limits();
  std::cout << std::fixed << std::setprecision(4)
            << "[TELEMETRY Multi-Checkpoint] duration=" << m.duration_sec
            << "s, samples=" << m.num_samples
            << ", cp1_fly_vel_j0=" << cp1_pass_vel_j0
            << "rad/s, max_cp_err=" << m.max_checkpoint_err_rad
            << ", final_pos_err=" << m.final_pos_err_rad << std::endl;

  EXPECT_GT(cp1_pass_vel_j0, 0.05);
  EXPECT_LT(m.max_checkpoint_err_rad, 1e-3);
  EXPECT_LT(m.final_pos_err_rad, 1e-4);
  EXPECT_LT(m.final_vel_norm, 1e-4);
  for (std::size_t j = 0; j < 6; ++j) {
    EXPECT_LE(m.max_abs_vel[j], lim.max_joint_vel[j] + 1e-5);
    EXPECT_LE(m.max_abs_acc[j], lim.max_joint_acc[j] + 1e-5);
    EXPECT_LE(m.max_abs_jerk[j], lim.max_joint_jerk[j] + 0.05);
  }
}

TEST(SCurvePlannerTest, VerticalLinearSCurveDown)
{
  SCurveTrajectoryPlanner planner;
  std::string err;
  ASSERT_TRUE(planner.load_urdf_file(get_rm65_urdf(), err)) << err;

  const std::array<double, 6> q_top{0.0, 0.3, 1.2, 0.0, 1.64, 0.0};
  Eigen::Vector3d p_top;
  Eigen::Quaterniond quat_top;
  ASSERT_TRUE(planner.compute_fk(q_top, p_top, quat_top));

  std::array<double, 6> q_bot = q_top;
  const Eigen::Vector3d p_bot_target = p_top + Eigen::Vector3d(0.0, 0.0, -0.05);
  for (int it = 0; it < 20; ++it) {
    Eigen::Vector3d p_fk;
    Eigen::Quaterniond q_fk;
    planner.compute_fk(q_bot, p_fk, q_fk);
    Eigen::Matrix<double, 6, 1> err6;
    err6.head<3>() = p_bot_target - p_fk;
    const Eigen::AngleAxisd aa(quat_top.toRotationMatrix() * q_fk.toRotationMatrix().transpose());
    err6.tail<3>() = aa.angle() * aa.axis();
    if (err6.norm() < 1e-8) break;
    Eigen::Matrix<double, 6, 6> J;
    planner.compute_jacobian(q_bot, J);
    const Eigen::Matrix<double, 6, 1> dq = J.fullPivLu().solve(err6);
    for (std::size_t j = 0; j < 6; ++j) q_bot[j] += dq(static_cast<int>(j));
  }

  TaughtWaypoint w0;
  w0.name = "approach";
  w0.role = "start";
  w0.motion_type = "joint_scurve";
  w0.stop_at_point = true;
  w0.q = q_top;

  TaughtWaypoint w1;
  w1.name = "press";
  w1.role = "end";
  w1.motion_type = "linear_scurve";
  w1.stop_at_point = true;
  w1.q = q_bot;

  PlannedTrajectory traj;
  ASSERT_TRUE(planner.plan_trajectory({w0, w1}, 0.02, 1.0, traj, err)) << err;

  Eigen::Vector3d p_end;
  Eigen::Quaterniond q_end;
  ASSERT_TRUE(planner.compute_fk(traj.samples.back().q, p_end, q_end));
  const double z_err_mm = std::abs(p_end.z() - p_bot_target.z()) * 1000.0;

  std::cout << std::fixed << std::setprecision(4)
            << "[TELEMETRY Linear-SCurve] duration=" << traj.metrics.duration_sec
            << "s, max_xy_err_mm=" << traj.metrics.max_linear_lateral_err_mm
            << ", max_rot_err_deg=" << traj.metrics.max_linear_rot_err_deg
            << ", z_err_mm=" << z_err_mm << std::endl;

  EXPECT_LT(traj.metrics.max_linear_lateral_err_mm, 0.2);
  EXPECT_LT(traj.metrics.max_linear_rot_err_deg, 0.1);
  EXPECT_LT(z_err_mm, 0.2);
}

TEST(SCurvePlannerTest, Grid12HolesAndFlatFolderRoundTrip)
{
  TempDirGuard tmp;
  SCurveTrajectoryPlanner planner;
  std::string err;
  ASSERT_TRUE(planner.load_urdf_file(get_rm65_urdf(), err)) << err;

  const auto holes = SCurveTrajectoryPlanner::generate_grid_holes(
    Eigen::Vector3d(0.30, -0.10, 0.15),
    Eigen::Vector3d(0.30, 0.05, 0.15),
    Eigen::Vector3d(0.40, -0.10, 0.15),
    Eigen::Quaterniond(0.0, 0.0, 1.0, 0.0),
    3, 4, 0.05);
  ASSERT_EQ(holes.size(), 12u);
  EXPECT_NEAR(holes.back().hole_pos.x(), 0.40, 1e-6);
  EXPECT_NEAR(holes.back().hole_pos.y(), 0.05, 1e-6);
  EXPECT_NEAR(holes.back().approach_pos.z(), 0.20, 1e-6);

  PlannedTrajectory traj;
  ASSERT_TRUE(planner.plan_point_to_point(
    {0.0, 0.3, 1.2, 0.0, 1.64, 0.0},
    {0.4, 0.1, 1.0, 0.2, 1.4, -0.3},
    0.02, 1.0, traj, err)) << err;

  const std::string dir = build_flat_trajectory_dir(
    tmp.path().string(), "flat_roundtrip", std::chrono::system_clock::now());
  ASSERT_TRUE(SCurveTrajectoryPlanner::save_flat_trajectory_folder(
    dir, "flat_roundtrip", traj, err)) << err;

  std::set<std::string> entries;
  for (const auto & e : fs::directory_iterator(dir)) {
    EXPECT_TRUE(e.is_regular_file());
    entries.insert(e.path().filename().string());
  }
  EXPECT_EQ(entries.size(), 3u);
  EXPECT_TRUE(entries.count("trajectory_meta.yaml"));
  EXPECT_TRUE(entries.count("waypoints_data.csv"));
  EXPECT_TRUE(entries.count("planned_trajectory_data.csv"));

  PlannedTrajectory loaded;
  ASSERT_TRUE(SCurveTrajectoryPlanner::load_flat_trajectory_folder(dir, loaded, err)) << err;
  EXPECT_EQ(loaded.samples.size(), traj.samples.size());
  for (std::size_t j = 0; j < 6; ++j) {
    EXPECT_NEAR(loaded.samples.back().q[j], traj.samples.back().q[j], 1e-6);
  }
}

TEST(SCurvePlannerTest, ToolLengthSafetyHeightRejectsDippingEndpoint)
{
  PlannerLimits lim;
  lim.tool_profile = "screwdriver";
  lim.tcp_offset_xyz = SCurveTrajectoryPlanner::default_tcp_offset_for_profile("screwdriver");
  lim.enable_safety_height_guard = true;
  lim.min_safe_z_m = 0.05;

  SCurveTrajectoryPlanner planner(lim);
  std::string err;
  ASSERT_TRUE(planner.load_urdf_file(get_rm65_urdf(), err)) << err;

  // Flange sits ~0.23m (looks safe alone!), but 220mm screwdriver pointing down pushes tip to ~0.01m < 0.05m
  const std::array<double, 6> q_ok{0.0, 0.20, 1.00, 0.0, 1.64, 0.0};
  const std::array<double, 6> q_tip_dip{0.2, 0.62, 1.10, 0.0, 1.42, 0.0};
  Eigen::Vector3d p_flange;
  Eigen::Quaterniond q_flange;
  ASSERT_TRUE(planner.compute_fk(q_tip_dip, p_flange, q_flange));
  double cz = 0.0;
  Eigen::Vector3d tip;
  ASSERT_TRUE(planner.compute_link_clearance(q_tip_dip, cz, tip));
  EXPECT_GT(p_flange.z(), 0.15);
  EXPECT_LT(cz, lim.min_safe_z_m);

  PlannedTrajectory traj;
  EXPECT_FALSE(planner.plan_point_to_point(q_ok, q_tip_dip, 0.02, 1.0, traj, err));
  EXPECT_NE(err.find("min_safe_z_m"), std::string::npos);
}

TEST(SCurvePlannerTest, AutoArchReplanSavesMidSegmentDip)
{
  PlannerLimits lim;
  lim.tool_profile = "screwdriver";
  lim.tcp_offset_xyz = SCurveTrajectoryPlanner::default_tcp_offset_for_profile("screwdriver");
  lim.enable_safety_height_guard = true;
  lim.enable_auto_arch_replan = true;
  lim.min_safe_z_m = 0.05;
  lim.safe_arch_z_m = 0.22;

  SCurveTrajectoryPlanner planner(lim);
  std::string err;
  ASSERT_TRUE(planner.load_urdf_file(get_rm65_urdf(), err)) << err;

  // Both endpoints keep the 220mm screwdriver tip safe (> 0.05m because J4 tilts wrist sideways),
  // while midpoint J4 passes 0 and dips the tool tip to ~0.013m (< 0.05m)!
  const std::array<double, 6> q_a{-1.4, 0.72, 0.98, -1.50, 1.45, 0.0};
  const std::array<double, 6> q_b{ 1.4, 0.72, 0.98,  1.50, 1.45, 0.0};
  double za = 0.0, zb = 0.0, zm = 0.0;
  Eigen::Vector3d ta, tb, tm;
  ASSERT_TRUE(planner.compute_link_clearance(q_a, za, ta));
  ASSERT_TRUE(planner.compute_link_clearance(q_b, zb, tb));
  std::array<double, 6> q_mid{};
  for (std::size_t j = 0; j < 6; ++j) q_mid[j] = 0.5 * (q_a[j] + q_b[j]);
  ASSERT_TRUE(planner.compute_link_clearance(q_mid, zm, tm));
  ASSERT_GT(za, lim.min_safe_z_m);
  ASSERT_GT(zb, lim.min_safe_z_m);
  ASSERT_LT(zm, lim.min_safe_z_m);

  PlannedTrajectory traj;
  ASSERT_TRUE(planner.plan_point_to_point(q_a, q_b, 0.02, 1.0, traj, err)) << err;
  EXPECT_GE(traj.metrics.auto_arch_replans, 1);
  EXPECT_GE(traj.waypoints.size(), 3u);
  EXPECT_GE(traj.metrics.min_arm_and_tool_z_m, lim.min_safe_z_m - 1e-6);
}

TEST(SCurvePlannerTest, LinearSCurveTimeScalingRespectsJointLimits)
{
  SCurveTrajectoryPlanner planner;
  std::string err;
  ASSERT_TRUE(planner.load_urdf_file(get_rm65_urdf(), err)) << err;

  // 16cm diagonal move + 60 deg yaw rotation (previously failed with 2.72x joint acceleration!)
  const std::array<double, 6> q_seed{0.0, 0.30, 1.20, 0.0, 1.64, 0.0};
  auto solve_offset = [&](const Eigen::Vector3d & dpos, double yaw) {
    Eigen::Vector3d p0;
    Eigen::Quaterniond q0;
    planner.compute_fk(q_seed, p0, q0);
    Eigen::Quaterniond qt = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) * q0;
    std::array<double, 6> q = q_seed;
    for (int it = 0; it < 60; ++it) {
      Eigen::Vector3d pf;
      Eigen::Quaterniond qf;
      planner.compute_fk(q, pf, qf);
      Eigen::Matrix<double, 6, 1> e6;
      e6.head<3>() = (p0 + dpos) - pf;
      Eigen::AngleAxisd aa(qt.toRotationMatrix() * qf.toRotationMatrix().transpose());
      e6.tail<3>() = aa.angle() * aa.axis();
      if (e6.norm() < 1e-6) break;
      Eigen::Matrix<double, 6, 6> J;
      planner.compute_jacobian(q, J);
      Eigen::Matrix<double, 6, 1> dq = J.fullPivLu().solve(e6);
      for (std::size_t j = 0; j < 6; ++j) q[j] += dq(static_cast<int>(j));
    }
    return q;
  };

  TaughtWaypoint w0;
  w0.name = "p0"; w0.role = "start"; w0.motion_type = "joint_scurve"; w0.stop_at_point = true;
  w0.q = solve_offset(Eigen::Vector3d(-0.05, -0.08, 0.05), 0.0);

  TaughtWaypoint w1;
  w1.name = "p1"; w1.role = "end"; w1.motion_type = "linear_scurve"; w1.stop_at_point = true;
  w1.q = solve_offset(Eigen::Vector3d(0.05, 0.05, -0.03), 1.05);

  PlannedTrajectory traj;
  ASSERT_TRUE(planner.plan_trajectory({w0, w1}, 0.02, 1.0, traj, err)) << err;
  const auto & lim = planner.limits();
  for (std::size_t j = 0; j < 6; ++j) {
    EXPECT_LE(traj.metrics.max_abs_vel[j], lim.max_joint_vel[j] + 1e-3);
    EXPECT_LE(traj.metrics.max_abs_acc[j], lim.max_joint_acc[j] + 1e-2);
  }
  EXPECT_LT(traj.metrics.max_linear_lateral_err_mm, 0.5);
  EXPECT_LT(traj.metrics.max_linear_rot_err_deg, 0.5);
}

}  // namespace

TEST(SCurvePlannerTest, SpeedScaleResamplingSlowsVelocityAndPreservesEndpoints)
{
  SCurveTrajectoryPlanner planner;
  std::string err;
  ASSERT_TRUE(planner.load_urdf_file(get_rm65_urdf(), err)) << err;

  TaughtWaypoint w0;
  w0.name = "start";
  w0.role = "start";
  w0.motion_type = "joint_scurve";
  w0.stop_at_point = true;
  w0.q = {0.0, 0.2, 1.1, 0.0, 1.6, 0.0};

  TaughtWaypoint w1;
  w1.name = "end";
  w1.role = "end";
  w1.motion_type = "joint_scurve";
  w1.stop_at_point = true;
  w1.q = {0.6, 0.45, 0.9, 0.3, 1.3, -0.4};

  PlannedTrajectory traj;
  ASSERT_TRUE(planner.plan_trajectory({w0, w1}, 0.02, 1.0, traj, err)) << err;
  ASSERT_GT(traj.samples.size(), 10u);

  auto max_fd_vel = [](const std::vector<std::array<double, 6>> & qs, double dt) {
    double mv = 0.0;
    for (std::size_t k = 1; k < qs.size(); ++k) {
      for (std::size_t j = 0; j < 6; ++j) {
        mv = std::max(mv, std::abs(qs[k][j] - qs[k - 1][j]) / dt);
      }
    }
    return mv;
  };

  const auto exact = SCurveTrajectoryPlanner::resample_for_speed_scale(traj.samples, 0.02, 1.0);
  EXPECT_EQ(exact.size(), traj.samples.size());
  const double v_orig = max_fd_vel(exact, 0.02);
  ASSERT_GT(v_orig, 0.1);

  const auto slow_02 = SCurveTrajectoryPlanner::resample_for_speed_scale(traj.samples, 0.02, 0.2);
  const int expected_02 = static_cast<int>(5 * (traj.samples.size() - 1) + 1);
  EXPECT_NEAR(static_cast<double>(slow_02.size()), static_cast<double>(expected_02), 5.0);
  for (std::size_t j = 0; j < 6; ++j) {
    EXPECT_NEAR(slow_02.front()[j], traj.samples.front().q[j], 1e-9);
    EXPECT_NEAR(slow_02.back()[j], traj.samples.back().q[j], 1e-9);
  }
  const double v_02 = max_fd_vel(slow_02, 0.02);
  EXPECT_LE(v_02, 0.22 * v_orig);

  const auto slow_05 = SCurveTrajectoryPlanner::resample_for_speed_scale(traj.samples, 0.02, 0.5);
  const int expected_05 = static_cast<int>(2 * (traj.samples.size() - 1) + 1);
  EXPECT_NEAR(static_cast<double>(slow_05.size()), static_cast<double>(expected_05), 4.0);
  const double v_05 = max_fd_vel(slow_05, 0.02);
  EXPECT_LE(v_05, 0.55 * v_orig);

  std::cout << std::fixed << std::setprecision(4)
            << "[TELEMETRY SpeedScale] orig=(" << exact.size() << " ticks, v=" << v_orig
            << ") 0.5x=(" << slow_05.size() << " ticks, v=" << v_05
            << ") 0.2x=(" << slow_02.size() << " ticks, v=" << v_02 << ")" << std::endl;
}

}  // namespace rm_task_orchestrator

