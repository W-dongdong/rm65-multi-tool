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
  return ament_index_cpp::get_package_share_directory("rm_description") + "/urdf/rm_65_6f.urdf";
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

  // Verify non-zero smooth velocity when passing cp1 (joint 0 moves monotonically 0 -> 0.3 -> 0.6 -> 0.9)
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

  // Solve a nearby IK target 5cm lower in Z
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

}  // namespace
}  // namespace rm_task_orchestrator
