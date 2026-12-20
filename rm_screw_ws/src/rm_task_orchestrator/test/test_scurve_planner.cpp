#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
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

TEST(SCurvePlannerTest, RealMeasuredTcpOffsetsMatchContract)
{
  EXPECT_EQ(SCurveTrajectoryPlanner::default_tcp_offset_for_profile("none"),
    Eigen::Vector3d(0.0, 0.0, 0.0));
  EXPECT_NEAR(SCurveTrajectoryPlanner::default_tcp_offset_for_profile("empty_quicklink").z(), 0.073, 1e-9);
  EXPECT_NEAR(SCurveTrajectoryPlanner::default_tcp_offset_for_profile("suction_evs01").z(), 0.258, 1e-9);
  EXPECT_NEAR(SCurveTrajectoryPlanner::default_tcp_offset_for_profile("gripper_90d").z(), 0.318, 1e-9);
  EXPECT_NEAR(SCurveTrajectoryPlanner::default_tcp_offset_for_profile("screwdriver").z(), 0.253, 1e-9);
}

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

  EXPECT_LT(traj.metrics.max_linear_lateral_err_mm, 0.2);
  EXPECT_LT(traj.metrics.max_linear_rot_err_deg, 0.1);
  EXPECT_LT(z_err_mm, 0.2);
}

TEST(SCurvePlannerTest, LinearSCurveWithTcpOffsetMovesToolTipLinearly)
{
  PlannerLimits lim;
  lim.tool_profile = "gripper_90d";
  lim.tcp_offset_xyz = SCurveTrajectoryPlanner::default_tcp_offset_for_profile("gripper_90d");
  lim.enable_safety_height_guard = false;

  SCurveTrajectoryPlanner planner(lim);
  std::string err;
  ASSERT_TRUE(planner.load_urdf_file(get_rm65_urdf(), err)) << err;

  // Verify TCP Jacobian matches finite difference of TCP FK!
  const std::array<double, 6> q0{0.1, 0.2, 1.0, 0.15, 1.4, -0.1};
  Eigen::Matrix<double, 6, 6> J_tcp;
  ASSERT_TRUE(planner.compute_jacobian(q0, J_tcp));
  const double eps = 1e-6;
  for (std::size_t j = 0; j < 6; ++j) {
    std::array<double, 6> qp = q0, qm = q0;
    qp[j] += eps;
    qm[j] -= eps;
    Eigen::Vector3d pp, pm;
    Eigen::Quaterniond qp_rot, qm_rot;
    ASSERT_TRUE(planner.compute_fk(qp, pp, qp_rot));
    ASSERT_TRUE(planner.compute_fk(qm, pm, qm_rot));
    const Eigen::Vector3d fd_v = (pp - pm) / (2.0 * eps);
    EXPECT_NEAR((fd_v - J_tcp.block<3, 1>(0, static_cast<int>(j))).norm(), 0.0, 1e-4);
  }

  // Plan linear_scurve with pitch rotation around TCP tip -> tool tip itself stays linear!
  Eigen::Vector3d p_start;
  Eigen::Quaterniond q_start_rot;
  ASSERT_TRUE(planner.compute_fk(q0, p_start, q_start_rot));
  const Eigen::Vector3d p_goal = p_start + Eigen::Vector3d(0.0, 0.04, 0.0);
  const Eigen::Quaterniond q_goal_rot =
    (Eigen::AngleAxisd(0.35, Eigen::Vector3d::UnitY()) * q_start_rot).normalized();

  std::array<double, 6> q_end = q0;
  for (int it = 0; it < 40; ++it) {
    Eigen::Vector3d pf;
    Eigen::Quaterniond qf;
    planner.compute_fk(q_end, pf, qf);
    Eigen::Matrix<double, 6, 1> e6;
    e6.head<3>() = p_goal - pf;
    Eigen::AngleAxisd aa(q_goal_rot.toRotationMatrix() * qf.toRotationMatrix().transpose());
    e6.tail<3>() = aa.angle() * aa.axis();
    if (e6.norm() < 1e-7) break;
    Eigen::Matrix<double, 6, 6> J;
    planner.compute_jacobian(q_end, J);
    Eigen::Matrix<double, 6, 1> dq = J.fullPivLu().solve(e6);
    for (std::size_t j = 0; j < 6; ++j) q_end[j] += dq(static_cast<int>(j));
  }

  TaughtWaypoint w0;
  w0.name = "tip_a"; w0.role = "start"; w0.motion_type = "joint_scurve"; w0.stop_at_point = true; w0.q = q0;
  TaughtWaypoint w1;
  w1.name = "tip_b"; w1.role = "end"; w1.motion_type = "linear_scurve"; w1.stop_at_point = true; w1.q = q_end;

  PlannedTrajectory traj;
  ASSERT_TRUE(planner.plan_trajectory({w0, w1}, 0.02, 1.0, traj, err)) << err;
  EXPECT_LT(traj.metrics.max_linear_lateral_err_mm, 0.5);
  EXPECT_LT(traj.metrics.max_linear_rot_err_deg, 0.5);
}

TEST(SCurvePlannerTest, LinearSCurveCanonicalizesFlippedQuaternion)
{
  SCurveTrajectoryPlanner planner;
  std::string err;
  ASSERT_TRUE(planner.load_urdf_file(get_rm65_urdf(), err)) << err;

  const std::array<double, 6> q_a{0.0, 0.3, 1.2, 0.0, 1.64, 0.0};
  const std::array<double, 6> q_b{0.02, 0.3, 1.2, 0.0, 1.64, 0.02};

  TaughtWaypoint w0;
  w0.name = "a"; w0.role = "start"; w0.motion_type = "joint_scurve"; w0.stop_at_point = true; w0.q = q_a;
  TaughtWaypoint w1;
  w1.name = "b"; w1.role = "end"; w1.motion_type = "linear_scurve"; w1.stop_at_point = true; w1.q = q_b;

  PlannedTrajectory traj;
  ASSERT_TRUE(planner.plan_trajectory({w0, w1}, 0.02, 1.0, traj, err)) << err;
  // Tiny move should complete quickly (<1.5s), never spin 360 deg from flipped quaternion hemisphere
  EXPECT_LT(traj.metrics.duration_sec, 1.5);
  EXPECT_LT(traj.metrics.max_linear_rot_err_deg, 0.5);
}

TEST(SCurvePlannerTest, RuckigIntermediateSampleLimitCheckFallsBackToZeroViaVel)
{
  PlannerLimits lim;
  lim.enable_safety_height_guard = false;
  SCurveTrajectoryPlanner planner(lim);
  std::string err;
  ASSERT_TRUE(planner.load_urdf_file(get_rm65_urdf(), err)) << err;

  // Joint 1 approaches very close to upper limit (+3.106 - 0.03 = +3.076) and reverses,
  // testing that every intermediate sample respects URDF limits + margin.
  const double eff_hi = planner.upper_limits()[0] - lim.joint_limit_margin_rad;
  TaughtWaypoint w0;
  w0.name = "s0"; w0.role = "start"; w0.stop_at_point = true;
  w0.q = {eff_hi - 0.40, 0.3, 1.2, 0.0, 1.5, 0.0};
  TaughtWaypoint w1;
  w1.name = "s1"; w1.role = "checkpoint"; w1.stop_at_point = false;
  w1.q = {eff_hi - 0.005, 0.32, 1.18, 0.0, 1.5, 0.0};
  TaughtWaypoint w2;
  w2.name = "s2"; w2.role = "checkpoint"; w2.stop_at_point = false;
  w2.q = {eff_hi - 0.002, 0.34, 1.16, 0.0, 1.5, 0.0};
  TaughtWaypoint w3;
  w3.name = "s3"; w3.role = "end"; w3.stop_at_point = true;
  w3.q = {eff_hi - 0.20, 0.36, 1.14, 0.0, 1.5, 0.0};

  PlannedTrajectory traj;
  ASSERT_TRUE(planner.plan_trajectory({w0, w1, w2, w3}, 0.02, 1.0, traj, err)) << err;
  for (const auto & s : traj.samples) {
    for (std::size_t j = 0; j < 6; ++j) {
      EXPECT_GE(s.q[j], planner.lower_limits()[j] + lim.joint_limit_margin_rad - 1e-9);
      EXPECT_LE(s.q[j], planner.upper_limits()[j] - lim.joint_limit_margin_rad + 1e-9);
    }
  }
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
  traj.waypoints.front().name = "start,with,comma";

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

  // Check comma sanitization in waypoints_data.csv
  {
    std::ifstream wp_ifs(fs::path(dir) / "waypoints_data.csv");
    std::string header, row0;
    std::getline(wp_ifs, header);
    std::getline(wp_ifs, row0);
    EXPECT_NE(row0.find("start_with_comma"), std::string::npos);
  }

  PlannedTrajectory loaded;
  ASSERT_TRUE(SCurveTrajectoryPlanner::load_flat_trajectory_folder(dir, loaded, err)) << err;
  EXPECT_EQ(loaded.samples.size(), traj.samples.size());
  for (std::size_t j = 0; j < 6; ++j) {
    EXPECT_NEAR(loaded.samples.back().q[j], traj.samples.back().q[j], 1e-6);
  }
}

TEST(SCurvePlannerTest, LoadFlatFolderRejectsCorruptAndNaNAndStripsCR)
{
  TempDirGuard tmp;
  const fs::path csv_path = tmp.path() / "planned_trajectory_data.csv";
  const std::string hdr =
    "step,t_s,j1,j2,j3,j4,j5,j6,qd1,qd2,qd3,qd4,qd5,qd6,"
    "qdd1,qdd2,qdd3,qdd4,qdd5,qdd6,jk1,jk2,jk3,jk4,jk5,jk6,x,y,z,seg,mtype\r\n";

  // 1. Valid CRLF row loads cleanly with trailing \r stripped from motion_type
  {
    std::ofstream ofs(csv_path, std::ios::binary | std::ios::trunc);
    ofs << hdr
        << "0,0.0,0,0.3,1.2,0,1.64,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0.3,0.0,0.2,0,joint_scurve\r\n";
  }
  PlannedTrajectory loaded;
  std::string err;
  ASSERT_TRUE(SCurveTrajectoryPlanner::load_flat_trajectory_folder(tmp.path().string(), loaded, err)) << err;
  ASSERT_EQ(loaded.samples.size(), 1u);
  EXPECT_EQ(loaded.samples[0].motion_type, "joint_scurve");

  // 2. NaN rejected
  {
    std::ofstream ofs(csv_path, std::ios::binary | std::ios::trunc);
    ofs << hdr
        << "0,0.0,nan,0.3,1.2,0,1.64,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0.3,0.0,0.2,0,joint_scurve\n";
  }
  EXPECT_FALSE(SCurveTrajectoryPlanner::load_flat_trajectory_folder(tmp.path().string(), loaded, err));

  // 3. Corrupt string token rejected (no uncaught exception!)
  {
    std::ofstream ofs(csv_path, std::ios::binary | std::ios::trunc);
    ofs << hdr
        << "abc,0.0,0,0.3,1.2,0,1.64,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0.3,0.0,0.2,0,joint_scurve\n";
  }
  EXPECT_FALSE(SCurveTrajectoryPlanner::load_flat_trajectory_folder(tmp.path().string(), loaded, err));
}

TEST(SCurvePlannerTest, ToolLengthSafetyHeightRejectsDippingEndpoint)
{
  PlannerLimits flange_lim;
  flange_lim.tool_profile = "none";
  flange_lim.tcp_offset_xyz = Eigen::Vector3d::Zero();
  SCurveTrajectoryPlanner flange_planner(flange_lim);
  std::string err;
  ASSERT_TRUE(flange_planner.load_urdf_file(get_rm65_urdf(), err)) << err;

  PlannerLimits lim;
  lim.tool_profile = "screwdriver";
  lim.tcp_offset_xyz = SCurveTrajectoryPlanner::default_tcp_offset_for_profile("screwdriver");
  lim.enable_safety_height_guard = true;
  lim.min_safe_z_m = 0.05;

  SCurveTrajectoryPlanner planner(lim);
  ASSERT_TRUE(planner.load_urdf_file(get_rm65_urdf(), err)) << err;

  // Flange sits ~0.23m (looks safe alone!), but 253mm screwdriver pointing down pushes tip below 0.05m
  const std::array<double, 6> q_ok{0.0, 0.20, 1.00, 0.0, 1.64, 0.0};
  const std::array<double, 6> q_tip_dip{0.2, 0.62, 1.10, 0.0, 1.42, 0.0};
  Eigen::Vector3d p_flange, p_tip;
  Eigen::Quaterniond q_flange, q_tip;
  ASSERT_TRUE(flange_planner.compute_fk(q_tip_dip, p_flange, q_flange));
  ASSERT_TRUE(planner.compute_fk(q_tip_dip, p_tip, q_tip));
  double cz = 0.0;
  Eigen::Vector3d tip;
  ASSERT_TRUE(planner.compute_link_clearance(q_tip_dip, cz, tip));
  EXPECT_GT(p_flange.z(), 0.15);
  EXPECT_NEAR((p_tip - tip).norm(), 0.0, 1e-6);
  EXPECT_LT(cz, lim.min_safe_z_m);

  PlannedTrajectory traj;
  EXPECT_FALSE(planner.plan_point_to_point(q_ok, q_tip_dip, 0.02, 1.0, traj, err));
  EXPECT_NE(err.find("min_safe_z_m"), std::string::npos);
}

TEST(SCurvePlannerTest, AutoArchReplanSavesMidSegmentDipAndTagsRole)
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

  // Both endpoints keep the 253mm screwdriver tip safe (> 0.05m because J4 tilts wrist sideways),
  // while midpoint J4 passes 0 and dips the tool tip below 0.05m.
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

  bool saw_auto_arch_role = false;
  for (const auto & wp : traj.waypoints) {
    if (wp.role == "auto_arch") {
      saw_auto_arch_role = true;
    }
  }
  EXPECT_TRUE(saw_auto_arch_role);
}

TEST(SCurvePlannerTest, LinearSCurveTimeScalingRespectsJointLimits)
{
  SCurveTrajectoryPlanner planner;
  std::string err;
  ASSERT_TRUE(planner.load_urdf_file(get_rm65_urdf(), err)) << err;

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
}

TEST(SCurveTrajectoryPlannerTest, SolveVerticalOffsetPosePreservesXYAndOrientation)
{
  PlannerLimits limits;
  limits.tool_profile = "screwdriver";
  limits.tcp_offset_xyz = SCurveTrajectoryPlanner::default_tcp_offset_for_profile("screwdriver");
  limits.enable_safety_height_guard = true;
  limits.min_safe_z_m = 0.02;

  SCurveTrajectoryPlanner planner(limits);
  std::string err;
  ASSERT_TRUE(planner.load_urdf_file(get_rm65_urdf(), err)) << err;

  // Realistic RM65-6FB downward screwdriving pose with 0.253 m screwdriver TCP.
  const std::array<double, 6> q_hole = {-0.03, 0.22, 1.35, 0.03, 1.57, -3.14};
  Eigen::Vector3d p_hole;
  Eigen::Quaterniond q_rot_hole;
  ASSERT_TRUE(planner.compute_fk(q_hole, p_hole, q_rot_hole));
  q_rot_hole.normalize();

  std::array<double, 6> q_above{};
  ASSERT_TRUE(planner.solve_vertical_offset_pose(q_hole, 0.05, q_above, err)) << err;

  Eigen::Vector3d p_above;
  Eigen::Quaterniond q_rot_above;
  ASSERT_TRUE(planner.compute_fk(q_above, p_above, q_rot_above));
  q_rot_above.normalize();

  const Eigen::Vector3d p_expected = p_hole + Eigen::Vector3d(0.0, 0.0, 0.05);
  EXPECT_LT((p_above - p_expected).norm(), 0.0015) << "above pos error > 1.5 mm";
  const double rot_err_deg =
    std::abs(Eigen::AngleAxisd(q_rot_above.toRotationMatrix() * q_rot_hole.toRotationMatrix().transpose()).angle()) *
    180.0 / M_PI;
  EXPECT_LT(rot_err_deg, 1.5);

  TaughtWaypoint w_above;
  w_above.name = "hole1_above";
  w_above.role = "start";
  w_above.motion_type = "joint_scurve";
  w_above.stop_at_point = true;
  w_above.q = q_above;

  TaughtWaypoint w_hole;
  w_hole.name = "hole1_down";
  w_hole.role = "checkpoint";
  w_hole.motion_type = "linear_scurve";
  w_hole.stop_at_point = true;
  w_hole.q = q_hole;

  TaughtWaypoint w_retract;
  w_retract.name = "hole1_up";
  w_retract.role = "end";
  w_retract.motion_type = "linear_scurve";
  w_retract.stop_at_point = true;
  w_retract.q = q_above;

  PlannedTrajectory traj;
  ASSERT_TRUE(planner.plan_trajectory({w_above, w_hole, w_retract}, 0.02, 1.0, traj, err)) << err;
  EXPECT_GT(traj.samples.size(), 10u);
}

}  // namespace
}  // namespace rm_task_orchestrator
