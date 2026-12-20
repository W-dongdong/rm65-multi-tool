#pragma once

#include <array>
#include <chrono>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <kdl/chain.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainjnttojacsolver.hpp>
#include <kdl/tree.hpp>
#include <urdf/model.h>

namespace rm_task_orchestrator
{

struct PlannerLimits
{
  std::string base_link{"base_link"};
  std::string tip_link{"Link6"};
  double joint_limit_margin_rad{0.03};
  std::array<double, 6> max_joint_vel{1.0, 1.0, 1.0, 1.5, 1.5, 1.5};
  std::array<double, 6> max_joint_acc{2.0, 2.0, 2.0, 3.0, 3.0, 3.0};
  std::array<double, 6> max_joint_jerk{8.0, 8.0, 8.0, 12.0, 12.0, 12.0};
  double max_linear_vel_m_s{0.06};
  double max_linear_acc_m_s2{0.25};
  double max_linear_jerk_m_s3{1.5};

  // End-effector tool geometry & desk safety-height constraints (Constraints A & B)
  std::string tool_profile{"none"};
  Eigen::Vector3d tcp_offset_xyz{Eigen::Vector3d::Zero()};
  bool enable_safety_height_guard{true};
  bool enable_auto_arch_replan{true};
  double min_safe_z_m{0.02};
  double safe_arch_z_m{0.24};

  // Robust Cartesian linear S-curve parameters
  double linear_rot_equiv_radius_m{0.20};
  double linear_max_pos_err_mm{1.5};
  double linear_max_rot_err_deg{1.5};
};

struct TaughtWaypoint
{
  std::string name;
  std::string role{"checkpoint"};          // "start" | "checkpoint" | "auto_arch" | "end"
  std::string motion_type{"joint_scurve"}; // "joint_scurve" | "linear_scurve"
  bool stop_at_point{false};
  std::array<double, 6> q{};
  Eigen::Vector3d pos{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond quat{Eigen::Quaterniond::Identity()};
  std::string tool_action;
};

struct TrajectorySample
{
  int step{0};
  double t_s{0.0};
  std::array<double, 6> q{};
  std::array<double, 6> qd{};
  std::array<double, 6> qdd{};
  std::array<double, 6> jerk{};
  Eigen::Vector3d pos{Eigen::Vector3d::Zero()};
  int segment_idx{0};
  std::string motion_type{"joint_scurve"};
};

struct TrajectoryQualityMetrics
{
  double duration_sec{0.0};
  int num_samples{0};
  std::array<double, 6> max_abs_vel{};
  std::array<double, 6> max_abs_acc{};
  std::array<double, 6> max_abs_jerk{};
  double final_pos_err_rad{0.0};
  double final_vel_norm{0.0};
  double final_acc_norm{0.0};
  double max_checkpoint_err_rad{0.0};
  double max_linear_lateral_err_mm{0.0};
  double max_linear_rot_err_deg{0.0};
  bool all_axes_time_synced{true};
  double min_arm_and_tool_z_m{99.0};
  int auto_arch_replans{0};
  int linear_time_scales{0};
};

struct PlannedTrajectory
{
  double dt_s{0.02};
  std::vector<TaughtWaypoint> waypoints;
  std::vector<TrajectorySample> samples;
  TrajectoryQualityMetrics metrics;
};

struct GridHoleTarget
{
  int row{0};
  int col{0};
  Eigen::Vector3d approach_pos{Eigen::Vector3d::Zero()};
  Eigen::Vector3d hole_pos{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond quat{Eigen::Quaterniond::Identity()};
};

std::string sanitize_folder_name(const std::string & name);
std::string expand_user_path(const std::string & path);
std::string build_flat_trajectory_dir(
  const std::string & output_root,
  const std::string & clean_name,
  std::chrono::system_clock::time_point tp);

class SCurveTrajectoryPlanner
{
public:
  explicit SCurveTrajectoryPlanner(const PlannerLimits & limits = PlannerLimits{});

  bool load_urdf_file(const std::string & urdf_path, std::string & error_out);
  bool is_initialized() const { return initialized_; }

  void set_limits(const PlannerLimits & limits) { limits_ = limits; }
  const PlannerLimits & limits() const { return limits_; }

  static Eigen::Vector3d default_tcp_offset_for_profile(const std::string & profile);

  /// Compute TCP tip pose (flange pose + R_flange * limits_.tcp_offset_xyz).
  bool compute_fk(
    const std::array<double, 6> & q,
    Eigen::Vector3d & pos_out,
    Eigen::Quaterniond & quat_out) const;

  /// Compute 6x6 geometric Jacobian at the TCP tip (J_v_tcp = J_v_flange - [R_tip * tcp]_x * J_w).
  bool compute_jacobian(
    const std::array<double, 6> & q,
    Eigen::Matrix<double, 6, 6> & jac_out) const;

  bool compute_link_clearance(
    const std::array<double, 6> & q,
    double & min_clearance_z_out,
    Eigen::Vector3d & tool_tip_out) const;

  bool check_joint_limits(
    const std::array<double, 6> & q,
    double margin_rad,
    std::string & error_out) const;

  bool validate_trajectory_limits(
    const PlannedTrajectory & traj,
    std::string & error_out) const;

  bool plan_trajectory(
    const std::vector<TaughtWaypoint> & waypoints,
    double dt_s,
    double speed_scale,
    PlannedTrajectory & traj_out,
    std::string & error_out) const;

  bool plan_point_to_point(
    const std::array<double, 6> & q_start,
    const std::array<double, 6> & q_end,
    double dt_s,
    double speed_scale,
    PlannedTrajectory & traj_out,
    std::string & error_out) const;

  /// Solve joint pose shifted vertically in base +Z by dz_m from q_ref while preserving XY and TCP orientation.
  bool solve_vertical_offset_pose(
    const std::array<double, 6> & q_ref,
    double dz_m,
    std::array<double, 6> & q_out,
    std::string & error_out) const;

  /// Return-to-start planner that can lift out of a minor min_safe_z_m dip on q_start.
  bool plan_return_to_start(
    const std::array<double, 6> & q_start,
    const std::array<double, 6> & q_end,
    double dt_s,
    double speed_scale,
    PlannedTrajectory & traj_out,
    std::string & error_out) const;

  static std::vector<GridHoleTarget> generate_grid_holes(
    const Eigen::Vector3d & p_origin,
    const Eigen::Vector3d & p_col_end,
    const Eigen::Vector3d & p_row_end,
    const Eigen::Quaterniond & quat,
    int rows,
    int cols,
    double approach_z_offset_m);

  static bool save_flat_trajectory_folder(
    const std::string & dir_path,
    const std::string & session_name,
    const PlannedTrajectory & traj,
    std::string & error_out);

  static std::vector<std::array<double, 6>> resample_for_speed_scale(
    const std::vector<TrajectorySample> & samples,
    double dt_ctrl_s,
    double speed_scale);

  static bool load_flat_trajectory_folder(
    const std::string & dir_path,
    PlannedTrajectory & traj_out,
    std::string & error_out);

  const std::array<double, 6> & lower_limits() const { return urdf_lower_; }
  const std::array<double, 6> & upper_limits() const { return urdf_upper_; }

private:
  bool plan_trajectory_once(
    const std::vector<TaughtWaypoint> & wps,
    double dt_s,
    double scale,
    const std::vector<bool> & zero_via_mask,
    std::vector<bool> & overshoot_wp_out,
    PlannedTrajectory & traj_out,
    std::string & error_out) const;

  bool build_safe_arch_waypoint(
    const TaughtWaypoint & wp_a,
    const TaughtWaypoint & wp_b,
    double z_goal_m,
    bool stop_at_arch,
    TaughtWaypoint & wp_arch_out) const;

  PlannerLimits limits_;
  bool initialized_{false};
  KDL::Chain chain_;
  std::unique_ptr<KDL::ChainFkSolverPos_recursive> fk_solver_;
  std::unique_ptr<KDL::ChainJntToJacSolver> jac_solver_;
  std::array<double, 6> urdf_lower_{-3.106, -2.2689, -2.356, -3.106, -2.234, -6.28};
  std::array<double, 6> urdf_upper_{3.106, 2.2689, 2.356, 3.106, 2.234, 6.28};
  std::array<double, 6> urdf_max_vel_{3.14, 3.14, 3.14, 3.14, 3.14, 3.14};
};

}  // namespace rm_task_orchestrator
