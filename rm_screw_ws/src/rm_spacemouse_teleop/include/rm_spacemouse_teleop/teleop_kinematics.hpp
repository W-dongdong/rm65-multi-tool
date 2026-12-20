#pragma once

#include <array>
#include <memory>
#include <string>

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <kdl/chain.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainjnttojacsolver.hpp>
#include <kdl/tree.hpp>
#include <urdf/model.h>

namespace rm_spacemouse_teleop
{

struct ShaperConfig
{
  std::array<int, 6> axis_map{0, 1, 2, 3, 4, 5};
  std::array<double, 6> axis_signs{1.0, 1.0, 1.0, 1.0, 1.0, 1.0};
  double deadzone{0.08};
  double curve_exponent{1.6};
  double alpha_up{0.25};
  double alpha_down{0.70};
  double max_linear_vel_m_s{0.10};
  double max_angular_vel_rad_s{0.40};
  double speed_scale{1.0};
};

class SpaceMouseShaper
{
public:
  explicit SpaceMouseShaper(const ShaperConfig & cfg = ShaperConfig{});

  void set_config(const ShaperConfig & cfg);
  const ShaperConfig & config() const { return cfg_; }
  void reset();

  /// Map raw SpaceMouse twist [vx, vy, vz, wx, wy, wz] in [-1, 1] -> filtered physical twist.
  Eigen::Matrix<double, 6, 1> shape(const Eigen::Matrix<double, 6, 1> & raw_twist);

private:
  ShaperConfig cfg_;
  Eigen::Matrix<double, 6, 1> filtered_{Eigen::Matrix<double, 6, 1>::Zero()};
};

struct KinematicsConfig
{
  std::string base_link{"base_link"};
  std::string tip_link{"Link6"};
  std::array<double, 3> tcp_offset_xyz{0.0, 0.0, 0.0};
  std::string control_frame{"base"};  // "base" or "tool"
  double joint_limit_margin_rad{0.05};
  double sigma_stop{0.015};
  double sigma_warn{0.05};
  double kp_pos_lock{3.0};
  double kp_rot_lock{3.0};
  double max_lock_vel_m_s{0.03};
  double max_lock_ang_rad_s{0.15};
  double min_z_m{0.02};
  double max_cartesian_step_m{0.015};
  double max_angular_step_rad{0.05};
};

struct StepDiagnostics
{
  Eigen::Vector3d p_cur{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond quat_cur{Eigen::Quaterniond::Identity()};
  Eigen::Vector3d p_next{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond quat_next{Eigen::Quaterniond::Identity()};
  Eigen::Matrix<double, 6, 1> v_cmd{Eigen::Matrix<double, 6, 1>::Zero()};
  Eigen::Matrix<double, 6, 1> q_dot{Eigen::Matrix<double, 6, 1>::Zero()};
  Eigen::Matrix<double, 6, 1> dq_final{Eigen::Matrix<double, 6, 1>::Zero()};
  Eigen::Matrix<double, 6, 1> q_next{Eigen::Matrix<double, 6, 1>::Zero()};
  double sigma_min{0.0};
  double scale_sing{1.0};
  double scale_vel{1.0};
  double scale_pos{1.0};
  bool joint_limit_hit{false};
  int limiting_joint{-1};
  bool z_limit_hit{false};
  bool singularity_hit{false};
};

class TeleopKinematics
{
public:
  explicit TeleopKinematics(const KinematicsConfig & cfg = KinematicsConfig{});

  bool load_urdf_file(const std::string & urdf_path, std::string & error_out);
  bool load_urdf_string(const std::string & urdf_xml, std::string & error_out);
  bool is_initialized() const { return initialized_; }

  void set_config(const KinematicsConfig & cfg);
  const KinematicsConfig & config() const { return cfg_; }
  void reset_locks();

  bool compute_fk(
    const Eigen::Matrix<double, 6, 1> & q,
    Eigen::Vector3d & pos_out,
    Eigen::Matrix3d & rot_out) const;

  bool compute_jacobian(
    const Eigen::Matrix<double, 6, 1> & q,
    Eigen::Matrix<double, 6, 6> & jac_out) const;

  StepDiagnostics compute_movej_step(
    const Eigen::Matrix<double, 6, 1> & q_cur,
    const Eigen::Matrix<double, 6, 1> & twist_user,
    double dt);

  StepDiagnostics compute_movep_step(
    const Eigen::Vector3d & p_actual,
    const Eigen::Quaterniond & quat_actual,
    const Eigen::Vector3d & p_ref_prev,
    const Eigen::Quaterniond & quat_ref_prev,
    bool has_prev_ref,
    const Eigen::Matrix<double, 6, 1> & twist_user,
    double dt);

  const Eigen::Matrix<double, 6, 1> & lower_limits() const { return lower_; }
  const Eigen::Matrix<double, 6, 1> & upper_limits() const { return upper_; }
  const Eigen::Matrix<double, 6, 1> & velocity_limits() const { return max_vel_; }

private:
  bool init_from_tree(const KDL::Tree & tree, const urdf::Model & model, std::string & error_out);
  void rebuild_chain_with_tcp();

  KinematicsConfig cfg_;
  bool initialized_{false};
  KDL::Chain base_chain_;  // Cached base_link -> tip_link chain without tcp_offset
  KDL::Chain chain_;
  std::unique_ptr<KDL::ChainFkSolverPos_recursive> fk_solver_;
  std::unique_ptr<KDL::ChainJntToJacSolver> jac_solver_;

  Eigen::Matrix<double, 6, 1> lower_{Eigen::Matrix<double, 6, 1>::Constant(-3.14)};
  Eigen::Matrix<double, 6, 1> upper_{Eigen::Matrix<double, 6, 1>::Constant(3.14)};
  Eigen::Matrix<double, 6, 1> max_vel_{Eigen::Matrix<double, 6, 1>::Constant(3.14)};

  std::array<bool, 3> pos_locked_{false, false, false};
  Eigen::Vector3d p_lock_{Eigen::Vector3d::Zero()};
  bool rot_locked_{false};
  Eigen::Matrix3d r_lock_{Eigen::Matrix3d::Identity()};
};

}  // namespace rm_spacemouse_teleop
