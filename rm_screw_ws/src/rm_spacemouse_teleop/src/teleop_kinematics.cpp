#include "rm_spacemouse_teleop/teleop_kinematics.hpp"

#include <algorithm>
#include <cmath>

#include <kdl/frames.hpp>
#include <kdl/jacobian.hpp>
#include <kdl/jntarray.hpp>
#include <kdl/tree.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <urdf/model.h>

namespace rm_spacemouse_teleop
{

namespace
{

Eigen::Vector3d clamp_vec_norm(const Eigen::Vector3d & v, double max_norm)
{
  if (max_norm <= 0.0) {
    return Eigen::Vector3d::Zero();
  }
  const double n = v.norm();
  if (n > max_norm) {
    return v * (max_norm / n);
  }
  return v;
}

Eigen::Quaterniond rot_to_quat(const Eigen::Matrix3d & R)
{
  Eigen::Quaterniond q(R);
  q.normalize();
  return q;
}

KinematicsConfig sanitize_kinematics_config(KinematicsConfig cfg)
{
  if (!std::isfinite(cfg.sigma_stop) || cfg.sigma_stop <= 0.0) {
    cfg.sigma_stop = 0.015;
  }
  if (!std::isfinite(cfg.sigma_warn) || cfg.sigma_warn <= cfg.sigma_stop) {
    cfg.sigma_warn = std::max(0.05, cfg.sigma_stop + 1e-3);
  }
  for (int i = 0; i < 3; ++i) {
    if (!std::isfinite(cfg.tcp_offset_xyz[static_cast<std::size_t>(i)])) {
      cfg.tcp_offset_xyz[static_cast<std::size_t>(i)] = 0.0;
    }
  }
  return cfg;
}

}  // namespace

SpaceMouseShaper::SpaceMouseShaper(const ShaperConfig & cfg)
: cfg_(cfg)
{
}

void SpaceMouseShaper::set_config(const ShaperConfig & cfg)
{
  cfg_ = cfg;
}

void SpaceMouseShaper::reset()
{
  filtered_.setZero();
}

Eigen::Matrix<double, 6, 1> SpaceMouseShaper::shape(const Eigen::Matrix<double, 6, 1> & raw_twist)
{
  Eigen::Matrix<double, 6, 1> target = Eigen::Matrix<double, 6, 1>::Zero();
  const double dz = std::clamp(cfg_.deadzone, 0.0, 0.9);
  const double exp_pow = std::clamp(cfg_.curve_exponent, 1.0, 4.0);
  const double scale = std::clamp(cfg_.speed_scale, 0.0, 2.0);
  const double a_up = std::clamp(cfg_.alpha_up, 1e-4, 1.0);
  const double a_down = std::clamp(cfg_.alpha_down, 1e-4, 1.0);

  for (int i = 0; i < 6; ++i) {
    const int src_idx = std::clamp(cfg_.axis_map[static_cast<std::size_t>(i)], 0, 5);
    const double raw_val = std::isfinite(raw_twist(src_idx)) ? raw_twist(src_idx) : 0.0;
    const double u = std::clamp(
      raw_val * cfg_.axis_signs[static_cast<std::size_t>(i)], -1.0, 1.0);
    const double abs_u = std::abs(u);
    double shaped = 0.0;
    if (abs_u > dz && dz < 1.0) {
      const double norm = (abs_u - dz) / (1.0 - dz);
      shaped = std::copysign(std::pow(norm, exp_pow), u);
    }
    const double max_v = (i < 3) ? std::max(0.0, cfg_.max_linear_vel_m_s)
                                 : std::max(0.0, cfg_.max_angular_vel_rad_s);
    target(i) = shaped * max_v * scale;

    const double alpha = (std::abs(target(i)) >= std::abs(filtered_(i))) ? a_up : a_down;
    filtered_(i) = filtered_(i) + alpha * (target(i) - filtered_(i));
    if (std::abs(target(i)) == 0.0 && std::abs(filtered_(i)) < 1e-5) {
      filtered_(i) = 0.0;
    }
    const double lim = max_v * scale;
    filtered_(i) = std::clamp(filtered_(i), -lim, lim);
  }
  return filtered_;
}

TeleopKinematics::TeleopKinematics(const KinematicsConfig & cfg)
: cfg_(sanitize_kinematics_config(cfg))
{
}

void TeleopKinematics::set_config(const KinematicsConfig & cfg)
{
  const KinematicsConfig clean = sanitize_kinematics_config(cfg);
  const bool tcp_changed =
    std::abs(clean.tcp_offset_xyz[0] - cfg_.tcp_offset_xyz[0]) > 1e-9 ||
    std::abs(clean.tcp_offset_xyz[1] - cfg_.tcp_offset_xyz[1]) > 1e-9 ||
    std::abs(clean.tcp_offset_xyz[2] - cfg_.tcp_offset_xyz[2]) > 1e-9;
  const bool frame_changed = (clean.control_frame != cfg_.control_frame);

  cfg_ = clean;
  if (initialized_ && tcp_changed) {
    rebuild_chain_with_tcp();
  } else if (frame_changed) {
    reset_locks();
  }
}

void TeleopKinematics::reset_locks()
{
  pos_locked_ = {false, false, false};
  rot_locked_ = false;
}

bool TeleopKinematics::load_urdf_file(const std::string & urdf_path, std::string & error_out)
{
  urdf::Model model;
  if (!model.initFile(urdf_path)) {
    error_out = "Failed to parse URDF file: " + urdf_path;
    return false;
  }
  KDL::Tree tree;
  if (!kdl_parser::treeFromUrdfModel(model, tree)) {
    error_out = "Failed to construct KDL tree from URDF file: " + urdf_path;
    return false;
  }
  return init_from_tree(tree, model, error_out);
}

bool TeleopKinematics::load_urdf_string(const std::string & urdf_xml, std::string & error_out)
{
  urdf::Model model;
  if (!model.initString(urdf_xml)) {
    error_out = "Failed to parse URDF XML string";
    return false;
  }
  KDL::Tree tree;
  if (!kdl_parser::treeFromUrdfModel(model, tree)) {
    error_out = "Failed to construct KDL tree from URDF XML string";
    return false;
  }
  return init_from_tree(tree, model, error_out);
}

void TeleopKinematics::rebuild_chain_with_tcp()
{
  chain_ = base_chain_;
  const double tcp_norm =
    std::abs(cfg_.tcp_offset_xyz[0]) +
    std::abs(cfg_.tcp_offset_xyz[1]) +
    std::abs(cfg_.tcp_offset_xyz[2]);
  if (tcp_norm > 1e-9) {
    chain_.addSegment(
      KDL::Segment(
        "tcp_offset",
        KDL::Joint(KDL::Joint::None),
        KDL::Frame(
          KDL::Vector(
            cfg_.tcp_offset_xyz[0], cfg_.tcp_offset_xyz[1], cfg_.tcp_offset_xyz[2]))));
  }
  fk_solver_ = std::make_unique<KDL::ChainFkSolverPos_recursive>(chain_);
  jac_solver_ = std::make_unique<KDL::ChainJntToJacSolver>(chain_);
  reset_locks();
}

bool TeleopKinematics::init_from_tree(
  const KDL::Tree & tree,
  const urdf::Model & model,
  std::string & error_out)
{
  KDL::Chain chain;
  if (!tree.getChain(cfg_.base_link, cfg_.tip_link, chain)) {
    error_out = "KDL getChain failed from '" + cfg_.base_link + "' to '" + cfg_.tip_link + "'";
    return false;
  }

  if (chain.getNrOfJoints() != 6) {
    error_out = "Expected 6 movable joints in KDL chain, got " + std::to_string(chain.getNrOfJoints());
    return false;
  }

  int j_idx = 0;
  for (unsigned int s = 0; s < chain.getNrOfSegments(); ++s) {
    const auto & joint = chain.getSegment(s).getJoint();
    if (joint.getType() == KDL::Joint::None) {
      continue;
    }
    auto ujoint = model.getJoint(joint.getName());
    if (ujoint && ujoint->limits) {
      lower_(j_idx) = ujoint->limits->lower;
      upper_(j_idx) = ujoint->limits->upper;
      max_vel_(j_idx) = ujoint->limits->velocity > 0.0 ? ujoint->limits->velocity : 3.14;
    }
    j_idx += 1;
  }

  base_chain_ = chain;
  rebuild_chain_with_tcp();
  initialized_ = true;
  return true;
}

bool TeleopKinematics::compute_fk(
  const Eigen::Matrix<double, 6, 1> & q,
  Eigen::Vector3d & pos_out,
  Eigen::Matrix3d & rot_out) const
{
  if (!initialized_ || !fk_solver_) {
    return false;
  }
  KDL::JntArray q_kdl(6);
  for (int i = 0; i < 6; ++i) {
    q_kdl(i) = q(i);
  }
  KDL::Frame frame;
  if (fk_solver_->JntToCart(q_kdl, frame) < 0) {
    return false;
  }
  pos_out = Eigen::Vector3d(frame.p.x(), frame.p.y(), frame.p.z());
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      rot_out(r, c) = frame.M(r, c);
    }
  }
  return true;
}

bool TeleopKinematics::compute_jacobian(
  const Eigen::Matrix<double, 6, 1> & q,
  Eigen::Matrix<double, 6, 6> & jac_out) const
{
  if (!initialized_ || !jac_solver_) {
    return false;
  }
  KDL::JntArray q_kdl(6);
  for (int i = 0; i < 6; ++i) {
    q_kdl(i) = q(i);
  }
  KDL::Jacobian jac_kdl(6);
  if (jac_solver_->JntToJac(q_kdl, jac_kdl) < 0) {
    return false;
  }
  jac_out = jac_kdl.data;
  return true;
}

StepDiagnostics TeleopKinematics::compute_movej_step(
  const Eigen::Matrix<double, 6, 1> & q_cur,
  const Eigen::Matrix<double, 6, 1> & twist_user,
  double dt)
{
  StepDiagnostics diag;
  diag.q_next = q_cur;

  Eigen::Vector3d p_cur;
  Eigen::Matrix3d R_cur;
  if (!compute_fk(q_cur, p_cur, R_cur)) {
    return diag;
  }
  diag.p_cur = p_cur;
  diag.quat_cur = rot_to_quat(R_cur);
  diag.p_next = p_cur;
  diag.quat_next = diag.quat_cur;

  Eigen::Matrix<double, 6, 6> J;
  if (!compute_jacobian(q_cur, J)) {
    return diag;
  }

  Eigen::Vector3d v_user = twist_user.head<3>();
  Eigen::Vector3d w_user = twist_user.tail<3>();
  const bool tool_mode = (cfg_.control_frame == "tool");
  if (tool_mode) {
    v_user = R_cur * v_user;
    w_user = R_cur * w_user;
  }

  Eigen::Vector3d v_cmd = Eigen::Vector3d::Zero();
  if (!tool_mode) {
    for (int i = 0; i < 3; ++i) {
      if (std::abs(v_user(i)) < 1e-9) {
        if (!pos_locked_[static_cast<std::size_t>(i)]) {
          // Lock strictly at current position: never jump upward autonomously if below min_z_m.
          p_lock_(i) = p_cur(i);
          pos_locked_[static_cast<std::size_t>(i)] = true;
        }
        const double err = p_lock_(i) - p_cur(i);
        v_cmd(i) = std::clamp(cfg_.kp_pos_lock * err, -cfg_.max_lock_vel_m_s, cfg_.max_lock_vel_m_s);
      } else {
        pos_locked_[static_cast<std::size_t>(i)] = false;
        v_cmd(i) = v_user(i);
      }
    }
  } else {
    if (v_user.norm() < 1e-9) {
      if (!(pos_locked_[0] && pos_locked_[1] && pos_locked_[2])) {
        // Lock strictly at current position: never jump upward autonomously if below min_z_m.
        p_lock_ = p_cur;
        pos_locked_ = {true, true, true};
      }
      v_cmd = clamp_vec_norm(cfg_.kp_pos_lock * (p_lock_ - p_cur), cfg_.max_lock_vel_m_s);
    } else {
      pos_locked_ = {false, false, false};
      v_cmd = v_user;
    }
  }

  Eigen::Vector3d w_cmd = Eigen::Vector3d::Zero();
  if (w_user.norm() < 1e-9) {
    if (!rot_locked_) {
      r_lock_ = R_cur;
      rot_locked_ = true;
    }
    const Eigen::Matrix3d R_err = r_lock_ * R_cur.transpose();
    const Eigen::AngleAxisd aa(R_err);
    w_cmd = clamp_vec_norm(cfg_.kp_rot_lock * aa.angle() * aa.axis(), cfg_.max_lock_ang_rad_s);
  } else {
    rot_locked_ = false;
    w_cmd = w_user;
  }

  // Z-axis table anti-collision soft limit: only block downward motion, never jump upward.
  if (v_cmd.z() < 0.0) {
    if (p_cur.z() <= cfg_.min_z_m) {
      v_cmd.z() = 0.0;
      diag.z_limit_hit = true;
    } else if (dt > 0.0 && (p_cur.z() + v_cmd.z() * dt) < cfg_.min_z_m) {
      v_cmd.z() = (cfg_.min_z_m - p_cur.z()) / dt;
      diag.z_limit_hit = true;
    }
  }

  // Per-tick Cartesian & angular step safety clamp (proportional, preserves axis direction)
  if (dt > 0.0) {
    const double lin_step = v_cmd.norm() * dt;
    if (lin_step > cfg_.max_cartesian_step_m && lin_step > 1e-12) {
      v_cmd *= (cfg_.max_cartesian_step_m / lin_step);
    }
    const double ang_step = w_cmd.norm() * dt;
    if (ang_step > cfg_.max_angular_step_rad && ang_step > 1e-12) {
      w_cmd *= (cfg_.max_angular_step_rad / ang_step);
    }
  }

  diag.v_cmd.head<3>() = v_cmd;
  diag.v_cmd.tail<3>() = w_cmd;

  const double sigma_stop = (std::isfinite(cfg_.sigma_stop) && cfg_.sigma_stop > 0.0)
                              ? cfg_.sigma_stop
                              : 0.015;
  const double sigma_warn = (std::isfinite(cfg_.sigma_warn) && cfg_.sigma_warn > sigma_stop)
                              ? cfg_.sigma_warn
                              : std::max(0.05, sigma_stop + 1e-3);

  Eigen::JacobiSVD<Eigen::Matrix<double, 6, 6>> svd(J, Eigen::ComputeFullU | Eigen::ComputeFullV);
  const auto & svals = svd.singularValues();
  diag.sigma_min = svals(5);

  if (diag.sigma_min <= sigma_stop) {
    diag.singularity_hit = true;
    // Allow operator to back out via damped least-squares ONLY if it increases sigma_min.
    const double lam = std::max(0.02, sigma_warn);
    Eigen::Matrix<double, 6, 1> dls_s;
    for (int i = 0; i < 6; ++i) {
      const double s = svals(i);
      dls_s(i) = s / (s * s + lam * lam);
    }
    Eigen::Matrix<double, 6, 1> q_dot_cand =
      svd.matrixV() * (dls_s.asDiagonal() * (svd.matrixU().transpose() * diag.v_cmd));
    const double probe_dt = (dt > 0.0) ? std::min(dt, 0.02) : 0.02;
    Eigen::Matrix<double, 6, 1> dq_probe = q_dot_cand * probe_dt;
    const double probe_inf = dq_probe.cwiseAbs().maxCoeff();
    if (probe_inf > 0.02) {
      dq_probe *= (0.02 / probe_inf);
    }
    Eigen::Matrix<double, 6, 6> J_probe;
    bool escape_allowed = false;
    if (probe_inf > 1e-7 && compute_jacobian(q_cur + dq_probe, J_probe)) {
      Eigen::JacobiSVD<Eigen::Matrix<double, 6, 6>> svd_probe(J_probe);
      if (svd_probe.singularValues()(5) > diag.sigma_min + 1e-6) {
        escape_allowed = true;
      }
    }
    if (!escape_allowed) {
      diag.scale_sing = 0.0;
      return diag;
    }
    diag.scale_sing = 0.25;
    diag.q_dot = q_dot_cand * diag.scale_sing;
  } else {
    double lam = 0.0;
    if (diag.sigma_min < sigma_warn) {
      diag.scale_sing =
        std::clamp((diag.sigma_min - sigma_stop) / (sigma_warn - sigma_stop), 0.0, 1.0);
      lam = 0.005 * (1.0 - diag.scale_sing);
    }
    Eigen::Matrix<double, 6, 1> inv_s;
    for (int i = 0; i < 6; ++i) {
      const double s = svals(i);
      inv_s(i) = (lam > 0.0) ? (s / (s * s + lam * lam)) : (1.0 / s);
    }
    const Eigen::Matrix<double, 6, 1> v_scaled = diag.v_cmd * diag.scale_sing;
    diag.q_dot =
      svd.matrixV() * (inv_s.asDiagonal() * (svd.matrixU().transpose() * v_scaled));
  }

  // Uniform joint velocity limit scaling
  double scale_vel = 1.0;
  for (int i = 0; i < 6; ++i) {
    const double abs_qd = std::abs(diag.q_dot(i));
    if (abs_qd > max_vel_(i) && abs_qd > 1e-12) {
      scale_vel = std::min(scale_vel, max_vel_(i) / abs_qd);
    }
  }
  diag.scale_vel = scale_vel;

  const Eigen::Matrix<double, 6, 1> dq = diag.q_dot * (scale_vel * std::max(0.0, dt));

  // Uniform joint position limit scaling: never clamp a single joint independently!
  double scale_pos = 1.0;
  for (int i = 0; i < 6; ++i) {
    const double eff_low = lower_(i) + cfg_.joint_limit_margin_rad;
    const double eff_high = upper_(i) - cfg_.joint_limit_margin_rad;
    if (dq(i) > 1e-12) {
      const double avail = eff_high - q_cur(i);
      if (avail <= 0.0) {
        scale_pos = 0.0;
        diag.joint_limit_hit = true;
        diag.limiting_joint = i;
        break;
      }
      if (dq(i) > avail) {
        const double ratio = avail / dq(i);
        if (ratio < scale_pos) {
          scale_pos = ratio;
          diag.joint_limit_hit = true;
          diag.limiting_joint = i;
        }
      }
    } else if (dq(i) < -1e-12) {
      const double avail = q_cur(i) - eff_low;
      if (avail <= 0.0) {
        scale_pos = 0.0;
        diag.joint_limit_hit = true;
        diag.limiting_joint = i;
        break;
      }
      if (-dq(i) > avail) {
        const double ratio = avail / (-dq(i));
        if (ratio < scale_pos) {
          scale_pos = ratio;
          diag.joint_limit_hit = true;
          diag.limiting_joint = i;
        }
      }
    }
  }

  diag.scale_pos = scale_pos;
  diag.dq_final = dq * scale_pos;
  diag.q_next = q_cur + diag.dq_final;

  Eigen::Vector3d p_next;
  Eigen::Matrix3d R_next;
  if (compute_fk(diag.q_next, p_next, R_next)) {
    diag.p_next = p_next;
    diag.quat_next = rot_to_quat(R_next);
  }
  return diag;
}

StepDiagnostics TeleopKinematics::compute_movep_step(
  const Eigen::Vector3d & p_actual,
  const Eigen::Quaterniond & quat_actual,
  const Eigen::Vector3d & p_ref_prev,
  const Eigen::Quaterniond & quat_ref_prev,
  bool has_prev_ref,
  const Eigen::Matrix<double, 6, 1> & twist_user,
  double dt)
{
  StepDiagnostics diag;
  const Eigen::Vector3d p_base = has_prev_ref ? p_ref_prev : p_actual;
  const Eigen::Quaterniond q_base =
    (has_prev_ref ? quat_ref_prev : quat_actual).normalized();
  const Eigen::Matrix3d R_base = q_base.toRotationMatrix();

  diag.p_cur = p_actual;
  diag.quat_cur = quat_actual.normalized();

  Eigen::Vector3d v_cmd = twist_user.head<3>();
  Eigen::Vector3d w_cmd = twist_user.tail<3>();
  if (cfg_.control_frame == "tool") {
    v_cmd = R_base * v_cmd;
    w_cmd = R_base * w_cmd;
  }

  // Never jump upward autonomously if already below min_z_m; only block downward motion.
  const double z_floor = std::min(p_base.z(), cfg_.min_z_m);
  if (v_cmd.z() < 0.0) {
    if (p_base.z() <= cfg_.min_z_m) {
      v_cmd.z() = 0.0;
      diag.z_limit_hit = true;
    } else if (dt > 0.0 && (p_base.z() + v_cmd.z() * dt) < cfg_.min_z_m) {
      v_cmd.z() = (cfg_.min_z_m - p_base.z()) / dt;
      diag.z_limit_hit = true;
    }
  }

  Eigen::Vector3d dp = v_cmd * std::max(0.0, dt);
  dp = clamp_vec_norm(dp, cfg_.max_cartesian_step_m);
  Eigen::Vector3d p_next = p_base + dp;
  p_next.z() = std::max(p_next.z(), z_floor);

  // Anti-windup against actual robot pose
  const Eigen::Vector3d lead = p_next - p_actual;
  if (lead.norm() > 0.03) {
    p_next = p_actual + lead * (0.03 / lead.norm());
    p_next.z() = std::max(p_next.z(), std::min(p_actual.z(), z_floor));
  }

  Eigen::Vector3d dw = w_cmd * std::max(0.0, dt);
  dw = clamp_vec_norm(dw, cfg_.max_angular_step_rad);
  const double theta = dw.norm();
  Eigen::Quaterniond dq_rot = Eigen::Quaterniond::Identity();
  if (theta > 1e-12) {
    dq_rot = Eigen::Quaterniond(Eigen::AngleAxisd(theta, dw / theta));
  }
  Eigen::Quaterniond q_next = (dq_rot * q_base).normalized();

  diag.v_cmd.head<3>() = v_cmd;
  diag.v_cmd.tail<3>() = w_cmd;
  diag.p_next = p_next;
  diag.quat_next = q_next;
  return diag;
}

}  // namespace rm_spacemouse_teleop
