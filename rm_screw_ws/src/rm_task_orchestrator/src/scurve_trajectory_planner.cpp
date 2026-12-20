#include "rm_task_orchestrator/scurve_trajectory_planner.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <map>
#include <memory>
#include <set>
#include <sstream>

#include <Eigen/SVD>
#include <kdl/frames.hpp>
#include <kdl/jacobian.hpp>
#include <kdl/jntarray.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <ruckig/ruckig.hpp>
#include <yaml-cpp/yaml.h>

namespace fs = std::filesystem;

namespace rm_task_orchestrator
{

namespace
{

std::string format_iso_local_now()
{
  const auto now = std::chrono::system_clock::now();
  const std::time_t tt = std::chrono::system_clock::to_time_t(now);
  std::tm local_tm{};
  localtime_r(&tt, &local_tm);
  char buf[64];
  std::strftime(buf, sizeof(buf), "%Y-%m-%dT%H:%M:%S%z", &local_tm);
  std::string s(buf);
  if (s.size() >= 5) {
    s.insert(s.size() - 2, ":");
  }
  return s;
}

std::string sanitize_csv_field(const std::string & s)
{
  std::string out;
  out.reserve(s.size());
  for (char ch : s) {
    if (ch == ',' || ch == '\r' || ch == '\n') {
      out.push_back('_');
    } else {
      out.push_back(ch);
    }
  }
  return out;
}

void strip_trailing_cr(std::string & s)
{
  while (!s.empty() && s.back() == '\r') {
    s.pop_back();
  }
}

bool parse_strict_double(const std::string & tok, double & out)
{
  try {
    std::size_t idx = 0;
    out = std::stod(tok, &idx);
    if (idx == 0 || !std::isfinite(out)) {
      return false;
    }
    while (idx < tok.size() && std::isspace(static_cast<unsigned char>(tok[idx]))) {
      ++idx;
    }
    return idx == tok.size();
  } catch (const std::exception &) {
    return false;
  }
}

bool parse_strict_int(const std::string & tok, int & out)
{
  try {
    std::size_t idx = 0;
    out = std::stoi(tok, &idx);
    if (idx == 0) {
      return false;
    }
    while (idx < tok.size() && std::isspace(static_cast<unsigned char>(tok[idx]))) {
      ++idx;
    }
    return idx == tok.size();
  } catch (const std::exception &) {
    return false;
  }
}

double point_to_segment_distance(
  const Eigen::Vector3d & p,
  const Eigen::Vector3d & a,
  const Eigen::Vector3d & b)
{
  const Eigen::Vector3d ab = b - a;
  const double len2 = ab.squaredNorm();
  if (len2 < 1e-12) {
    return (p - a).norm();
  }
  const double t = std::clamp((p - a).dot(ab) / len2, 0.0, 1.0);
  return (p - (a + t * ab)).norm();
}

Eigen::Matrix3d skew_symmetric(const Eigen::Vector3d & r)
{
  Eigen::Matrix3d S;
  S <<   0.0, -r.z(),  r.y(),
       r.z(),    0.0, -r.x(),
      -r.y(),  r.x(),    0.0;
  return S;
}

}  // namespace

std::string sanitize_folder_name(const std::string & name)
{
  std::string out;
  bool last_underscore = false;
  for (unsigned char ch : name) {
    if (std::isalnum(ch) || ch == '-' || ch == '_') {
      out.push_back(static_cast<char>(ch));
      last_underscore = false;
    } else if (!std::isspace(ch) || !out.empty()) {
      if (!last_underscore && !out.empty()) {
        out.push_back('_');
        last_underscore = true;
      }
    }
  }
  while (!out.empty() && out.front() == '_') {
    out.erase(out.begin());
  }
  while (!out.empty() && out.back() == '_') {
    out.pop_back();
  }
  return out;
}

std::string expand_user_path(const std::string & path)
{
  if (path.empty()) {
    return ".";
  }
  std::string expanded = path;
  if (path[0] == '~' && (path.size() == 1 || path[1] == '/')) {
    const char * home = std::getenv("HOME");
    if (home != nullptr && home[0] != '\0') {
      expanded = std::string(home) + path.substr(1);
    }
  }
  std::error_code ec;
  fs::path abs_path = fs::weakly_canonical(fs::path(expanded), ec);
  if (ec) {
    return fs::absolute(fs::path(expanded)).lexically_normal().string();
  }
  return abs_path.string();
}

std::string build_flat_trajectory_dir(
  const std::string & output_root,
  const std::string & clean_name,
  std::chrono::system_clock::time_point tp)
{
  const std::time_t tt = std::chrono::system_clock::to_time_t(tp);
  std::tm local_tm{};
  localtime_r(&tt, &local_tm);
  char stamp_buf[32];
  std::strftime(stamp_buf, sizeof(stamp_buf), "%Y-%m-%d_%H-%M-%S", &local_tm);

  std::string folder_name(stamp_buf);
  if (!clean_name.empty()) {
    folder_name += "_" + clean_name;
  }

  fs::path base = fs::path(output_root) / folder_name;
  if (!fs::exists(base)) {
    return base.string();
  }

  const auto ms =
    std::chrono::duration_cast<std::chrono::milliseconds>(tp.time_since_epoch()).count() % 1000;
  for (int attempt = 0; attempt < 1000; ++attempt) {
    std::ostringstream oss;
    oss << folder_name << "_" << std::setw(3) << std::setfill('0') << ((ms + attempt) % 1000);
    fs::path candidate = fs::path(output_root) / oss.str();
    if (!fs::exists(candidate)) {
      return candidate.string();
    }
  }
  return base.string();
}

Eigen::Vector3d SCurveTrajectoryPlanner::default_tcp_offset_for_profile(const std::string & profile)
{
  // Real measured TCP offsets along flange +Z (meters).
  if (profile == "empty_quicklink") {
    return Eigen::Vector3d(0.0, 0.0, 0.073);
  }
  if (profile == "suction_evs01") {
    return Eigen::Vector3d(0.0, 0.0, 0.258);
  }
  if (profile == "gripper_90d") {
    return Eigen::Vector3d(0.0, 0.0, 0.318);
  }
  if (profile == "screwdriver") {
    return Eigen::Vector3d(0.0, 0.0, 0.253);
  }
  return Eigen::Vector3d::Zero();
}

SCurveTrajectoryPlanner::SCurveTrajectoryPlanner(const PlannerLimits & limits)
: limits_(limits)
{
}

bool SCurveTrajectoryPlanner::load_urdf_file(const std::string & urdf_path, std::string & error_out)
{
  urdf::Model model;
  if (!model.initFile(urdf_path)) {
    error_out = "Failed to parse URDF: " + urdf_path;
    return false;
  }
  KDL::Tree tree;
  if (!kdl_parser::treeFromUrdfModel(model, tree)) {
    error_out = "Failed to construct KDL tree from URDF: " + urdf_path;
    return false;
  }
  KDL::Chain chain;
  if (!tree.getChain(limits_.base_link, limits_.tip_link, chain)) {
    error_out = "KDL getChain failed from '" + limits_.base_link + "' to '" + limits_.tip_link + "'";
    return false;
  }
  if (chain.getNrOfJoints() != 6) {
    error_out = "Expected 6 joints, got " + std::to_string(chain.getNrOfJoints());
    return false;
  }

  int j_idx = 0;
  for (unsigned int s = 0; s < chain.getNrOfSegments(); ++s) {
    const auto & jnt = chain.getSegment(s).getJoint();
    if (jnt.getType() == KDL::Joint::None) {
      continue;
    }
    auto ujoint = model.getJoint(jnt.getName());
    if (ujoint && ujoint->limits) {
      urdf_lower_[static_cast<std::size_t>(j_idx)] = ujoint->limits->lower;
      urdf_upper_[static_cast<std::size_t>(j_idx)] = ujoint->limits->upper;
      urdf_max_vel_[static_cast<std::size_t>(j_idx)] =
        ujoint->limits->velocity > 0.0 ? ujoint->limits->velocity : 3.14;
    }
    ++j_idx;
  }

  chain_ = chain;
  fk_solver_ = std::make_unique<KDL::ChainFkSolverPos_recursive>(chain_);
  jac_solver_ = std::make_unique<KDL::ChainJntToJacSolver>(chain_);
  initialized_ = true;
  return true;
}

bool SCurveTrajectoryPlanner::compute_fk(
  const std::array<double, 6> & q,
  Eigen::Vector3d & pos_out,
  Eigen::Quaterniond & quat_out) const
{
  if (!initialized_ || !fk_solver_) {
    return false;
  }
  KDL::JntArray q_kdl(6);
  for (int i = 0; i < 6; ++i) {
    q_kdl(i) = q[static_cast<std::size_t>(i)];
  }
  KDL::Frame frame;
  if (fk_solver_->JntToCart(q_kdl, frame) < 0) {
    return false;
  }
  Eigen::Matrix3d R;
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      R(r, c) = frame.M(r, c);
    }
  }
  const Eigen::Vector3d p_flange(frame.p.x(), frame.p.y(), frame.p.z());
  pos_out = p_flange + R * limits_.tcp_offset_xyz;
  quat_out = Eigen::Quaterniond(R).normalized();
  return true;
}

bool SCurveTrajectoryPlanner::compute_jacobian(
  const std::array<double, 6> & q,
  Eigen::Matrix<double, 6, 6> & jac_out) const
{
  if (!initialized_ || !jac_solver_ || !fk_solver_) {
    return false;
  }
  KDL::JntArray q_kdl(6);
  for (int i = 0; i < 6; ++i) {
    q_kdl(i) = q[static_cast<std::size_t>(i)];
  }
  KDL::Jacobian jac_kdl(6);
  if (jac_solver_->JntToJac(q_kdl, jac_kdl) < 0) {
    return false;
  }
  jac_out = jac_kdl.data;

  // Transform flange linear Jacobian to TCP tip: J_v_tcp = J_v_flange - [R_tip * tcp]_x * J_w
  if (limits_.tcp_offset_xyz.squaredNorm() > 1e-18) {
    KDL::Frame frame;
    if (fk_solver_->JntToCart(q_kdl, frame) < 0) {
      return false;
    }
    Eigen::Matrix3d R_tip;
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) {
        R_tip(r, c) = frame.M(r, c);
      }
    }
    const Eigen::Vector3d r_base = R_tip * limits_.tcp_offset_xyz;
    jac_out.topRows<3>() -= skew_symmetric(r_base) * jac_out.bottomRows<3>();
  }
  return true;
}

bool SCurveTrajectoryPlanner::compute_link_clearance(
  const std::array<double, 6> & q,
  double & min_clearance_z_out,
  Eigen::Vector3d & tool_tip_out) const
{
  if (!initialized_ || !fk_solver_) {
    return false;
  }
  KDL::JntArray q_kdl(6);
  for (int i = 0; i < 6; ++i) {
    q_kdl(i) = q[static_cast<std::size_t>(i)];
  }

  double min_z = 1e9;
  KDL::Frame frame_tip;
  const unsigned int n_seg = chain_.getNrOfSegments();
  // Segments 3..n_seg correspond to elbow (Link3), forearm/wrist (Link4/5), and flange (Link6).
  const unsigned int start_seg = (n_seg >= 3) ? 3u : 1u;
  for (unsigned int s = start_seg; s <= n_seg; ++s) {
    KDL::Frame seg_frame;
    if (fk_solver_->JntToCart(q_kdl, seg_frame, static_cast<int>(s)) < 0) {
      return false;
    }
    min_z = std::min(min_z, seg_frame.p.z());
    if (s == n_seg) {
      frame_tip = seg_frame;
    }
  }

  Eigen::Matrix3d R_tip;
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      R_tip(r, c) = frame_tip.M(r, c);
    }
  }
  const Eigen::Vector3d p_flange(frame_tip.p.x(), frame_tip.p.y(), frame_tip.p.z());
  tool_tip_out = p_flange + R_tip * limits_.tcp_offset_xyz;
  min_z = std::min(min_z, tool_tip_out.z());
  min_clearance_z_out = min_z;
  return true;
}

bool SCurveTrajectoryPlanner::check_joint_limits(
  const std::array<double, 6> & q,
  double margin_rad,
  std::string & error_out) const
{
  for (std::size_t j = 0; j < 6; ++j) {
    if (!std::isfinite(q[j])) {
      error_out = "Joint " + std::to_string(j + 1) + " is non-finite";
      return false;
    }
    if (q[j] < urdf_lower_[j] + margin_rad || q[j] > urdf_upper_[j] - margin_rad) {
      std::ostringstream oss;
      oss << std::fixed << std::setprecision(4)
          << "Joint " << (j + 1) << " value " << q[j] << " rad violates limits ["
          << (urdf_lower_[j] + margin_rad) << ", " << (urdf_upper_[j] - margin_rad) << "]";
      error_out = oss.str();
      return false;
    }
  }
  return true;
}

bool SCurveTrajectoryPlanner::validate_trajectory_limits(
  const PlannedTrajectory & traj,
  std::string & error_out) const
{
  if (!initialized_) {
    error_out = "Planner URDF not loaded";
    return false;
  }
  if (traj.samples.empty()) {
    error_out = "Trajectory has no samples";
    return false;
  }
  for (std::size_t k = 0; k < traj.samples.size(); ++k) {
    const auto & s = traj.samples[k];
    std::string jerr;
    // Allow tiny floating-point tolerance against hard URDF limits on saved CSVs.
    if (!check_joint_limits(s.q, 0.0, jerr)) {
      error_out = "Sample " + std::to_string(k) + ": " + jerr;
      return false;
    }
    if (limits_.enable_safety_height_guard) {
      double cz = 0.0;
      Eigen::Vector3d tip;
      if (!compute_link_clearance(s.q, cz, tip)) {
        error_out = "Failed clearance FK on sample " + std::to_string(k);
        return false;
      }
      if (cz < limits_.min_safe_z_m - 1e-4) {
        std::ostringstream oss;
        oss << std::fixed << std::setprecision(4)
            << "Sample " << k << " violates min_safe_z_m: clearance="
            << cz << "m (tool=" << limits_.tool_profile
            << ", tip_z=" << tip.z() << "m) < limit=" << limits_.min_safe_z_m << "m";
        error_out = oss.str();
        return false;
      }
    }
  }
  return true;
}

bool SCurveTrajectoryPlanner::solve_vertical_offset_pose(
  const std::array<double, 6> & q_ref,
  double dz_m,
  std::array<double, 6> & q_out,
  std::string & error_out) const
{
  error_out.clear();
  if (!initialized_) {
    error_out = "Planner URDF/KDL model not initialized";
    return false;
  }
  for (std::size_t j = 0; j < 6; ++j) {
    if (!std::isfinite(q_ref[j])) {
      error_out = "Reference joint " + std::to_string(j + 1) + " is non-finite";
      return false;
    }
  }
  if (!std::isfinite(dz_m) || std::abs(dz_m) > 0.35) {
    error_out = "Vertical offset dz_m must be finite and within [-0.35, 0.35] m";
    return false;
  }

  Eigen::Vector3d p_ref;
  Eigen::Quaterniond quat_ref;
  if (!compute_fk(q_ref, p_ref, quat_ref)) {
    error_out = "FK failed for reference pose";
    return false;
  }
  quat_ref.normalize();

  if (std::abs(dz_m) < 1e-6) {
    if (!check_joint_limits(q_ref, limits_.joint_limit_margin_rad, error_out)) {
      return false;
    }
    if (limits_.enable_safety_height_guard) {
      double cz = 0.0;
      Eigen::Vector3d tip;
      if (!compute_link_clearance(q_ref, cz, tip) || cz < limits_.min_safe_z_m - 1e-4) {
        std::ostringstream oss;
        oss << std::fixed << std::setprecision(4)
            << "Pose violates min_safe_z_m: clearance=" << cz
            << "m < " << limits_.min_safe_z_m << "m";
        error_out = oss.str();
        return false;
      }
    }
    q_out = q_ref;
    return true;
  }

  const Eigen::Vector3d p_target = p_ref + Eigen::Vector3d(0.0, 0.0, dz_m);
  const int n_steps = std::max(4, static_cast<int>(std::ceil(std::abs(dz_m) / 0.005)));
  std::array<double, 6> q_iter = q_ref;

  for (int st = 1; st <= n_steps; ++st) {
    const double alpha = static_cast<double>(st) / static_cast<double>(n_steps);
    const Eigen::Vector3d p_des = p_ref + Eigen::Vector3d(0.0, 0.0, dz_m * alpha);
    const Eigen::Quaterniond quat_des = quat_ref;

    for (int it = 0; it < 20; ++it) {
      Eigen::Vector3d p_fk;
      Eigen::Quaterniond q_fk;
      if (!compute_fk(q_iter, p_fk, q_fk)) {
        error_out = "FK failed during vertical offset IK";
        return false;
      }
      const Eigen::Vector3d dp = p_des - p_fk;
      const Eigen::Matrix3d dR = quat_des.toRotationMatrix() * q_fk.toRotationMatrix().transpose();
      const Eigen::AngleAxisd aa(dR);
      Eigen::Matrix<double, 6, 1> err6;
      err6.head<3>() = dp;
      err6.tail<3>() = aa.angle() * aa.axis();
      if (err6.norm() < 1e-7) {
        break;
      }
      Eigen::Matrix<double, 6, 6> J;
      if (!compute_jacobian(q_iter, J)) {
        error_out = "Jacobian failed during vertical offset IK";
        return false;
      }
      Eigen::JacobiSVD<Eigen::Matrix<double, 6, 6>> svd(J);
      const double sigma_min = svd.singularValues()(5);
      const double lam = (sigma_min < 0.03)
                           ? (0.025 * (1.0 - sigma_min / 0.03) + 0.002)
                           : 0.002;
      const Eigen::Matrix<double, 6, 6> JJt =
        J * J.transpose() + (lam * lam) * Eigen::Matrix<double, 6, 6>::Identity();
      Eigen::Matrix<double, 6, 1> dq = J.transpose() * JJt.ldlt().solve(err6);
      const double step_inf = dq.lpNorm<Eigen::Infinity>();
      if (step_inf > 0.12) {
        dq *= (0.12 / step_inf);
      }
      for (std::size_t j = 0; j < 6; ++j) {
        q_iter[j] = std::clamp(
          q_iter[j] + dq(static_cast<int>(j)),
          urdf_lower_[j] + limits_.joint_limit_margin_rad,
          urdf_upper_[j] - limits_.joint_limit_margin_rad);
      }
    }
  }

  Eigen::Vector3d p_final;
  Eigen::Quaterniond q_final;
  if (!compute_fk(q_iter, p_final, q_final)) {
    error_out = "Final FK failed for vertical offset pose";
    return false;
  }
  const double pos_err_m = (p_final - p_target).norm();
  const double rot_err_deg =
    std::abs(Eigen::AngleAxisd(q_final.toRotationMatrix() * quat_ref.toRotationMatrix().transpose()).angle()) *
    180.0 / M_PI;
  if (pos_err_m > 0.002) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(2)
        << "Vertical offset IK position error too large: " << (pos_err_m * 1000.0)
        << " mm (limit 2.00 mm, dz=" << (dz_m * 1000.0) << " mm)";
    error_out = oss.str();
    return false;
  }
  if (rot_err_deg > 2.0) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(2)
        << "Vertical offset IK orientation error too large: " << rot_err_deg
        << " deg (limit 2.00 deg, dz=" << (dz_m * 1000.0) << " mm)";
    error_out = oss.str();
    return false;
  }
  if (!check_joint_limits(q_iter, limits_.joint_limit_margin_rad, error_out)) {
    return false;
  }
  if (limits_.enable_safety_height_guard) {
    double cz = 0.0;
    Eigen::Vector3d tip;
    if (!compute_link_clearance(q_iter, cz, tip) || cz < limits_.min_safe_z_m - 1e-4) {
      std::ostringstream oss;
      oss << std::fixed << std::setprecision(4)
          << "Vertical offset pose violates min_safe_z_m: clearance=" << cz
          << "m < " << limits_.min_safe_z_m << "m";
      error_out = oss.str();
      return false;
    }
  }

  q_out = q_iter;
  return true;
}

bool SCurveTrajectoryPlanner::build_safe_arch_waypoint(
  const TaughtWaypoint & wp_a,
  const TaughtWaypoint & wp_b,
  double z_goal_m,
  bool stop_at_arch,
  TaughtWaypoint & wp_arch_out) const
{
  std::array<double, 6> q_arch{};
  for (std::size_t j = 0; j < 6; ++j) {
    q_arch[j] = 0.5 * (wp_a.q[j] + wp_b.q[j]);
  }

  // First attempt DLS Cartesian lift around midpoint XY toward z_goal_m
  const Eigen::Vector3d xy_mid = 0.5 * (wp_a.pos + wp_b.pos);
  for (int it = 0; it < 35; ++it) {
    double min_z = 0.0;
    Eigen::Vector3d tip;
    if (!compute_link_clearance(q_arch, min_z, tip)) {
      break;
    }
    if (min_z >= z_goal_m) {
      break;
    }
    Eigen::Vector3d p_tcp;
    Eigen::Quaterniond q_tcp;
    compute_fk(q_arch, p_tcp, q_tcp);
    Eigen::Matrix<double, 6, 1> err6 = Eigen::Matrix<double, 6, 1>::Zero();
    err6(0) = 0.35 * (xy_mid.x() - p_tcp.x());
    err6(1) = 0.35 * (xy_mid.y() - p_tcp.y());
    err6(2) = (z_goal_m - min_z) + 0.02;
    Eigen::Matrix<double, 6, 6> J;
    if (!compute_jacobian(q_arch, J)) {
      break;
    }
    const double lam = 0.06;
    const Eigen::Matrix<double, 6, 6> JJt =
      J * J.transpose() + (lam * lam) * Eigen::Matrix<double, 6, 6>::Identity();
    Eigen::Matrix<double, 6, 1> dq = J.transpose() * JJt.ldlt().solve(err6);
    const double nm = dq.lpNorm<Eigen::Infinity>();
    if (nm > 0.12) {
      dq *= (0.12 / nm);
    }
    for (std::size_t j = 0; j < 6; ++j) {
      q_arch[j] = std::clamp(
        q_arch[j] + dq(static_cast<int>(j)),
        urdf_lower_[j] + limits_.joint_limit_margin_rad + 0.005,
        urdf_upper_[j] - limits_.joint_limit_margin_rad - 0.005);
    }
  }

  // Deterministic shoulder/elbow lift fallback if DLS stopped below z_goal_m (e.g., near wrist flip)
  for (int step = 0; step < 30; ++step) {
    double min_z = 0.0;
    Eigen::Vector3d tip;
    if (!compute_link_clearance(q_arch, min_z, tip) || min_z >= z_goal_m) {
      break;
    }
    q_arch[1] = q_arch[1] * 0.86;  // Pull shoulder pitch toward upright (0.0 rad)
    q_arch[2] = q_arch[2] + 0.12 * (0.90 - q_arch[2]);
    if (std::abs(q_arch[4]) > 1.8) {
      const double target_j5 = std::copysign(1.2, q_arch[4]);
      q_arch[4] = q_arch[4] + 0.10 * (target_j5 - q_arch[4]);
    }
    for (std::size_t j = 0; j < 6; ++j) {
      q_arch[j] = std::clamp(
        q_arch[j],
        urdf_lower_[j] + limits_.joint_limit_margin_rad + 0.005,
        urdf_upper_[j] - limits_.joint_limit_margin_rad - 0.005);
    }
  }

  wp_arch_out = TaughtWaypoint{};
  wp_arch_out.name = wp_a.name + "_auto_arch";
  wp_arch_out.role = "auto_arch";
  wp_arch_out.motion_type = "joint_scurve";
  wp_arch_out.stop_at_point = stop_at_arch;
  wp_arch_out.q = q_arch;
  compute_fk(q_arch, wp_arch_out.pos, wp_arch_out.quat);
  return true;
}

bool SCurveTrajectoryPlanner::plan_point_to_point(
  const std::array<double, 6> & q_start,
  const std::array<double, 6> & q_end,
  double dt_s,
  double speed_scale,
  PlannedTrajectory & traj_out,
  std::string & error_out) const
{
  TaughtWaypoint w0;
  w0.name = "start";
  w0.role = "start";
  w0.motion_type = "joint_scurve";
  w0.stop_at_point = true;
  w0.q = q_start;
  if (initialized_) {
    compute_fk(q_start, w0.pos, w0.quat);
  }

  TaughtWaypoint w1;
  w1.name = "end";
  w1.role = "end";
  w1.motion_type = "joint_scurve";
  w1.stop_at_point = true;
  w1.q = q_end;
  if (initialized_) {
    compute_fk(q_end, w1.pos, w1.quat);
  }

  return plan_trajectory({w0, w1}, dt_s, speed_scale, traj_out, error_out);
}

bool SCurveTrajectoryPlanner::plan_return_to_start(
  const std::array<double, 6> & q_start,
  const std::array<double, 6> & q_end,
  double dt_s,
  double speed_scale,
  PlannedTrajectory & traj_out,
  std::string & error_out) const
{
  if (!initialized_) {
    error_out = "Planner URDF not loaded";
    return false;
  }

  // First try normal safe planning
  if (plan_point_to_point(q_start, q_end, dt_s, speed_scale, traj_out, error_out)) {
    return true;
  }

  // If safety guard blocked q_start due to a minor min_safe_z_m dip, lift directly out first.
  if (!limits_.enable_safety_height_guard) {
    return false;
  }
  std::string jerr;
  if (!check_joint_limits(q_start, 0.0, jerr) || !check_joint_limits(q_end, limits_.joint_limit_margin_rad, jerr)) {
    return false;
  }
  double z_start = 0.0, z_end = 0.0;
  Eigen::Vector3d tip_s, tip_e;
  if (!compute_link_clearance(q_start, z_start, tip_s) ||
      !compute_link_clearance(q_end, z_end, tip_e))
  {
    return false;
  }
  if (z_start >= limits_.min_safe_z_m - 1e-4) {
    // q_start wasn't the cause of failure.
    return false;
  }

  // Compute safe lift-out waypoint above q_start.
  TaughtWaypoint wp_s;
  wp_s.name = "return_start_cur";
  wp_s.role = "start";
  wp_s.motion_type = "joint_scurve";
  wp_s.stop_at_point = true;
  wp_s.q = q_start;
  compute_fk(q_start, wp_s.pos, wp_s.quat);

  const double z_goal = std::max(limits_.safe_arch_z_m, limits_.min_safe_z_m + 0.08);
  TaughtWaypoint wp_lift;
  build_safe_arch_waypoint(wp_s, wp_s, z_goal, true, wp_lift);

  double z_lift = 0.0;
  Eigen::Vector3d tip_l;
  if (!compute_link_clearance(wp_lift.q, z_lift, tip_l) || z_lift < limits_.min_safe_z_m) {
    error_out = "Unable to compute safe lift-out pose from dipping current state";
    return false;
  }

  // Plan lift leg directly with Ruckig<6>, verifying clearance does not dip below z_start - 0.005m.
  const double scale = std::clamp(speed_scale, 0.05, 1.0);
  std::array<double, 6> v_max{}, a_max{}, j_max{};
  for (std::size_t j = 0; j < 6; ++j) {
    v_max[j] = std::min(limits_.max_joint_vel[j], urdf_max_vel_[j]) * scale;
    a_max[j] = limits_.max_joint_acc[j] * scale;
    j_max[j] = limits_.max_joint_jerk[j] * scale;
  }
  ruckig::Ruckig<6> otg6(dt_s);
  ruckig::InputParameter<6> inp6;
  inp6.synchronization = ruckig::Synchronization::Time;
  inp6.current_position = q_start;
  inp6.current_velocity = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  inp6.current_acceleration = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  inp6.target_position = wp_lift.q;
  inp6.target_velocity = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  inp6.target_acceleration = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  inp6.max_velocity = v_max;
  inp6.max_acceleration = a_max;
  inp6.max_jerk = j_max;

  ruckig::Trajectory<6> lift_t;
  const auto rres = otg6.calculate(inp6, lift_t);
  if (rres != ruckig::Result::Working && rres != ruckig::Result::Finished) {
    error_out = "Ruckig lift-out calculation failed during return_to_start";
    return false;
  }

  PlannedTrajectory lift_traj;
  lift_traj.dt_s = dt_s;
  const double lift_dur = lift_t.get_duration();
  const int n_lift = std::max(1, static_cast<int>(std::ceil(lift_dur / dt_s - 1e-9)));
  for (int st = 0; st <= n_lift; ++st) {
    const double tau = std::min(static_cast<double>(st) * dt_s, lift_dur);
    std::array<double, 6> p{}, v{}, a{};
    lift_t.at_time(tau, p, v, a);
    std::string lim_err;
    if (!check_joint_limits(p, 0.0, lim_err)) {
      error_out = "Lift-out leg violated joint limits: " + lim_err;
      return false;
    }
    double cz = 0.0;
    Eigen::Vector3d tip;
    if (!compute_link_clearance(p, cz, tip) || cz < z_start - 0.005) {
      error_out = "Lift-out leg dipped further below starting clearance";
      return false;
    }
    TrajectorySample s;
    s.step = st;
    s.t_s = tau;
    s.q = p;
    s.qd = v;
    s.qdd = a;
    Eigen::Quaterniond qd;
    compute_fk(p, s.pos, qd);
    s.segment_idx = 0;
    s.motion_type = "joint_scurve";
    lift_traj.samples.push_back(s);
  }

  // Now plan normal guarded move from wp_lift.q to q_end
  PlannedTrajectory main_traj;
  if (!plan_point_to_point(wp_lift.q, q_end, dt_s, speed_scale, main_traj, error_out)) {
    error_out = "Return-to-start post-lift planning failed: " + error_out;
    return false;
  }

  traj_out = PlannedTrajectory{};
  traj_out.dt_s = dt_s;
  traj_out.waypoints = {wp_s, wp_lift};
  if (main_traj.waypoints.size() >= 2) {
    for (std::size_t i = 1; i < main_traj.waypoints.size(); ++i) {
      traj_out.waypoints.push_back(main_traj.waypoints[i]);
    }
  }
  traj_out.samples = lift_traj.samples;
  int step_idx = static_cast<int>(traj_out.samples.size()) - 1;
  // Skip duplicate boundary sample at lift->main junction
  for (std::size_t i = 1; i < main_traj.samples.size(); ++i) {
    TrajectorySample s = main_traj.samples[i];
    s.step = ++step_idx;
    s.t_s += lift_dur;
    s.segment_idx += 1;
    traj_out.samples.push_back(std::move(s));
  }
  traj_out.metrics = main_traj.metrics;
  traj_out.metrics.duration_sec = lift_dur + main_traj.metrics.duration_sec;
  traj_out.metrics.num_samples = static_cast<int>(traj_out.samples.size());
  traj_out.metrics.auto_arch_replans = main_traj.metrics.auto_arch_replans + 1;
  error_out.clear();
  return true;
}

bool SCurveTrajectoryPlanner::plan_trajectory_once(
  const std::vector<TaughtWaypoint> & wps,
  double dt_s,
  double scale,
  const std::vector<bool> & zero_via_mask,
  std::vector<bool> & overshoot_wp_out,
  PlannedTrajectory & traj_out,
  std::string & error_out) const
{
  std::array<double, 6> v_max{};
  std::array<double, 6> a_max{};
  std::array<double, 6> j_max{};
  for (std::size_t j = 0; j < 6; ++j) {
    v_max[j] = std::min(limits_.max_joint_vel[j], urdf_max_vel_[j]) * scale;
    a_max[j] = limits_.max_joint_acc[j] * scale;
    j_max[j] = limits_.max_joint_jerk[j] * scale;
  }

  const std::size_t n_wp = wps.size();
  overshoot_wp_out.assign(n_wp, false);
  std::vector<std::array<double, 6>> via_vel(n_wp, std::array<double, 6>{});
  for (std::size_t k = 1; k + 1 < n_wp; ++k) {
    if ((k < zero_via_mask.size() && zero_via_mask[k]) ||
        wps[k].stop_at_point ||
        wps[k].motion_type == "linear_scurve" ||
        wps[k + 1].motion_type == "linear_scurve")
    {
      continue;
    }

    double t_prev = 0.2;
    double t_next = 0.2;
    for (std::size_t j = 0; j < 6; ++j) {
      t_prev = std::max(t_prev, std::abs(wps[k].q[j] - wps[k - 1].q[j]) / (0.6 * v_max[j]));
      t_next = std::max(t_next, std::abs(wps[k + 1].q[j] - wps[k].q[j]) / (0.6 * v_max[j]));
    }
    for (std::size_t j = 0; j < 6; ++j) {
      const double d_prev = wps[k].q[j] - wps[k - 1].q[j];
      const double d_next = wps[k + 1].q[j] - wps[k].q[j];
      if (d_prev * d_next > 1e-12) {
        const double v_chord = (d_prev + d_next) / (t_prev + t_next);
        const double d_min = std::min(std::abs(d_prev), std::abs(d_next));
        const double v_cap = std::min(0.55 * v_max[j], std::sqrt(0.8 * a_max[j] * d_min));
        via_vel[k][j] = std::copysign(std::min(std::abs(v_chord), v_cap), d_prev);
      }
    }
  }

  traj_out = PlannedTrajectory{};
  traj_out.dt_s = dt_s;
  traj_out.waypoints = wps;
  traj_out.metrics.all_axes_time_synced = true;

  TrajectorySample s0;
  s0.step = 0;
  s0.t_s = 0.0;
  s0.q = wps[0].q;
  s0.pos = wps[0].pos;
  s0.segment_idx = 0;
  s0.motion_type = wps[1].motion_type;
  traj_out.samples.push_back(s0);

  double t_cursor = 0.0;
  int step_counter = 0;
  std::vector<double> checkpoint_min_err(n_wp, 1e9);
  checkpoint_min_err[0] = 0.0;

  ruckig::Ruckig<6> otg6(dt_s);
  ruckig::Ruckig<1> otg1(dt_s);

  for (std::size_t seg = 0; seg + 1 < n_wp; ++seg) {
    const auto & wp_a = wps[seg];
    const auto & wp_b = wps[seg + 1];
    const std::string seg_type = wp_b.motion_type.empty() ? "joint_scurve" : wp_b.motion_type;

    if (seg_type == "linear_scurve") {
      // Canonicalize quaternion hemisphere so slerp & rotation angle always take the shortest path.
      const Eigen::Quaterniond q_a = wp_a.quat.normalized();
      Eigen::Quaterniond q_b = wp_b.quat.normalized();
      if (q_a.dot(q_b) < 0.0) {
        q_b.coeffs() = -q_b.coeffs();
      }

      const double dist = (wp_b.pos - wp_a.pos).norm();
      const double rot_angle =
        std::abs(Eigen::AngleAxisd(q_b * q_a.inverse()).angle());
      const double path_len = std::max(
        {dist, rot_angle * limits_.linear_rot_equiv_radius_m, 1e-4});

      double lin_v = limits_.max_linear_vel_m_s * scale;
      double lin_a = limits_.max_linear_acc_m_s2 * scale;
      double lin_j = limits_.max_linear_jerk_m_s3 * scale;

      std::vector<TrajectorySample> best_seg_samples;
      double best_seg_dur = 0.0;
      double seg_lat_err_mm = 0.0;
      double seg_rot_err_deg = 0.0;
      bool seg_ok = false;

      for (int scale_pass = 0; scale_pass < 6; ++scale_pass) {
        ruckig::InputParameter<1> inp1;
        inp1.synchronization = ruckig::Synchronization::Time;
        inp1.current_position = {0.0};
        inp1.current_velocity = {0.0};
        inp1.current_acceleration = {0.0};
        inp1.target_position = {path_len};
        inp1.target_velocity = {0.0};
        inp1.target_acceleration = {0.0};
        inp1.max_velocity = {lin_v};
        inp1.max_acceleration = {lin_a};
        inp1.max_jerk = {lin_j};

        ruckig::Trajectory<1> traj1;
        const auto rres = otg1.calculate(inp1, traj1);
        if (rres != ruckig::Result::Working && rres != ruckig::Result::Finished) {
          error_out = "Ruckig<1> linear S-curve failed on segment " + std::to_string(seg);
          return false;
        }

        const double seg_dur = traj1.get_duration();
        const int n_steps = std::max(1, static_cast<int>(std::ceil(seg_dur / dt_s - 1e-9)));
        std::array<double, 6> q_iter = traj_out.samples.back().q;
        TrajectorySample prev_local = traj_out.samples.back();
        double prev_tau = 0.0;

        best_seg_samples.clear();
        best_seg_samples.reserve(static_cast<std::size_t>(n_steps));
        seg_lat_err_mm = 0.0;
        seg_rot_err_deg = 0.0;
        double max_rv = 0.0;
        double max_ra = 0.0;

        for (int st = 1; st <= n_steps; ++st) {
          const double tau = std::min(static_cast<double>(st) * dt_s, seg_dur);
          const double delta_tau = std::max(1e-6, tau - prev_tau);
          std::array<double, 1> s_pos{};
          std::array<double, 1> s_vel{};
          std::array<double, 1> s_acc{};
          traj1.at_time(tau, s_pos, s_vel, s_acc);

          const double alpha = std::clamp(s_pos[0] / path_len, 0.0, 1.0);
          const Eigen::Vector3d p_des = (1.0 - alpha) * wp_a.pos + alpha * wp_b.pos;
          const Eigen::Quaterniond quat_des = q_a.slerp(alpha, q_b).normalized();

          // Damped Least Squares IK polish at TCP tip (singularity-robust)
          for (int it = 0; it < 8; ++it) {
            Eigen::Vector3d p_fk;
            Eigen::Quaterniond q_fk;
            compute_fk(q_iter, p_fk, q_fk);
            const Eigen::Vector3d dp = p_des - p_fk;
            const Eigen::Matrix3d dR = quat_des.toRotationMatrix() * q_fk.toRotationMatrix().transpose();
            const Eigen::AngleAxisd aa(dR);
            Eigen::Matrix<double, 6, 1> err6;
            err6.head<3>() = dp;
            err6.tail<3>() = aa.angle() * aa.axis();
            if (err6.norm() < 1e-7) {
              break;
            }
            Eigen::Matrix<double, 6, 6> J;
            compute_jacobian(q_iter, J);
            Eigen::JacobiSVD<Eigen::Matrix<double, 6, 6>> svd(J);
            const double sigma_min = svd.singularValues()(5);
            const double lam = (sigma_min < 0.03)
                                 ? (0.025 * (1.0 - sigma_min / 0.03) + 0.002)
                                 : 0.002;
            const Eigen::Matrix<double, 6, 6> JJt =
              J * J.transpose() + (lam * lam) * Eigen::Matrix<double, 6, 6>::Identity();
            Eigen::Matrix<double, 6, 1> dq = J.transpose() * JJt.ldlt().solve(err6);
            const double step_inf = dq.lpNorm<Eigen::Infinity>();
            if (step_inf > 0.12) {
              dq *= (0.12 / step_inf);
            }
            for (std::size_t j = 0; j < 6; ++j) {
              q_iter[j] = std::clamp(
                q_iter[j] + dq(static_cast<int>(j)),
                urdf_lower_[j] + limits_.joint_limit_margin_rad,
                urdf_upper_[j] - limits_.joint_limit_margin_rad);
            }
          }

          Eigen::Vector3d p_real;
          Eigen::Quaterniond q_real;
          compute_fk(q_iter, p_real, q_real);
          const double lat_mm = point_to_segment_distance(p_real, wp_a.pos, wp_b.pos) * 1000.0;
          const double rot_err_deg =
            std::abs(Eigen::AngleAxisd(q_real.toRotationMatrix() * quat_des.toRotationMatrix().transpose()).angle()) *
            180.0 / M_PI;
          seg_lat_err_mm = std::max(seg_lat_err_mm, lat_mm);
          seg_rot_err_deg = std::max(seg_rot_err_deg, rot_err_deg);

          TrajectorySample samp;
          samp.t_s = t_cursor + tau;
          samp.q = q_iter;
          samp.pos = p_real;
          samp.segment_idx = static_cast<int>(seg);
          samp.motion_type = "linear_scurve";
          // Compute finite-difference derivatives with actual delta_tau BEFORE zeroing final step.
          for (std::size_t j = 0; j < 6; ++j) {
            samp.qd[j] = (samp.q[j] - prev_local.q[j]) / delta_tau;
            samp.qdd[j] = (samp.qd[j] - prev_local.qd[j]) / delta_tau;
            samp.jerk[j] = (samp.qdd[j] - prev_local.qdd[j]) / delta_tau;
            max_rv = std::max(max_rv, std::abs(samp.qd[j]) / v_max[j]);
            max_ra = std::max(max_ra, std::abs(samp.qdd[j]) / a_max[j]);
          }
          if (st == n_steps) {
            samp.qd.fill(0.0);
            samp.qdd.fill(0.0);
          }
          prev_local = samp;
          prev_tau = tau;
          best_seg_samples.push_back(std::move(samp));
        }

        best_seg_dur = seg_dur;
        if (max_rv <= 1.001 && max_ra <= 1.001) {
          seg_ok = true;
          break;
        }

        // Time-scale down linear velocity/acc/jerk to stay within joint vel & acc limits
        const double slow_factor = std::clamp(std::max(max_rv, std::sqrt(max_ra)) * 1.06, 1.05, 8.0);
        lin_v = std::max(lin_v / slow_factor, 1e-4);
        lin_a = std::max(lin_a / (slow_factor * slow_factor), 1e-4);
        lin_j = std::max(lin_j / (slow_factor * slow_factor * slow_factor), 1e-4);
        ++traj_out.metrics.linear_time_scales;
      }

      if (!seg_ok) {
        error_out = "linear_scurve segment " + std::to_string(seg) +
                    " could not satisfy joint velocity/acceleration limits even after adaptive time-scaling";
        return false;
      }
      if (seg_lat_err_mm > limits_.linear_max_pos_err_mm ||
          seg_rot_err_deg > limits_.linear_max_rot_err_deg)
      {
        error_out = "linear_scurve segment " + std::to_string(seg) +
                    " exceeded Cartesian tolerance (lat_mm=" + std::to_string(seg_lat_err_mm) +
                    ", rot_deg=" + std::to_string(seg_rot_err_deg) + ")";
        return false;
      }

      traj_out.metrics.max_linear_lateral_err_mm =
        std::max(traj_out.metrics.max_linear_lateral_err_mm, seg_lat_err_mm);
      traj_out.metrics.max_linear_rot_err_deg =
        std::max(traj_out.metrics.max_linear_rot_err_deg, seg_rot_err_deg);

      for (auto & s : best_seg_samples) {
        s.step = ++step_counter;
        traj_out.samples.push_back(std::move(s));
      }
      t_cursor += best_seg_dur;
    } else {
      ruckig::InputParameter<6> inp6;
      inp6.synchronization = ruckig::Synchronization::Time;
      inp6.current_position = traj_out.samples.back().q;
      inp6.current_velocity = via_vel[seg];
      inp6.current_acceleration = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
      inp6.target_position = wp_b.q;
      inp6.target_velocity = via_vel[seg + 1];
      inp6.target_acceleration = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
      inp6.max_velocity = v_max;
      inp6.max_acceleration = a_max;
      inp6.max_jerk = j_max;

      ruckig::Trajectory<6> traj6;
      const auto rres = otg6.calculate(inp6, traj6);
      if (rres != ruckig::Result::Working && rres != ruckig::Result::Finished) {
        error_out = "Ruckig<6> S-curve calculation failed on segment " + std::to_string(seg) +
                    " (code=" + std::to_string(static_cast<int>(rres)) + ")";
        return false;
      }

      const double seg_dur = traj6.get_duration();
      if (seg_dur > 0.25 &&
          std::all_of(via_vel[seg].begin(), via_vel[seg].end(), [](double v) { return std::abs(v) < 1e-9; }) &&
          std::all_of(via_vel[seg + 1].begin(), via_vel[seg + 1].end(), [](double v) { return std::abs(v) < 1e-9; }))
      {
        std::array<double, 6> p85{}, v85{}, a85{};
        traj6.at_time(0.85 * seg_dur, p85, v85, a85);
        for (std::size_t j = 0; j < 6; ++j) {
          if (std::abs(wp_b.q[j] - inp6.current_position[j]) > 0.03) {
            if (std::abs(p85[j] - wp_b.q[j]) < 1e-5) {
              traj_out.metrics.all_axes_time_synced = false;
            }
          }
        }
      }

      const bool has_nonzero_via_a =
        std::any_of(via_vel[seg].begin(), via_vel[seg].end(), [](double v) { return std::abs(v) > 1e-9; });
      const bool has_nonzero_via_b =
        std::any_of(via_vel[seg + 1].begin(), via_vel[seg + 1].end(), [](double v) { return std::abs(v) > 1e-9; });

      const int n_steps = std::max(1, static_cast<int>(std::ceil(seg_dur / dt_s - 1e-9)));
      for (int st = 1; st <= n_steps; ++st) {
        const double tau = std::min(static_cast<double>(st) * dt_s, seg_dur);
        std::array<double, 6> pos_j{}, vel_j{}, acc_j{};
        traj6.at_time(tau, pos_j, vel_j, acc_j);

        // Validate EVERY intermediate Ruckig sample against [urdf_lower + margin, urdf_upper - margin].
        for (std::size_t j = 0; j < 6; ++j) {
          if (pos_j[j] < urdf_lower_[j] + limits_.joint_limit_margin_rad ||
              pos_j[j] > urdf_upper_[j] - limits_.joint_limit_margin_rad)
          {
            if (has_nonzero_via_a || has_nonzero_via_b) {
              if (has_nonzero_via_a) overshoot_wp_out[seg] = true;
              if (has_nonzero_via_b) overshoot_wp_out[seg + 1] = true;
              error_out = "Ruckig intermediate sample overshoot on segment " + std::to_string(seg);
              return false;
            }
            error_out = "Ruckig<6> segment " + std::to_string(seg) + " joint " +
                        std::to_string(j + 1) + " overshot URDF joint limit margin";
            return false;
          }
        }

        const auto & prev_samp = traj_out.samples.back();
        TrajectorySample samp;
        samp.step = ++step_counter;
        samp.t_s = t_cursor + tau;
        samp.q = pos_j;
        samp.qd = vel_j;
        samp.qdd = acc_j;
        for (std::size_t j = 0; j < 6; ++j) {
          samp.jerk[j] = (samp.qdd[j] - prev_samp.qdd[j]) / dt_s;
        }
        Eigen::Quaterniond q_dummy;
        compute_fk(samp.q, samp.pos, q_dummy);
        samp.segment_idx = static_cast<int>(seg);
        samp.motion_type = "joint_scurve";
        traj_out.samples.push_back(samp);
      }
      t_cursor += seg_dur;
    }

    // Measure checkpoint arrival error at segment end
    double end_err = 0.0;
    const auto & last_q = traj_out.samples.back().q;
    for (std::size_t j = 0; j < 6; ++j) {
      end_err = std::max(end_err, std::abs(last_q[j] - wp_b.q[j]));
    }
    checkpoint_min_err[seg + 1] = std::min(checkpoint_min_err[seg + 1], end_err);
  }

  // Aggregate quality metrics
  traj_out.metrics.duration_sec = t_cursor;
  traj_out.metrics.num_samples = static_cast<int>(traj_out.samples.size());
  for (const auto & s : traj_out.samples) {
    for (std::size_t j = 0; j < 6; ++j) {
      traj_out.metrics.max_abs_vel[j] = std::max(traj_out.metrics.max_abs_vel[j], std::abs(s.qd[j]));
      traj_out.metrics.max_abs_acc[j] = std::max(traj_out.metrics.max_abs_acc[j], std::abs(s.qdd[j]));
      traj_out.metrics.max_abs_jerk[j] = std::max(traj_out.metrics.max_abs_jerk[j], std::abs(s.jerk[j]));
    }
  }
  const auto & final_s = traj_out.samples.back();
  const auto & target_q = wps.back().q;
  double f_pos_err = 0.0;
  double f_vel_norm = 0.0;
  double f_acc_norm = 0.0;
  for (std::size_t j = 0; j < 6; ++j) {
    f_pos_err = std::max(f_pos_err, std::abs(final_s.q[j] - target_q[j]));
    f_vel_norm += final_s.qd[j] * final_s.qd[j];
    f_acc_norm += final_s.qdd[j] * final_s.qdd[j];
  }
  traj_out.metrics.final_pos_err_rad = f_pos_err;
  traj_out.metrics.final_vel_norm = std::sqrt(f_vel_norm);
  traj_out.metrics.final_acc_norm = std::sqrt(f_acc_norm);
  for (std::size_t k = 1; k + 1 < n_wp; ++k) {
    traj_out.metrics.max_checkpoint_err_rad =
      std::max(traj_out.metrics.max_checkpoint_err_rad, checkpoint_min_err[k]);
  }
  return true;
}

bool SCurveTrajectoryPlanner::plan_trajectory(
  const std::vector<TaughtWaypoint> & waypoints,
  double dt_s,
  double speed_scale,
  PlannedTrajectory & traj_out,
  std::string & error_out) const
{
  if (!initialized_) {
    error_out = "Planner URDF not loaded";
    return false;
  }
  if (waypoints.size() < 2) {
    error_out = "Need at least 2 waypoints (start and end)";
    return false;
  }
  if (!std::isfinite(dt_s) || dt_s <= 0.0) {
    error_out = "dt_s must be finite and positive";
    return false;
  }
  const double scale = std::clamp(speed_scale, 0.05, 1.0);

  std::vector<TaughtWaypoint> wps = waypoints;
  for (std::size_t k = 0; k < wps.size(); ++k) {
    std::string jerr;
    if (!check_joint_limits(wps[k].q, limits_.joint_limit_margin_rad, jerr)) {
      error_out = "Waypoint " + std::to_string(k) + " " + jerr;
      return false;
    }
    compute_fk(wps[k].q, wps[k].pos, wps[k].quat);

    // Constraint A: reject any taught waypoint whose links or tool tip violate min_safe_z_m
    if (limits_.enable_safety_height_guard) {
      double wp_min_z = 0.0;
      Eigen::Vector3d tip;
      if (!compute_link_clearance(wps[k].q, wp_min_z, tip)) {
        error_out = "Failed clearance FK on waypoint " + std::to_string(k);
        return false;
      }
      if (wp_min_z < limits_.min_safe_z_m - 1e-4) {
        std::ostringstream oss;
        oss << std::fixed << std::setprecision(4)
            << "Waypoint " << k << " ('" << wps[k].name << "') violates min_safe_z_m: clearance="
            << wp_min_z << "m (tool=" << limits_.tool_profile
            << ", tip_z=" << tip.z() << "m) < limit=" << limits_.min_safe_z_m << "m";
        error_out = oss.str();
        return false;
      }
    }
  }

  // Constraint B: plan and verify full-link + tool-tip clearance across all samples;
  // automatically insert lifted arch checkpoints on dipping segments if enabled.
  // Also fall back to via_vel[k] = 0 if any intermediate Ruckig sample overshoots joint limits.
  int total_auto_arch_replans = 0;
  for (int round = 0; round < 4; ++round) {
    std::vector<bool> zero_via_mask(wps.size(), false);
    bool planned_ok = false;
    for (std::size_t via_pass = 0; via_pass <= wps.size(); ++via_pass) {
      std::vector<bool> overshoot_wp;
      if (plan_trajectory_once(wps, dt_s, scale, zero_via_mask, overshoot_wp, traj_out, error_out)) {
        planned_ok = true;
        break;
      }
      bool added_zero = false;
      for (std::size_t k = 0; k < overshoot_wp.size() && k < zero_via_mask.size(); ++k) {
        if (overshoot_wp[k] && !zero_via_mask[k]) {
          zero_via_mask[k] = true;
          added_zero = true;
        }
      }
      if (!added_zero) {
        break;
      }
    }
    if (!planned_ok) {
      return false;
    }

    double traj_min_clear_z = 99.0;
    std::set<int> bad_segs;
    for (const auto & s : traj_out.samples) {
      double cz = 0.0;
      Eigen::Vector3d tip;
      if (!compute_link_clearance(s.q, cz, tip)) {
        continue;
      }
      traj_min_clear_z = std::min(traj_min_clear_z, cz);
      if (limits_.enable_safety_height_guard && cz < limits_.min_safe_z_m) {
        bad_segs.insert(s.segment_idx);
      }
    }
    traj_out.metrics.min_arm_and_tool_z_m = traj_min_clear_z;
    traj_out.metrics.auto_arch_replans = total_auto_arch_replans;

    if (bad_segs.empty()) {
      return true;
    }

    if (!limits_.enable_auto_arch_replan) {
      std::ostringstream oss;
      oss << std::fixed << std::setprecision(4)
          << "Mid-segment trajectory dips below min_safe_z_m (" << traj_min_clear_z
          << "m < " << limits_.min_safe_z_m << "m, tool=" << limits_.tool_profile << ")";
      error_out = oss.str();
      return false;
    }

    if (round == 3) {
      std::ostringstream oss;
      oss << std::fixed << std::setprecision(4)
          << "Unable to raise mid-segment above min_safe_z_m after 3 auto-arch rounds (min_z="
          << traj_min_clear_z << "m < " << limits_.min_safe_z_m << "m)";
      error_out = oss.str();
      return false;
    }

    // Build augmented waypoint list inserting safe lifted arch points for dipping segments
    std::vector<TaughtWaypoint> next_wps;
    next_wps.reserve(wps.size() + bad_segs.size());
    for (std::size_t seg = 0; seg + 1 < wps.size(); ++seg) {
      next_wps.push_back(wps[seg]);
      if (bad_segs.count(static_cast<int>(seg)) > 0) {
        double za = 0.0, zb = 0.0;
        Eigen::Vector3d ta, tb;
        compute_link_clearance(wps[seg].q, za, ta);
        compute_link_clearance(wps[seg + 1].q, zb, tb);
        const double z_goal =
          std::max(limits_.safe_arch_z_m, std::max(za, zb) + 0.06) + 0.04 * round;
        TaughtWaypoint wp_arch;
        build_safe_arch_waypoint(wps[seg], wps[seg + 1], z_goal, (round >= 1), wp_arch);
        next_wps.push_back(std::move(wp_arch));
        ++total_auto_arch_replans;
      }
    }
    next_wps.push_back(wps.back());
    wps = std::move(next_wps);
  }

  return false;
}

std::vector<GridHoleTarget> SCurveTrajectoryPlanner::generate_grid_holes(
  const Eigen::Vector3d & p_origin,
  const Eigen::Vector3d & p_col_end,
  const Eigen::Vector3d & p_row_end,
  const Eigen::Quaterniond & quat,
  int rows,
  int cols,
  double approach_z_offset_m)
{
  std::vector<GridHoleTarget> holes;
  if (rows <= 0 || cols <= 0) {
    return holes;
  }
  const Eigen::Vector3d col_step =
    (cols > 1) ? Eigen::Vector3d((p_col_end - p_origin) / static_cast<double>(cols - 1)) : Eigen::Vector3d::Zero();
  const Eigen::Vector3d row_step =
    (rows > 1) ? Eigen::Vector3d((p_row_end - p_origin) / static_cast<double>(rows - 1)) : Eigen::Vector3d::Zero();
  const Eigen::Quaterniond q_norm = quat.normalized();

  for (int r = 0; r < rows; ++r) {
    for (int c = 0; c < cols; ++c) {
      GridHoleTarget h;
      h.row = r;
      h.col = c;
      h.hole_pos = p_origin + static_cast<double>(r) * row_step + static_cast<double>(c) * col_step;
      h.approach_pos = h.hole_pos + Eigen::Vector3d(0.0, 0.0, approach_z_offset_m);
      h.quat = q_norm;
      holes.push_back(h);
    }
  }
  return holes;
}

bool SCurveTrajectoryPlanner::save_flat_trajectory_folder(
  const std::string & dir_path,
  const std::string & session_name,
  const PlannedTrajectory & traj,
  std::string & error_out)
{
  std::error_code ec;
  fs::create_directories(dir_path, ec);
  if (ec) {
    error_out = "Failed to create trajectory dir '" + dir_path + "': " + ec.message();
    return false;
  }

  const fs::path root(dir_path);

  // 1. waypoints_data.csv
  {
    std::ofstream ofs(root / "waypoints_data.csv", std::ios::out | std::ios::trunc);
    if (!ofs.is_open()) {
      error_out = "Failed to open waypoints_data.csv";
      return false;
    }
    ofs << "idx,name,role,motion_type,stop_at_point,"
           "j1_rad,j2_rad,j3_rad,j4_rad,j5_rad,j6_rad,"
           "x_m,y_m,z_m,qx,qy,qz,qw,tool_action\n";
    ofs << std::setprecision(9);
    for (std::size_t i = 0; i < traj.waypoints.size(); ++i) {
      const auto & w = traj.waypoints[i];
      ofs << i << ','
          << sanitize_csv_field(w.name) << ','
          << sanitize_csv_field(w.role) << ','
          << sanitize_csv_field(w.motion_type) << ','
          << (w.stop_at_point ? 1 : 0);
      for (std::size_t j = 0; j < 6; ++j) {
        ofs << ',' << w.q[j];
      }
      ofs << ',' << w.pos.x() << ',' << w.pos.y() << ',' << w.pos.z()
          << ',' << w.quat.x() << ',' << w.quat.y() << ',' << w.quat.z() << ',' << w.quat.w()
          << ',' << sanitize_csv_field(w.tool_action) << '\n';
    }
    ofs.flush();
  }

  // 2. planned_trajectory_data.csv
  {
    std::ofstream ofs(root / "planned_trajectory_data.csv", std::ios::out | std::ios::trunc);
    if (!ofs.is_open()) {
      error_out = "Failed to open planned_trajectory_data.csv";
      return false;
    }
    ofs << "step,t_s,"
           "j1_rad,j2_rad,j3_rad,j4_rad,j5_rad,j6_rad,"
           "qd1_rad_s,qd2_rad_s,qd3_rad_s,qd4_rad_s,qd5_rad_s,qd6_rad_s,"
           "qdd1_rad_s2,qdd2_rad_s2,qdd3_rad_s2,qdd4_rad_s2,qdd5_rad_s2,qdd6_rad_s2,"
           "jerk1_rad_s3,jerk2_rad_s3,jerk3_rad_s3,jerk4_rad_s3,jerk5_rad_s3,jerk6_rad_s3,"
           "x_m,y_m,z_m,segment_idx,motion_type\n";
    ofs << std::setprecision(9);
    for (const auto & s : traj.samples) {
      ofs << s.step << ',' << s.t_s;
      for (std::size_t j = 0; j < 6; ++j) ofs << ',' << s.q[j];
      for (std::size_t j = 0; j < 6; ++j) ofs << ',' << s.qd[j];
      for (std::size_t j = 0; j < 6; ++j) ofs << ',' << s.qdd[j];
      for (std::size_t j = 0; j < 6; ++j) ofs << ',' << s.jerk[j];
      ofs << ',' << s.pos.x() << ',' << s.pos.y() << ',' << s.pos.z()
          << ',' << s.segment_idx << ',' << sanitize_csv_field(s.motion_type) << '\n';
    }
    ofs.flush();
  }

  // 3. trajectory_meta.yaml
  {
    YAML::Emitter out;
    out << YAML::BeginMap;
    out << YAML::Key << "session_name" << YAML::Value << session_name;
    out << YAML::Key << "trajectory_dir" << YAML::Value << dir_path;
    out << YAML::Key << "planner" << YAML::Value << "ruckig_scurve_safe";
    out << YAML::Key << "created_at_iso" << YAML::Value << format_iso_local_now();
    out << YAML::Key << "dt_s" << YAML::Value << traj.dt_s;
    out << YAML::Key << "waypoint_count" << YAML::Value << traj.waypoints.size();
    out << YAML::Key << "duration_sec" << YAML::Value << traj.metrics.duration_sec;
    out << YAML::Key << "num_samples" << YAML::Value << traj.metrics.num_samples;
    out << YAML::Key << "all_axes_time_synced" << YAML::Value << traj.metrics.all_axes_time_synced;
    out << YAML::Key << "final_pos_err_rad" << YAML::Value << traj.metrics.final_pos_err_rad;
    out << YAML::Key << "max_checkpoint_err_rad" << YAML::Value << traj.metrics.max_checkpoint_err_rad;
    out << YAML::Key << "max_linear_lateral_err_mm" << YAML::Value << traj.metrics.max_linear_lateral_err_mm;
    out << YAML::Key << "max_linear_rot_err_deg" << YAML::Value << traj.metrics.max_linear_rot_err_deg;
    out << YAML::Key << "min_arm_and_tool_z_m" << YAML::Value << traj.metrics.min_arm_and_tool_z_m;
    out << YAML::Key << "auto_arch_replans" << YAML::Value << traj.metrics.auto_arch_replans;
    out << YAML::Key << "linear_time_scales" << YAML::Value << traj.metrics.linear_time_scales;
    out << YAML::Key << "max_abs_vel" << YAML::Value << YAML::Flow
        << std::vector<double>(traj.metrics.max_abs_vel.begin(), traj.metrics.max_abs_vel.end());
    out << YAML::Key << "max_abs_acc" << YAML::Value << YAML::Flow
        << std::vector<double>(traj.metrics.max_abs_acc.begin(), traj.metrics.max_abs_acc.end());
    out << YAML::Key << "max_abs_jerk" << YAML::Value << YAML::Flow
        << std::vector<double>(traj.metrics.max_abs_jerk.begin(), traj.metrics.max_abs_jerk.end());
    out << YAML::EndMap;

    std::ofstream ofs(root / "trajectory_meta.yaml", std::ios::out | std::ios::trunc);
    if (!ofs.is_open()) {
      error_out = "Failed to open trajectory_meta.yaml";
      return false;
    }
    ofs << out.c_str() << '\n';
    ofs.flush();
  }

  return true;
}

bool SCurveTrajectoryPlanner::load_flat_trajectory_folder(
  const std::string & dir_path,
  PlannedTrajectory & traj_out,
  std::string & error_out)
{
  const fs::path root(expand_user_path(dir_path));
  const fs::path traj_csv = root / "planned_trajectory_data.csv";
  if (!fs::is_regular_file(traj_csv)) {
    error_out = "Missing planned_trajectory_data.csv in " + root.string();
    return false;
  }

  traj_out = PlannedTrajectory{};
  const fs::path meta_yaml = root / "trajectory_meta.yaml";
  if (fs::is_regular_file(meta_yaml)) {
    try {
      YAML::Node m = YAML::LoadFile(meta_yaml.string());
      const double dt = m["dt_s"].as<double>(0.02);
      traj_out.dt_s = (std::isfinite(dt) && dt > 1e-5 && dt <= 1.0) ? dt : 0.02;
    } catch (const std::exception &) {
      traj_out.dt_s = 0.02;
    }
  }

  std::ifstream ifs(traj_csv);
  if (!ifs.is_open()) {
    error_out = "Failed to open planned_trajectory_data.csv in " + root.string();
    return false;
  }
  std::string line;
  if (!std::getline(ifs, line)) {
    error_out = "Empty planned_trajectory_data.csv";
    return false;
  }

  // Conservative RM65 joint range sanity check when planner URDF is unavailable
  static constexpr std::array<double, 6> kSanityAbsMax{3.25, 2.40, 2.50, 3.25, 2.40, 6.40};

  std::size_t line_no = 1;
  while (std::getline(ifs, line)) {
    ++line_no;
    strip_trailing_cr(line);
    if (line.empty()) {
      continue;
    }
    std::stringstream ss(line);
    std::string tok;
    std::vector<std::string> cols;
    while (std::getline(ss, tok, ',')) {
      cols.push_back(tok);
    }
    if (cols.size() < 31) {
      error_out = "Malformed CSV row at line " + std::to_string(line_no) +
                  " (expected >=31 columns, got " + std::to_string(cols.size()) + ")";
      return false;
    }
    TrajectorySample s;
    double px = 0.0, py = 0.0, pz = 0.0;
    if (!parse_strict_int(cols[0], s.step) || !parse_strict_double(cols[1], s.t_s)) {
      error_out = "Invalid step/t_s at CSV line " + std::to_string(line_no);
      return false;
    }
    for (std::size_t j = 0; j < 6; ++j) {
      if (!parse_strict_double(cols[2 + j], s.q[j])) {
        error_out = "Invalid/non-finite joint angle at CSV line " + std::to_string(line_no);
        return false;
      }
      if (std::abs(s.q[j]) > kSanityAbsMax[j]) {
        error_out = "Joint " + std::to_string(j + 1) + " exceeds physical limit at CSV line " +
                    std::to_string(line_no);
        return false;
      }
      if (!parse_strict_double(cols[8 + j], s.qd[j]) ||
          !parse_strict_double(cols[14 + j], s.qdd[j]) ||
          !parse_strict_double(cols[20 + j], s.jerk[j]))
      {
        error_out = "Invalid/non-finite derivative at CSV line " + std::to_string(line_no);
        return false;
      }
    }
    if (!parse_strict_double(cols[26], px) ||
        !parse_strict_double(cols[27], py) ||
        !parse_strict_double(cols[28], pz) ||
        !parse_strict_int(cols[29], s.segment_idx))
    {
      error_out = "Invalid/non-finite pose or segment_idx at CSV line " + std::to_string(line_no);
      return false;
    }
    s.pos = Eigen::Vector3d(px, py, pz);
    strip_trailing_cr(cols[30]);
    s.motion_type = cols[30];
    traj_out.samples.push_back(std::move(s));
  }

  if (traj_out.samples.empty()) {
    error_out = "No trajectory samples parsed from " + traj_csv.string();
    return false;
  }
  traj_out.metrics.num_samples = static_cast<int>(traj_out.samples.size());
  traj_out.metrics.duration_sec = traj_out.samples.back().t_s;
  return true;
}

std::vector<std::array<double, 6>> SCurveTrajectoryPlanner::resample_for_speed_scale(
  const std::vector<TrajectorySample> & samples,
  double dt_ctrl_s,
  double speed_scale)
{
  if (samples.empty()) {
    return {};
  }
  if (samples.size() == 1) {
    return {samples[0].q};
  }

  const double scale = std::clamp(speed_scale, 0.05, 1.0);
  const double dt_ctrl = (dt_ctrl_s > 1e-4) ? dt_ctrl_s : 0.02;

  std::vector<double> ts(samples.size(), 0.0);
  bool monotonic = true;
  for (std::size_t i = 0; i < samples.size(); ++i) {
    ts[i] = samples[i].t_s;
    if (i > 0 && ts[i] <= ts[i - 1] + 1e-9) {
      monotonic = false;
    }
  }
  if (!monotonic || ts.back() <= ts.front() + 1e-6) {
    for (std::size_t i = 0; i < samples.size(); ++i) {
      ts[i] = static_cast<double>(i) * dt_ctrl;
    }
  }

  const double t0 = ts.front();
  const double t_orig = ts.back() - t0;
  const double avg_dt = t_orig / static_cast<double>(samples.size() - 1);
  if (t_orig <= 1e-9 || (scale >= 0.9999 && std::abs(avg_dt - dt_ctrl) < 1e-4)) {
    std::vector<std::array<double, 6>> exact;
    exact.reserve(samples.size());
    for (const auto & s : samples) {
      exact.push_back(s.q);
    }
    return exact;
  }

  const double t_scaled = t_orig / scale;
  const int n_steps = std::max(1, static_cast<int>(std::ceil(t_scaled / dt_ctrl - 1e-9)));
  std::vector<std::array<double, 6>> out;
  out.reserve(static_cast<std::size_t>(n_steps + 1));

  std::size_t seg = 0;
  for (int k = 0; k <= n_steps; ++k) {
    const double t_src =
      (k == n_steps)
        ? ts.back()
        : std::min(t0 + static_cast<double>(k) * dt_ctrl * scale, ts.back());
    while (seg + 1 < samples.size() - 1 && ts[seg + 1] < t_src) {
      ++seg;
    }
    const double h = ts[seg + 1] - ts[seg];
    const double u = (h > 1e-12) ? std::clamp((t_src - ts[seg]) / h, 0.0, 1.0) : 0.0;
    const double u2 = u * u;
    const double u3 = u2 * u;
    const double h00 = 2.0 * u3 - 3.0 * u2 + 1.0;
    const double h10 = u3 - 2.0 * u2 + u;
    const double h01 = -2.0 * u3 + 3.0 * u2;
    const double h11 = u3 - u2;

    std::array<double, 6> q_interp{};
    for (std::size_t j = 0; j < 6; ++j) {
      const double qa = samples[seg].q[j];
      const double qb = samples[seg + 1].q[j];
      const double qad = samples[seg].qd[j];
      const double qbd = samples[seg + 1].qd[j];
      if (std::isfinite(qad) && std::isfinite(qbd) && (std::abs(qad) + std::abs(qbd) > 1e-9)) {
        const double qh = h00 * qa + h10 * h * qad + h01 * qb + h11 * h * qbd;
        const double lo = std::min(qa, qb) - 1e-4;
        const double hi = std::max(qa, qb) + 1e-4;
        q_interp[j] = std::clamp(qh, lo, hi);
      } else {
        q_interp[j] = qa + (qb - qa) * u;
      }
    }
    out.push_back(q_interp);
  }
  out.front() = samples.front().q;
  out.back() = samples.back().q;
  return out;
}

}  // namespace rm_task_orchestrator
