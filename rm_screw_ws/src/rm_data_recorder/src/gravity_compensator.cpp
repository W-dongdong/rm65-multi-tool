#include "rm_data_recorder/gravity_compensator.hpp"

#include <cmath>
#include <limits>
#include <sstream>

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <yaml-cpp/yaml.h>

namespace rm_data_recorder
{

namespace
{

void fill_nan(std::array<double, 6> & arr)
{
  constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
  arr.fill(kNaN);
}

bool read_vec3(const YAML::Node & node, const char * key, std::array<double, 3> & out)
{
  if (!node[key] || !node[key].IsSequence() || node[key].size() != 3) {
    return false;
  }
  for (std::size_t i = 0; i < 3; ++i) {
    const double v = node[key][i].as<double>();
    if (!std::isfinite(v)) {
      return false;
    }
    out[i] = v;
  }
  return true;
}

}  // namespace

bool GravityCompensator::load_from_yaml(const std::string & yaml_path, std::string & error_msg)
{
  try {
    YAML::Node root = YAML::LoadFile(yaml_path);
    if (!root || !root["profiles"] || !root["profiles"].IsMap()) {
      error_msg = "YAML missing top-level 'profiles' mapping: " + yaml_path;
      return false;
    }

    std::map<std::string, ToolGravityProfile> loaded;
    for (const auto & item : root["profiles"]) {
      const std::string name = item.first.as<std::string>();
      const YAML::Node & node = item.second;
      ToolGravityProfile profile;
      profile.calibrated = node["calibrated"] ? node["calibrated"].as<bool>() : false;
      if (profile.calibrated) {
        if (!read_vec3(node, "force_bias", profile.force_bias) ||
            !read_vec3(node, "gravity_base", profile.gravity_base) ||
            !read_vec3(node, "com_sensor", profile.com_sensor) ||
            !read_vec3(node, "torque_bias", profile.torque_bias))
        {
          error_msg = "Calibrated profile '" + name + "' has invalid 3-vector fields";
          return false;
        }
      }
      if (node["residual_force_rms"]) {
        profile.residual_force_rms = node["residual_force_rms"].as<double>();
      }
      if (node["residual_torque_rms"]) {
        profile.residual_torque_rms = node["residual_torque_rms"].as<double>();
      }
      if (node["calibrated_at"]) {
        profile.calibrated_at = node["calibrated_at"].as<std::string>();
      }
      loaded[name] = profile;
    }

    profiles_ = std::move(loaded);
    error_msg.clear();
    return true;
  } catch (const std::exception & ex) {
    error_msg = std::string("Failed to load gravity YAML '") + yaml_path + "': " + ex.what();
    return false;
  }
}

bool GravityCompensator::set_active_profile(const std::string & profile_name, std::string & message)
{
  if (profile_name.empty() || profile_name == "uncalibrated" || profile_name == "none") {
    active_profile_name_ = "uncalibrated";
    message = "Gravity compensation disabled (uncalibrated mode).";
    return true;
  }

  auto it = profiles_.find(profile_name);
  if (it == profiles_.end()) {
    active_profile_name_ = profile_name;
    message = "Profile '" + profile_name + "' not found in YAML; gravity_comp_valid=false (NaN).";
    return false;
  }

  active_profile_name_ = profile_name;
  if (!it->second.calibrated) {
    message = "Profile '" + profile_name + "' is marked calibrated=false; gravity_comp_valid=false (NaN).";
    return true;
  }

  std::ostringstream oss;
  oss << "Active gravity profile switched to '" << profile_name
      << "' (force_rms=" << it->second.residual_force_rms
      << ", torque_rms=" << it->second.residual_torque_rms << ").";
  message = oss.str();
  return true;
}

bool GravityCompensator::has_profile(const std::string & profile_name) const
{
  return profiles_.find(profile_name) != profiles_.end();
}

bool GravityCompensator::is_active_valid() const
{
  auto it = profiles_.find(active_profile_name_);
  return it != profiles_.end() && it->second.calibrated;
}

bool GravityCompensator::compensate(
  const std::array<double, 4> & quat_xyzw,
  const std::array<double, 6> & raw_wrench,
  std::array<double, 6> & out_wrench) const
{
  auto it = profiles_.find(active_profile_name_);
  if (it == profiles_.end() || !it->second.calibrated) {
    fill_nan(out_wrench);
    return false;
  }

  for (double v : quat_xyzw) {
    if (!std::isfinite(v)) {
      fill_nan(out_wrench);
      return false;
    }
  }
  for (double v : raw_wrench) {
    if (!std::isfinite(v)) {
      fill_nan(out_wrench);
      return false;
    }
  }

  // Eigen::Quaterniond constructor order is (w, x, y, z)
  Eigen::Quaterniond q(quat_xyzw[3], quat_xyzw[0], quat_xyzw[1], quat_xyzw[2]);
  const double norm = q.norm();
  if (norm < 1e-9) {
    fill_nan(out_wrench);
    return false;
  }
  q.normalize();

  const Eigen::Matrix3d R_bs = q.toRotationMatrix();
  const ToolGravityProfile & p = it->second;

  const Eigen::Vector3d F_raw(raw_wrench[0], raw_wrench[1], raw_wrench[2]);
  const Eigen::Vector3d M_raw(raw_wrench[3], raw_wrench[4], raw_wrench[5]);
  const Eigen::Vector3d F_0(p.force_bias[0], p.force_bias[1], p.force_bias[2]);
  const Eigen::Vector3d G_b(p.gravity_base[0], p.gravity_base[1], p.gravity_base[2]);
  const Eigen::Vector3d com(p.com_sensor[0], p.com_sensor[1], p.com_sensor[2]);
  const Eigen::Vector3d M_0(p.torque_bias[0], p.torque_bias[1], p.torque_bias[2]);

  const Eigen::Vector3d F_g = R_bs.transpose() * G_b;
  const Eigen::Vector3d F_ext = F_raw - F_0 - F_g;
  const Eigen::Vector3d M_ext = M_raw - M_0 - com.cross(F_g);

  out_wrench[0] = F_ext.x();
  out_wrench[1] = F_ext.y();
  out_wrench[2] = F_ext.z();
  out_wrench[3] = M_ext.x();
  out_wrench[4] = M_ext.y();
  out_wrench[5] = M_ext.z();
  return true;
}

}  // namespace rm_data_recorder
