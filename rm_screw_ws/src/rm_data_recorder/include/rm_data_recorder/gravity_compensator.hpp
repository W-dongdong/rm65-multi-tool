#pragma once

#include <array>
#include <map>
#include <string>

namespace rm_data_recorder
{

struct ToolGravityProfile
{
  bool calibrated{false};
  std::array<double, 3> force_bias{0.0, 0.0, 0.0};
  std::array<double, 3> gravity_base{0.0, 0.0, 0.0};
  std::array<double, 3> com_sensor{0.0, 0.0, 0.0};
  std::array<double, 3> torque_bias{0.0, 0.0, 0.0};
  double residual_force_rms{0.0};
  double residual_torque_rms{0.0};
  std::string calibrated_at;
};

class GravityCompensator
{
public:
  bool load_from_yaml(const std::string & yaml_path, std::string & error_msg);

  bool set_active_profile(const std::string & profile_name, std::string & message);

  const std::string & active_profile_name() const { return active_profile_name_; }

  bool is_active_valid() const;

  bool has_profile(const std::string & profile_name) const;

  std::size_t profile_count() const { return profiles_.size(); }

  /// Compute external wrench in sensor frame after subtracting bias and gravity.
  /// If uncalibrated or quaternion is non-finite/zero-norm, fills out_wrench with NaN and returns false.
  bool compensate(
    const std::array<double, 4> & quat_xyzw,
    const std::array<double, 6> & raw_wrench,
    std::array<double, 6> & out_wrench) const;

private:
  std::map<std::string, ToolGravityProfile> profiles_;
  std::string active_profile_name_{"uncalibrated"};
};

}  // namespace rm_data_recorder
