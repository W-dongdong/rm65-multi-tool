#include "rm_data_recorder/state_aggregator.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace rm_data_recorder
{

namespace
{

constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr uint16_t kInvalidU16 = 65535;

inline int64_t resolve_mono_ns(int64_t ros_now_ns, int64_t mono_now_ns)
{
  return mono_now_ns >= 0 ? mono_now_ns : ros_now_ns;
}

void copy_six_force(
  const rm_ros_interfaces::msg::Sixforce & src,
  std::array<double, 6> & dst)
{
  dst[0] = static_cast<double>(src.force_fx);
  dst[1] = static_cast<double>(src.force_fy);
  dst[2] = static_cast<double>(src.force_fz);
  dst[3] = static_cast<double>(src.force_mx);
  dst[4] = static_cast<double>(src.force_my);
  dst[5] = static_cast<double>(src.force_mz);
}

bool all_finite(const std::array<double, 6> & arr)
{
  for (double v : arr) {
    if (!std::isfinite(v)) {
      return false;
    }
  }
  return true;
}

}  // namespace

void StateAggregator::PendingFrame::reset(
  const std::array<std::string, 6> & joint_names,
  const std::string & frame_id)
{
  received.fill(false);
  any_received = false;
  first_arrival_mono_ns = 0;
  last_arrival_mono_ns = 0;

  msg = rm_screw_interfaces::msg::SyncedRobotState();
  msg.header.frame_id = frame_id;
  for (std::size_t i = 0; i < 6; ++i) {
    msg.joint_names[i] = joint_names[i];
  }

  msg.joint_positions.fill(kNaN);
  msg.joint_velocities.fill(kNaN);
  msg.joint_currents.fill(kNaN);
  msg.joint_voltages.fill(kNaN);
  msg.joint_temperatures.fill(kNaN);
  msg.joint_en_flags.fill(false);
  msg.joint_error_codes.fill(kInvalidU16);
  msg.arm_current_status = kInvalidU16;

  msg.end_effector_pose.position.x = kNaN;
  msg.end_effector_pose.position.y = kNaN;
  msg.end_effector_pose.position.z = kNaN;
  msg.end_effector_pose.orientation.x = kNaN;
  msg.end_effector_pose.orientation.y = kNaN;
  msg.end_effector_pose.orientation.z = kNaN;
  msg.end_effector_pose.orientation.w = kNaN;

  msg.raw_six_force.fill(kNaN);
  msg.zero_six_force.fill(kNaN);
  msg.force_coordinate = kInvalidU16;
  msg.compensated_six_force.fill(kNaN);
  msg.active_tool_profile = "uncalibrated";

  msg.frame_span_ms = 0.0;
  msg.period_jitter_ms = 0.0;
  msg.sample_error_ms = 0.0;
  msg.timing_over_threshold = false;

  msg.joint_positions_valid = false;
  msg.joint_velocities_valid = false;
  msg.joint_currents_valid = false;
  msg.joint_voltages_valid = false;
  msg.joint_temperatures_valid = false;
  msg.joint_en_flags_valid = false;
  msg.joint_error_codes_valid = false;
  msg.end_effector_pose_valid = false;
  msg.raw_six_force_valid = false;
  msg.zero_six_force_valid = false;
  msg.force_coordinate_valid = false;
  msg.arm_current_status_valid = false;
  msg.gravity_comp_valid = false;
}

bool StateAggregator::PendingFrame::all_received() const
{
  for (bool flag : received) {
    if (!flag) {
      return false;
    }
  }
  return true;
}

StateAggregator::StateAggregator(
  const AggregatorConfig & config,
  const GravityCompensator * compensator)
: config_(config), compensator_(compensator)
{
  est_input_period_ns_ =
    static_cast<int64_t>(std::llround(std::max(0.1, config_.expected_driver_period_ms) * 1e6));
  pending_.reset(config_.joint_names, config_.frame_id);
}

void StateAggregator::set_config(const AggregatorConfig & config)
{
  config_ = config;
  est_input_period_ns_ =
    static_cast<int64_t>(std::llround(std::max(0.1, config_.expected_driver_period_ms) * 1e6));
  if (config_.robot_record_rate_hz > 0.0 && has_published_) {
    const int64_t target_period_ns = static_cast<int64_t>(std::llround(1e9 / config_.robot_record_rate_hz));
    next_target_mono_ns_ = last_publish_mono_ns_ + target_period_ns;
  }
}

void StateAggregator::set_gravity_compensator(const GravityCompensator * compensator)
{
  compensator_ = compensator;
}

std::optional<rm_screw_interfaces::msg::SyncedRobotState> StateAggregator::prepare_slot(
  TopicSlot slot, int64_t ros_now_ns, int64_t mono_now_ns)
{
  std::optional<rm_screw_interfaces::msg::SyncedRobotState> flushed;
  const std::size_t idx = static_cast<std::size_t>(slot);

  // Start a new round strictly on duplicate slot arrival (or check_partial_timeout),
  // so out-of-order DDS callbacks never split a healthy 12-topic round into partial frames.
  if (pending_.received[idx]) {
    flushed = emit_pending(ros_now_ns, mono_now_ns, /*is_partial=*/true);
  }

  if (!pending_.any_received) {
    pending_.any_received = true;
    pending_.first_arrival_mono_ns = mono_now_ns;
  }
  pending_.last_arrival_mono_ns = mono_now_ns;
  pending_.received[idx] = true;
  return flushed;
}

std::optional<rm_screw_interfaces::msg::SyncedRobotState> StateAggregator::finalize_if_complete(
  int64_t ros_now_ns, int64_t mono_now_ns)
{
  if (pending_.all_received()) {
    return emit_pending(ros_now_ns, mono_now_ns, /*is_partial=*/false);
  }
  return std::nullopt;
}

std::optional<rm_screw_interfaces::msg::SyncedRobotState> StateAggregator::emit_pending(
  int64_t ros_now_ns, int64_t mono_now_ns, bool is_partial)
{
  if (!pending_.any_received) {
    return std::nullopt;
  }

  const double frame_span_ms =
    static_cast<double>(std::max<int64_t>(0, pending_.last_arrival_mono_ns - pending_.first_arrival_mono_ns)) * 1e-6;

  rm_screw_interfaces::msg::SyncedRobotState out = pending_.msg;
  pending_.reset(config_.joint_names, config_.frame_id);

  if (is_partial) {
    ++partial_flush_count_;
  }

  if (has_round_arrival_) {
    const int64_t dt_in = mono_now_ns - last_round_mono_ns_;
    if (dt_in > 0 && dt_in >= est_input_period_ns_ / 5 && dt_in <= est_input_period_ns_ * 3) {
      est_input_period_ns_ = static_cast<int64_t>(
        std::llround(0.8 * static_cast<double>(est_input_period_ns_) + 0.2 * static_cast<double>(dt_in)));
    }
  }
  has_round_arrival_ = true;
  last_round_mono_ns_ = mono_now_ns;

  double sample_error_ms = 0.0;
  double expected_out_period_ms = config_.expected_driver_period_ms;

  if (config_.robot_record_rate_hz > 0.0) {
    const int64_t target_period_ns =
      static_cast<int64_t>(std::llround(1e9 / config_.robot_record_rate_hz));
    const int64_t half_in_ns = est_input_period_ns_ / 2;
    expected_out_period_ms = std::max(
      config_.expected_driver_period_ms, 1000.0 / config_.robot_record_rate_hz);

    if (has_published_) {
      if (mono_now_ns < (next_target_mono_ns_ - half_in_ns)) {
        ++throttled_count_;
        return std::nullopt;
      }
      sample_error_ms = std::abs(static_cast<double>(mono_now_ns - next_target_mono_ns_)) * 1e-6;
      next_target_mono_ns_ += target_period_ns;
      // Avoid burst catch-up if next_target_mono_ns_ fell behind (or nearly behind) mono_now_ns.
      if (next_target_mono_ns_ <= (mono_now_ns + half_in_ns)) {
        next_target_mono_ns_ = mono_now_ns + target_period_ns;
      }
    } else {
      sample_error_ms = 0.0;
      next_target_mono_ns_ = mono_now_ns + target_period_ns;
    }
  }

  const double period_jitter_ms = has_published_
    ? std::abs(static_cast<double>(mono_now_ns - last_publish_mono_ns_) * 1e-6 - expected_out_period_ms)
    : 0.0;

  const bool all_core_valid =
    out.joint_positions_valid &&
    out.joint_velocities_valid &&
    out.joint_currents_valid &&
    out.joint_voltages_valid &&
    out.joint_temperatures_valid &&
    out.joint_en_flags_valid &&
    out.joint_error_codes_valid &&
    out.end_effector_pose_valid &&
    out.raw_six_force_valid &&
    out.zero_six_force_valid &&
    out.force_coordinate_valid &&
    out.arm_current_status_valid;

  const bool span_bad = frame_span_ms > config_.max_frame_span_ms;
  const double jitter_limit_ms = std::max(
    config_.min_period_jitter_ms, expected_out_period_ms * config_.max_period_jitter_ratio);
  const bool jitter_bad = has_published_ && (period_jitter_ms > jitter_limit_ms);
  const bool sample_bad = (config_.robot_record_rate_hz > 0.0) && has_published_ &&
    (sample_error_ms > config_.max_sample_error_ms);

  out.frame_span_ms = frame_span_ms;
  out.period_jitter_ms = period_jitter_ms;
  out.sample_error_ms = sample_error_ms;
  out.timing_over_threshold = (!all_core_valid) || span_bad || jitter_bad || sample_bad;
  if (out.timing_over_threshold) {
    ++over_threshold_count_;
  }

  int64_t stamp_ns = std::max<int64_t>(0, ros_now_ns);
  if (has_published_ && stamp_ns <= last_publish_ros_ns_) {
    stamp_ns = last_publish_ros_ns_ + 1;
  }
  out.header.stamp.sec = static_cast<int32_t>(stamp_ns / 1000000000LL);
  out.header.stamp.nanosec = static_cast<uint32_t>(stamp_ns % 1000000000LL);
  out.header.frame_id = config_.frame_id;
  out.seq_id = ++seq_id_;

  if (compensator_ != nullptr) {
    out.active_tool_profile = compensator_->active_profile_name();
    if (out.raw_six_force_valid && out.end_effector_pose_valid && compensator_->is_active_valid()) {
      const std::array<double, 4> quat_xyzw{
        out.end_effector_pose.orientation.x,
        out.end_effector_pose.orientation.y,
        out.end_effector_pose.orientation.z,
        out.end_effector_pose.orientation.w};
      out.gravity_comp_valid = compensator_->compensate(
        quat_xyzw, out.raw_six_force, out.compensated_six_force);
    } else {
      out.gravity_comp_valid = false;
      out.compensated_six_force.fill(kNaN);
    }
  } else {
    out.active_tool_profile = "uncalibrated";
    out.gravity_comp_valid = false;
    out.compensated_six_force.fill(kNaN);
  }

  has_published_ = true;
  last_publish_ros_ns_ = stamp_ns;
  last_publish_mono_ns_ = mono_now_ns;
  return out;
}

std::optional<rm_screw_interfaces::msg::SyncedRobotState> StateAggregator::on_joint_states(
  const sensor_msgs::msg::JointState & msg, int64_t ros_now_ns, int64_t mono_now_ns)
{
  const int64_t mono_ns = resolve_mono_ns(ros_now_ns, mono_now_ns);
  auto flushed = prepare_slot(TopicSlot::kJointStates, ros_now_ns, mono_ns);

  if (!msg.name.empty()) {
    std::array<double, 6> mapped{};
    mapped.fill(kNaN);
    std::size_t matched = 0;
    for (std::size_t i = 0; i < 6; ++i) {
      const std::string & target = config_.joint_names[i];
      for (std::size_t j = 0; j < msg.name.size() && j < msg.position.size(); ++j) {
        if (msg.name[j] == target) {
          mapped[i] = msg.position[j];
          ++matched;
          break;
        }
      }
    }
    if (matched == 6) {
      pending_.msg.joint_positions = mapped;
      pending_.msg.joint_positions_valid = all_finite(pending_.msg.joint_positions);
      if (!pending_.msg.joint_positions_valid) {
        pending_.msg.joint_positions.fill(kNaN);
      }
      pending_.msg.joint_names = config_.joint_names;
    } else {
      pending_.msg.joint_positions.fill(kNaN);
      pending_.msg.joint_positions_valid = false;
    }
  } else if (msg.position.size() >= 6) {
    for (std::size_t i = 0; i < 6; ++i) {
      pending_.msg.joint_positions[i] = msg.position[i];
    }
    pending_.msg.joint_positions_valid = all_finite(pending_.msg.joint_positions);
    if (!pending_.msg.joint_positions_valid) {
      pending_.msg.joint_positions.fill(kNaN);
    }
  }

  auto completed = finalize_if_complete(ros_now_ns, mono_ns);
  return completed.has_value() ? completed : flushed;
}

std::optional<rm_screw_interfaces::msg::SyncedRobotState> StateAggregator::on_joint_speed(
  const rm_ros_interfaces::msg::Jointspeed & msg, int64_t ros_now_ns, int64_t mono_now_ns)
{
  const int64_t mono_ns = resolve_mono_ns(ros_now_ns, mono_now_ns);
  auto flushed = prepare_slot(TopicSlot::kJointSpeed, ros_now_ns, mono_ns);
  if (msg.joint_speed.size() >= 6) {
    for (std::size_t i = 0; i < 6; ++i) {
      pending_.msg.joint_velocities[i] = static_cast<double>(msg.joint_speed[i]) * kDegToRad;
    }
    pending_.msg.joint_velocities_valid = all_finite(pending_.msg.joint_velocities);
    if (!pending_.msg.joint_velocities_valid) {
      pending_.msg.joint_velocities.fill(kNaN);
    }
  }
  auto completed = finalize_if_complete(ros_now_ns, mono_ns);
  return completed.has_value() ? completed : flushed;
}

std::optional<rm_screw_interfaces::msg::SyncedRobotState> StateAggregator::on_joint_current(
  const rm_ros_interfaces::msg::Jointcurrent & msg, int64_t ros_now_ns, int64_t mono_now_ns)
{
  const int64_t mono_ns = resolve_mono_ns(ros_now_ns, mono_now_ns);
  auto flushed = prepare_slot(TopicSlot::kJointCurrent, ros_now_ns, mono_ns);
  if (msg.joint_current.size() >= 6) {
    for (std::size_t i = 0; i < 6; ++i) {
      pending_.msg.joint_currents[i] = static_cast<double>(msg.joint_current[i]);
    }
    pending_.msg.joint_currents_valid = all_finite(pending_.msg.joint_currents);
    if (!pending_.msg.joint_currents_valid) {
      pending_.msg.joint_currents.fill(kNaN);
    }
  }
  auto completed = finalize_if_complete(ros_now_ns, mono_ns);
  return completed.has_value() ? completed : flushed;
}

std::optional<rm_screw_interfaces::msg::SyncedRobotState> StateAggregator::on_joint_voltage(
  const rm_ros_interfaces::msg::Jointvoltage & msg, int64_t ros_now_ns, int64_t mono_now_ns)
{
  const int64_t mono_ns = resolve_mono_ns(ros_now_ns, mono_now_ns);
  auto flushed = prepare_slot(TopicSlot::kJointVoltage, ros_now_ns, mono_ns);
  if (msg.joint_voltage.size() >= 6) {
    for (std::size_t i = 0; i < 6; ++i) {
      pending_.msg.joint_voltages[i] = static_cast<double>(msg.joint_voltage[i]);
    }
    pending_.msg.joint_voltages_valid = all_finite(pending_.msg.joint_voltages);
    if (!pending_.msg.joint_voltages_valid) {
      pending_.msg.joint_voltages.fill(kNaN);
    }
  }
  auto completed = finalize_if_complete(ros_now_ns, mono_ns);
  return completed.has_value() ? completed : flushed;
}

std::optional<rm_screw_interfaces::msg::SyncedRobotState> StateAggregator::on_joint_temperature(
  const rm_ros_interfaces::msg::Jointtemperature & msg, int64_t ros_now_ns, int64_t mono_now_ns)
{
  const int64_t mono_ns = resolve_mono_ns(ros_now_ns, mono_now_ns);
  auto flushed = prepare_slot(TopicSlot::kJointTemperature, ros_now_ns, mono_ns);
  if (msg.joint_temperature.size() >= 6) {
    for (std::size_t i = 0; i < 6; ++i) {
      pending_.msg.joint_temperatures[i] = static_cast<double>(msg.joint_temperature[i]);
    }
    pending_.msg.joint_temperatures_valid = all_finite(pending_.msg.joint_temperatures);
    if (!pending_.msg.joint_temperatures_valid) {
      pending_.msg.joint_temperatures.fill(kNaN);
    }
  }
  auto completed = finalize_if_complete(ros_now_ns, mono_ns);
  return completed.has_value() ? completed : flushed;
}

std::optional<rm_screw_interfaces::msg::SyncedRobotState> StateAggregator::on_joint_en_flag(
  const rm_ros_interfaces::msg::Jointenflag & msg, int64_t ros_now_ns, int64_t mono_now_ns)
{
  const int64_t mono_ns = resolve_mono_ns(ros_now_ns, mono_now_ns);
  auto flushed = prepare_slot(TopicSlot::kJointEnFlag, ros_now_ns, mono_ns);
  if (msg.joint_en_flag.size() >= 6) {
    for (std::size_t i = 0; i < 6; ++i) {
      pending_.msg.joint_en_flags[i] = msg.joint_en_flag[i];
    }
    pending_.msg.joint_en_flags_valid = true;
  }
  auto completed = finalize_if_complete(ros_now_ns, mono_ns);
  return completed.has_value() ? completed : flushed;
}

std::optional<rm_screw_interfaces::msg::SyncedRobotState> StateAggregator::on_joint_error_code(
  const rm_ros_interfaces::msg::Jointerrorcode & msg, int64_t ros_now_ns, int64_t mono_now_ns)
{
  const int64_t mono_ns = resolve_mono_ns(ros_now_ns, mono_now_ns);
  auto flushed = prepare_slot(TopicSlot::kJointErrorCode, ros_now_ns, mono_ns);
  if (msg.joint_error.size() >= 6) {
    for (std::size_t i = 0; i < 6; ++i) {
      pending_.msg.joint_error_codes[i] = msg.joint_error[i];
    }
    pending_.msg.joint_error_codes_valid = true;
  }
  auto completed = finalize_if_complete(ros_now_ns, mono_ns);
  return completed.has_value() ? completed : flushed;
}

std::optional<rm_screw_interfaces::msg::SyncedRobotState> StateAggregator::on_arm_position(
  const geometry_msgs::msg::Pose & msg, int64_t ros_now_ns, int64_t mono_now_ns)
{
  const int64_t mono_ns = resolve_mono_ns(ros_now_ns, mono_now_ns);
  auto flushed = prepare_slot(TopicSlot::kArmPosition, ros_now_ns, mono_ns);
  const bool valid =
    std::isfinite(msg.position.x) && std::isfinite(msg.position.y) && std::isfinite(msg.position.z) &&
    std::isfinite(msg.orientation.x) && std::isfinite(msg.orientation.y) &&
    std::isfinite(msg.orientation.z) && std::isfinite(msg.orientation.w);
  if (valid) {
    pending_.msg.end_effector_pose = msg;
    pending_.msg.end_effector_pose_valid = true;
  }
  auto completed = finalize_if_complete(ros_now_ns, mono_ns);
  return completed.has_value() ? completed : flushed;
}

std::optional<rm_screw_interfaces::msg::SyncedRobotState> StateAggregator::on_six_force(
  const rm_ros_interfaces::msg::Sixforce & msg, int64_t ros_now_ns, int64_t mono_now_ns)
{
  const int64_t mono_ns = resolve_mono_ns(ros_now_ns, mono_now_ns);
  auto flushed = prepare_slot(TopicSlot::kSixForce, ros_now_ns, mono_ns);
  copy_six_force(msg, pending_.msg.raw_six_force);
  pending_.msg.raw_six_force_valid = all_finite(pending_.msg.raw_six_force);
  if (!pending_.msg.raw_six_force_valid) {
    pending_.msg.raw_six_force.fill(kNaN);
  }
  auto completed = finalize_if_complete(ros_now_ns, mono_ns);
  return completed.has_value() ? completed : flushed;
}

std::optional<rm_screw_interfaces::msg::SyncedRobotState> StateAggregator::on_six_zero_force(
  const rm_ros_interfaces::msg::Sixforce & msg, int64_t ros_now_ns, int64_t mono_now_ns)
{
  const int64_t mono_ns = resolve_mono_ns(ros_now_ns, mono_now_ns);
  auto flushed = prepare_slot(TopicSlot::kSixZeroForce, ros_now_ns, mono_ns);
  copy_six_force(msg, pending_.msg.zero_six_force);
  pending_.msg.zero_six_force_valid = all_finite(pending_.msg.zero_six_force);
  if (!pending_.msg.zero_six_force_valid) {
    pending_.msg.zero_six_force.fill(kNaN);
  }
  auto completed = finalize_if_complete(ros_now_ns, mono_ns);
  return completed.has_value() ? completed : flushed;
}

std::optional<rm_screw_interfaces::msg::SyncedRobotState> StateAggregator::on_arm_coordinate(
  const std_msgs::msg::UInt16 & msg, int64_t ros_now_ns, int64_t mono_now_ns)
{
  const int64_t mono_ns = resolve_mono_ns(ros_now_ns, mono_now_ns);
  auto flushed = prepare_slot(TopicSlot::kArmCoordinate, ros_now_ns, mono_ns);
  pending_.msg.force_coordinate = msg.data;
  pending_.msg.force_coordinate_valid = true;
  auto completed = finalize_if_complete(ros_now_ns, mono_ns);
  return completed.has_value() ? completed : flushed;
}

std::optional<rm_screw_interfaces::msg::SyncedRobotState> StateAggregator::on_arm_current_status(
  const rm_ros_interfaces::msg::Armcurrentstatus & msg, int64_t ros_now_ns, int64_t mono_now_ns)
{
  const int64_t mono_ns = resolve_mono_ns(ros_now_ns, mono_now_ns);
  auto flushed = prepare_slot(TopicSlot::kArmCurrentStatus, ros_now_ns, mono_ns);
  pending_.msg.arm_current_status = msg.arm_current_status;
  pending_.msg.arm_current_status_valid = true;
  auto completed = finalize_if_complete(ros_now_ns, mono_ns);
  return completed.has_value() ? completed : flushed;
}

std::optional<rm_screw_interfaces::msg::SyncedRobotState> StateAggregator::check_partial_timeout(
  int64_t ros_now_ns, int64_t mono_now_ns)
{
  if (!pending_.any_received || config_.partial_frame_timeout_ms <= 0.0) {
    return std::nullopt;
  }
  const int64_t mono_ns = resolve_mono_ns(ros_now_ns, mono_now_ns);
  const int64_t timeout_ns =
    static_cast<int64_t>(std::llround(config_.partial_frame_timeout_ms * 1e6));
  if ((mono_ns - pending_.first_arrival_mono_ns) >= timeout_ns) {
    return emit_pending(ros_now_ns, mono_ns, /*is_partial=*/true);
  }
  return std::nullopt;
}

}  // namespace rm_data_recorder
