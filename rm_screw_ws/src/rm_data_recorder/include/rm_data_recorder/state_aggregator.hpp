#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>

#include "geometry_msgs/msg/pose.hpp"
#include "rm_data_recorder/gravity_compensator.hpp"
#include "rm_ros_interfaces/msg/armcurrentstatus.hpp"
#include "rm_ros_interfaces/msg/jointcurrent.hpp"
#include "rm_ros_interfaces/msg/jointenflag.hpp"
#include "rm_ros_interfaces/msg/jointerrorcode.hpp"
#include "rm_ros_interfaces/msg/jointspeed.hpp"
#include "rm_ros_interfaces/msg/jointtemperature.hpp"
#include "rm_ros_interfaces/msg/jointvoltage.hpp"
#include "rm_ros_interfaces/msg/sixforce.hpp"
#include "rm_screw_interfaces/msg/synced_robot_state.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/u_int16.hpp"

namespace rm_data_recorder
{

enum class TopicSlot : std::size_t
{
  kJointStates = 0,
  kJointSpeed = 1,
  kJointCurrent = 2,
  kJointVoltage = 3,
  kJointTemperature = 4,
  kJointEnFlag = 5,
  kJointErrorCode = 6,
  kArmPosition = 7,
  kSixForce = 8,
  kSixZeroForce = 9,
  kArmCoordinate = 10,
  kArmCurrentStatus = 11,
  kCount = 12
};

struct AggregatorConfig
{
  double expected_driver_period_ms{5.0};  // wired from udp_cycle_ms (5ms=200Hz, 10ms=100Hz)
  double robot_record_rate_hz{0.0};       // 0.0 = lossless full-rate pass-through
  double partial_frame_timeout_ms{15.0};  // flush incomplete round once after timeout
  double max_frame_span_ms{2.0};          // intra-round 12-topic span threshold
  double max_period_jitter_ratio{0.20};   // |dt - T_exp| / T_exp threshold (20%)
  double min_period_jitter_ms{2.0};      // minimum jitter floor (ms) for non-RT OS scheduling
  double max_sample_error_ms{1.5};        // target cadence error threshold when decimating
  std::string frame_id{"base_link"};
  std::array<std::string, 6> joint_names{
    "joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};
};

class StateAggregator
{
public:
  explicit StateAggregator(
    const AggregatorConfig & config,
    const GravityCompensator * compensator = nullptr);

  void set_config(const AggregatorConfig & config);
  void set_gravity_compensator(const GravityCompensator * compensator);

  // Each callback accepts ROS clock timestamp (for header.stamp) and optional monotonic steady_clock
  // timestamp (for frame span, period jitter, partial timeout, and decimation). If mono_now_ns < 0,
  // ros_now_ns is used for both (preserving backwards compatibility with single-clock callers/tests).
  std::optional<rm_screw_interfaces::msg::SyncedRobotState> on_joint_states(
    const sensor_msgs::msg::JointState & msg, int64_t ros_now_ns, int64_t mono_now_ns = -1);

  std::optional<rm_screw_interfaces::msg::SyncedRobotState> on_joint_speed(
    const rm_ros_interfaces::msg::Jointspeed & msg, int64_t ros_now_ns, int64_t mono_now_ns = -1);

  std::optional<rm_screw_interfaces::msg::SyncedRobotState> on_joint_current(
    const rm_ros_interfaces::msg::Jointcurrent & msg, int64_t ros_now_ns, int64_t mono_now_ns = -1);

  std::optional<rm_screw_interfaces::msg::SyncedRobotState> on_joint_voltage(
    const rm_ros_interfaces::msg::Jointvoltage & msg, int64_t ros_now_ns, int64_t mono_now_ns = -1);

  std::optional<rm_screw_interfaces::msg::SyncedRobotState> on_joint_temperature(
    const rm_ros_interfaces::msg::Jointtemperature & msg, int64_t ros_now_ns, int64_t mono_now_ns = -1);

  std::optional<rm_screw_interfaces::msg::SyncedRobotState> on_joint_en_flag(
    const rm_ros_interfaces::msg::Jointenflag & msg, int64_t ros_now_ns, int64_t mono_now_ns = -1);

  std::optional<rm_screw_interfaces::msg::SyncedRobotState> on_joint_error_code(
    const rm_ros_interfaces::msg::Jointerrorcode & msg, int64_t ros_now_ns, int64_t mono_now_ns = -1);

  std::optional<rm_screw_interfaces::msg::SyncedRobotState> on_arm_position(
    const geometry_msgs::msg::Pose & msg, int64_t ros_now_ns, int64_t mono_now_ns = -1);

  std::optional<rm_screw_interfaces::msg::SyncedRobotState> on_six_force(
    const rm_ros_interfaces::msg::Sixforce & msg, int64_t ros_now_ns, int64_t mono_now_ns = -1);

  std::optional<rm_screw_interfaces::msg::SyncedRobotState> on_six_zero_force(
    const rm_ros_interfaces::msg::Sixforce & msg, int64_t ros_now_ns, int64_t mono_now_ns = -1);

  std::optional<rm_screw_interfaces::msg::SyncedRobotState> on_arm_coordinate(
    const std_msgs::msg::UInt16 & msg, int64_t ros_now_ns, int64_t mono_now_ns = -1);

  std::optional<rm_screw_interfaces::msg::SyncedRobotState> on_arm_current_status(
    const rm_ros_interfaces::msg::Armcurrentstatus & msg, int64_t ros_now_ns, int64_t mono_now_ns = -1);

  /// Flushes a lingering incomplete frame ONCE if it exceeded partial_frame_timeout_ms.
  /// Returns std::nullopt when no pending data exists or timeout has not elapsed.
  std::optional<rm_screw_interfaces::msg::SyncedRobotState> check_partial_timeout(
    int64_t ros_now_ns, int64_t mono_now_ns = -1);

  uint64_t emitted_count() const { return seq_id_; }
  uint64_t throttled_count() const { return throttled_count_; }
  uint64_t partial_flush_count() const { return partial_flush_count_; }
  uint64_t over_threshold_count() const { return over_threshold_count_; }

private:
  struct PendingFrame
  {
    std::array<bool, static_cast<std::size_t>(TopicSlot::kCount)> received{};
    bool any_received{false};
    int64_t first_arrival_mono_ns{0};
    int64_t last_arrival_mono_ns{0};

    rm_screw_interfaces::msg::SyncedRobotState msg;

    PendingFrame() { reset({"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"}, "base_link"); }
    void reset(const std::array<std::string, 6> & joint_names, const std::string & frame_id);
    bool all_received() const;
  };

  std::optional<rm_screw_interfaces::msg::SyncedRobotState> prepare_slot(
    TopicSlot slot, int64_t ros_now_ns, int64_t mono_now_ns);

  std::optional<rm_screw_interfaces::msg::SyncedRobotState> finalize_if_complete(
    int64_t ros_now_ns, int64_t mono_now_ns);

  std::optional<rm_screw_interfaces::msg::SyncedRobotState> emit_pending(
    int64_t ros_now_ns, int64_t mono_now_ns, bool is_partial);

  AggregatorConfig config_;
  const GravityCompensator * compensator_{nullptr};
  PendingFrame pending_;
  uint64_t seq_id_{0};
  uint64_t throttled_count_{0};
  uint64_t partial_flush_count_{0};
  uint64_t over_threshold_count_{0};

  bool has_round_arrival_{false};
  int64_t last_round_mono_ns_{0};
  int64_t est_input_period_ns_{5000000};

  bool has_published_{false};
  int64_t last_publish_ros_ns_{0};
  int64_t last_publish_mono_ns_{0};
  int64_t next_target_mono_ns_{0};
};

}  // namespace rm_data_recorder
