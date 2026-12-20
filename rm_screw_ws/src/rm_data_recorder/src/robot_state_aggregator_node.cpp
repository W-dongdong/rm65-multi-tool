#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_set>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rm_data_recorder/gravity_compensator.hpp"
#include "rm_data_recorder/state_aggregator.hpp"
#include "rm_screw_interfaces/msg/tool_system_state.hpp"
#include "rm_screw_interfaces/srv/set_tool_profile.hpp"

namespace rm_data_recorder
{

namespace
{

bool is_known_auto_profile(const std::string & tool_id)
{
  static const std::unordered_set<std::string> kKnown{
    "empty_quicklink",
    "suction_evs01",
    "gripper_90d",
    "screwdriver",
  };
  return kKnown.find(tool_id) != kKnown.end();
}

}  // namespace

class RobotStateAggregatorNode : public rclcpp::Node
{
public:
  RobotStateAggregatorNode()
  : Node("robot_state_aggregator_node")
  {
    this->declare_parameter<double>("expected_driver_period_ms", 5.0);
    this->declare_parameter<double>("robot_record_rate_hz", 0.0);
    this->declare_parameter<double>("partial_frame_timeout_ms", 15.0);
    this->declare_parameter<double>("max_frame_span_ms", 2.0);
    this->declare_parameter<double>("max_period_jitter_ratio", 0.20);
    this->declare_parameter<double>("min_period_jitter_ms", 2.0);
    this->declare_parameter<double>("max_sample_error_ms", 1.5);
    this->declare_parameter<std::string>("frame_id", "base_link");
    this->declare_parameter<std::string>("gravity_params_file", "");
    this->declare_parameter<std::string>("tool_profile", "uncalibrated");
    this->declare_parameter<std::vector<std::string>>(
      "joint_names", {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"});

    AggregatorConfig cfg;
    cfg.expected_driver_period_ms = this->get_parameter("expected_driver_period_ms").as_double();
    cfg.robot_record_rate_hz = this->get_parameter("robot_record_rate_hz").as_double();
    cfg.partial_frame_timeout_ms = this->get_parameter("partial_frame_timeout_ms").as_double();
    cfg.max_frame_span_ms = this->get_parameter("max_frame_span_ms").as_double();
    cfg.max_period_jitter_ratio = this->get_parameter("max_period_jitter_ratio").as_double();
    cfg.min_period_jitter_ms = this->get_parameter("min_period_jitter_ms").as_double();
    cfg.max_sample_error_ms = this->get_parameter("max_sample_error_ms").as_double();
    cfg.frame_id = this->get_parameter("frame_id").as_string();
    const auto jnames = this->get_parameter("joint_names").as_string_array();
    for (std::size_t i = 0; i < 6 && i < jnames.size(); ++i) {
      cfg.joint_names[i] = jnames[i];
    }

    gravity_params_file_ = this->get_parameter("gravity_params_file").as_string();
    const std::string initial_profile = this->get_parameter("tool_profile").as_string();

    if (!gravity_params_file_.empty()) {
      std::string err;
      if (!compensator_.load_from_yaml(gravity_params_file_, err)) {
        RCLCPP_WARN(this->get_logger(), "Gravity YAML load warning: %s", err.c_str());
      } else {
        RCLCPP_INFO(
          this->get_logger(), "Loaded %zu gravity profile(s) from %s",
          compensator_.profile_count(), gravity_params_file_.c_str());
      }
    }

    std::string profile_msg;
    compensator_.set_active_profile(initial_profile, profile_msg);
    RCLCPP_INFO(this->get_logger(), "%s", profile_msg.c_str());

    aggregator_ = std::make_unique<StateAggregator>(cfg, &compensator_);

    auto qos = rclcpp::QoS(rclcpp::KeepLast(50)).reliable();
    auto arm_status_qos = rclcpp::SensorDataQoS().keep_last(50);
    auto tool_qos = rclcpp::QoS(rclcpp::KeepLast(20)).reliable();

    pub_ = this->create_publisher<rm_screw_interfaces::msg::SyncedRobotState>(
      "/synced_robot_state", qos);

    set_tool_srv_ = this->create_service<rm_screw_interfaces::srv::SetToolProfile>(
      "/robot_state_aggregator/set_tool_profile",
      std::bind(
        &RobotStateAggregatorNode::handle_set_tool_profile, this,
        std::placeholders::_1, std::placeholders::_2));

    sub_joint_states_ = this->create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", qos,
      [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        publish_if_present(aggregator_->on_joint_states(*msg, ros_now_ns(), mono_now_ns()));
      });

    sub_joint_speed_ = this->create_subscription<rm_ros_interfaces::msg::Jointspeed>(
      "/rm_driver/udp_joint_speed", qos,
      [this](const rm_ros_interfaces::msg::Jointspeed::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        publish_if_present(aggregator_->on_joint_speed(*msg, ros_now_ns(), mono_now_ns()));
      });

    sub_joint_current_ = this->create_subscription<rm_ros_interfaces::msg::Jointcurrent>(
      "/rm_driver/udp_joint_current", qos,
      [this](const rm_ros_interfaces::msg::Jointcurrent::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        publish_if_present(aggregator_->on_joint_current(*msg, ros_now_ns(), mono_now_ns()));
      });

    sub_joint_voltage_ = this->create_subscription<rm_ros_interfaces::msg::Jointvoltage>(
      "/rm_driver/udp_joint_voltage", qos,
      [this](const rm_ros_interfaces::msg::Jointvoltage::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        publish_if_present(aggregator_->on_joint_voltage(*msg, ros_now_ns(), mono_now_ns()));
      });

    sub_joint_temp_ = this->create_subscription<rm_ros_interfaces::msg::Jointtemperature>(
      "/rm_driver/udp_joint_temperature", qos,
      [this](const rm_ros_interfaces::msg::Jointtemperature::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        publish_if_present(aggregator_->on_joint_temperature(*msg, ros_now_ns(), mono_now_ns()));
      });

    sub_joint_en_ = this->create_subscription<rm_ros_interfaces::msg::Jointenflag>(
      "/rm_driver/udp_joint_en_flag", qos,
      [this](const rm_ros_interfaces::msg::Jointenflag::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        publish_if_present(aggregator_->on_joint_en_flag(*msg, ros_now_ns(), mono_now_ns()));
      });

    sub_joint_err_ = this->create_subscription<rm_ros_interfaces::msg::Jointerrorcode>(
      "/rm_driver/udp_joint_error_code", qos,
      [this](const rm_ros_interfaces::msg::Jointerrorcode::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        publish_if_present(aggregator_->on_joint_error_code(*msg, ros_now_ns(), mono_now_ns()));
      });

    sub_arm_pos_ = this->create_subscription<geometry_msgs::msg::Pose>(
      "/rm_driver/udp_arm_position", qos,
      [this](const geometry_msgs::msg::Pose::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        publish_if_present(aggregator_->on_arm_position(*msg, ros_now_ns(), mono_now_ns()));
      });

    sub_six_force_ = this->create_subscription<rm_ros_interfaces::msg::Sixforce>(
      "/rm_driver/udp_six_force", qos,
      [this](const rm_ros_interfaces::msg::Sixforce::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        publish_if_present(aggregator_->on_six_force(*msg, ros_now_ns(), mono_now_ns()));
      });

    sub_six_zero_force_ = this->create_subscription<rm_ros_interfaces::msg::Sixforce>(
      "/rm_driver/udp_six_zero_force", qos,
      [this](const rm_ros_interfaces::msg::Sixforce::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        publish_if_present(aggregator_->on_six_zero_force(*msg, ros_now_ns(), mono_now_ns()));
      });

    sub_arm_coord_ = this->create_subscription<std_msgs::msg::UInt16>(
      "/rm_driver/udp_arm_coordinate", qos,
      [this](const std_msgs::msg::UInt16::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        publish_if_present(aggregator_->on_arm_coordinate(*msg, ros_now_ns(), mono_now_ns()));
      });

    // Gen-3 rm_driver publishes /rm_driver/udp_arm_current_status with BEST_EFFORT QoS.
    sub_arm_status_ = this->create_subscription<rm_ros_interfaces::msg::Armcurrentstatus>(
      "/rm_driver/udp_arm_current_status", arm_status_qos,
      [this](const rm_ros_interfaces::msg::Armcurrentstatus::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        publish_if_present(aggregator_->on_arm_current_status(*msg, ros_now_ns(), mono_now_ns()));
      });

    // Fixes startup-order race where tool_manager starts before data_recorder.
    sub_tool_state_ = this->create_subscription<rm_screw_interfaces::msg::ToolSystemState>(
      "/tool_manager/state", tool_qos,
      [this](const rm_screw_interfaces::msg::ToolSystemState::SharedPtr msg) {
        if (!msg->state_valid || !is_known_auto_profile(msg->active_tool_id)) {
          return;
        }
        std::lock_guard<std::mutex> lock(mutex_);
        if (compensator_.active_profile_name() == "uncalibrated" || !compensator_.is_active_valid()) {
          if (!compensator_.has_profile(msg->active_tool_id)) {
            return;
          }
          std::string switch_msg;
          if (compensator_.set_active_profile(msg->active_tool_id, switch_msg)) {
            RCLCPP_INFO(
              this->get_logger(),
              "Auto-switched gravity profile from /tool_manager/state: %s",
              switch_msg.c_str());
          }
        }
      });

    timeout_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(5),
      [this]() {
        std::lock_guard<std::mutex> lock(mutex_);
        publish_if_present(aggregator_->check_partial_timeout(ros_now_ns(), mono_now_ns()));
      });

    RCLCPP_INFO(
      this->get_logger(),
      "robot_state_aggregator_node ready (exp_period_ms=%.1f, rate_hz=%.2f, span_max=%.2fms, "
      "jitter_ratio=%.2f, sample_err_max=%.2fms, tool_profile=%s)",
      cfg.expected_driver_period_ms, cfg.robot_record_rate_hz, cfg.max_frame_span_ms,
      cfg.max_period_jitter_ratio, cfg.max_sample_error_ms,
      compensator_.active_profile_name().c_str());
  }

private:
  int64_t ros_now_ns() { return this->get_clock()->now().nanoseconds(); }
  static int64_t mono_now_ns()
  {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  void publish_if_present(
    const std::optional<rm_screw_interfaces::msg::SyncedRobotState> & maybe_msg)
  {
    if (maybe_msg.has_value()) {
      pub_->publish(*maybe_msg);
    }
  }

  void handle_set_tool_profile(
    const std::shared_ptr<rm_screw_interfaces::srv::SetToolProfile::Request> req,
    std::shared_ptr<rm_screw_interfaces::srv::SetToolProfile::Response> res)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (req->reload_yaml && !gravity_params_file_.empty()) {
      std::string err;
      if (!compensator_.load_from_yaml(gravity_params_file_, err)) {
        res->success = false;
        res->gravity_comp_valid = compensator_.is_active_valid();
        res->active_tool_profile = compensator_.active_profile_name();
        res->message = err;
        RCLCPP_ERROR(this->get_logger(), "Reload gravity YAML failed: %s", err.c_str());
        return;
      }
    }

    std::string msg;
    const bool ok = compensator_.set_active_profile(req->tool_profile, msg);
    res->success = ok;
    res->gravity_comp_valid = compensator_.is_active_valid();
    res->active_tool_profile = compensator_.active_profile_name();
    res->message = msg;
    if (ok) {
      RCLCPP_INFO(this->get_logger(), "SetToolProfile: %s", msg.c_str());
    } else {
      RCLCPP_WARN(this->get_logger(), "SetToolProfile rejected: %s", msg.c_str());
    }
  }

  std::mutex mutex_;
  std::string gravity_params_file_;
  GravityCompensator compensator_;
  std::unique_ptr<StateAggregator> aggregator_;

  rclcpp::Publisher<rm_screw_interfaces::msg::SyncedRobotState>::SharedPtr pub_;
  rclcpp::Service<rm_screw_interfaces::srv::SetToolProfile>::SharedPtr set_tool_srv_;
  rclcpp::TimerBase::SharedPtr timeout_timer_;

  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_joint_states_;
  rclcpp::Subscription<rm_ros_interfaces::msg::Jointspeed>::SharedPtr sub_joint_speed_;
  rclcpp::Subscription<rm_ros_interfaces::msg::Jointcurrent>::SharedPtr sub_joint_current_;
  rclcpp::Subscription<rm_ros_interfaces::msg::Jointvoltage>::SharedPtr sub_joint_voltage_;
  rclcpp::Subscription<rm_ros_interfaces::msg::Jointtemperature>::SharedPtr sub_joint_temp_;
  rclcpp::Subscription<rm_ros_interfaces::msg::Jointenflag>::SharedPtr sub_joint_en_;
  rclcpp::Subscription<rm_ros_interfaces::msg::Jointerrorcode>::SharedPtr sub_joint_err_;
  rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr sub_arm_pos_;
  rclcpp::Subscription<rm_ros_interfaces::msg::Sixforce>::SharedPtr sub_six_force_;
  rclcpp::Subscription<rm_ros_interfaces::msg::Sixforce>::SharedPtr sub_six_zero_force_;
  rclcpp::Subscription<std_msgs::msg::UInt16>::SharedPtr sub_arm_coord_;
  rclcpp::Subscription<rm_ros_interfaces::msg::Armcurrentstatus>::SharedPtr sub_arm_status_;
  rclcpp::Subscription<rm_screw_interfaces::msg::ToolSystemState>::SharedPtr sub_tool_state_;
};

}  // namespace rm_data_recorder

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rm_data_recorder::RobotStateAggregatorNode>());
  rclcpp::shutdown();
  return 0;
}
