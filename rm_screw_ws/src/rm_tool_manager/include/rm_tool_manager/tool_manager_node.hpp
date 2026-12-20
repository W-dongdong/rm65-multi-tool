#pragma once

#include <atomic>
#include <chrono>
#include <deque>
#include <memory>
#include <mutex>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include "rm_ros_interfaces/msg/sixforce.hpp"
#include "rm_screw_interfaces/msg/tool_system_state.hpp"
#include "rm_screw_interfaces/srv/set_tool_profile.hpp"
#include "rm_screw_interfaces/srv/tool_control.hpp"

#include "rm_tool_manager/modbus_rtu_bus.hpp"
#include "rm_tool_manager/tool_config.hpp"
#include "rm_tool_manager/tool_drivers.hpp"

namespace rm_tool_manager
{

enum class ManagerPhase
{
  IDLE_UNMOUNTED = 0,
  SWITCHING,
  MOUNTED
};

struct WeightEstimate
{
  bool available{false};
  double mass_kg{0.0};
  std::string band{"unknown"};
  double age_ms{0.0};
  size_t sample_count{0};
};

class ToolManagerNode : public rclcpp::Node
{
public:
  explicit ToolManagerNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  // Constructor with explicit config and injected transport (e.g. MockModbusTransport in tests)
  ToolManagerNode(
    const ToolSystemConfig & cfg,
    std::shared_ptr<IModbusTransport> injected_transport,
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  std::shared_ptr<IModbusTransport> transport() const { return transport_; }
  std::shared_ptr<ModbusRtuBus> bus() const { return bus_; }
  std::string active_tool_id() const;
  bool state_valid() const;
  uint64_t published_state_count() const { return published_state_count_.load(); }
  rclcpp::CallbackGroup::SharedPtr transport_callback_group() const { return transport_cb_group_; }

  const ToolSystemConfig & config() const { return cfg_; }

private:
  struct ForceSample
  {
    std::chrono::steady_clock::time_point stamp;
    double fx{0.0};
    double fy{0.0};
    double fz{0.0};
  };

  void init_node(std::shared_ptr<IModbusTransport> injected_transport);

  void on_six_force(const rm_ros_interfaces::msg::Sixforce::SharedPtr msg);
  WeightEstimate estimate_mounted_weight() const;
  bool effective_fallback_without_force() const;
  bool interruptible_sleep_ms(int total_ms) const;
  bool wait_bus_idle_interruptible_locked(
    std::unique_lock<std::mutex> & lock, int max_wait_ms) const;

  void handle_tool_control_service(
    const std::shared_ptr<rm_screw_interfaces::srv::ToolControl::Request> req,
    std::shared_ptr<rm_screw_interfaces::srv::ToolControl::Response> resp);

  // Per-target handlers (called with lock held; long waits temporarily release lock)
  std::string handle_quicklink_action_locked(
    std::unique_lock<std::mutex> & lock,
    const rm_screw_interfaces::srv::ToolControl::Request & req,
    rm_screw_interfaces::srv::ToolControl::Response & resp);

  void handle_suction_action_locked(
    std::unique_lock<std::mutex> & lock,
    const rm_screw_interfaces::srv::ToolControl::Request & req,
    rm_screw_interfaces::srv::ToolControl::Response & resp);

  void handle_gripper_action_locked(
    std::unique_lock<std::mutex> & lock,
    const rm_screw_interfaces::srv::ToolControl::Request & req,
    rm_screw_interfaces::srv::ToolControl::Response & resp);

  void handle_screwdriver_action_locked(
    std::unique_lock<std::mutex> & lock,
    const rm_screw_interfaces::srv::ToolControl::Request & req,
    rm_screw_interfaces::srv::ToolControl::Response & resp);

  void on_heartbeat_timer();

  bool scan_and_activate_mounted_tool_locked(
    std::unique_lock<std::mutex> & lock,
    bool already_powered,
    std::string & detected_tool,
    std::string & detail_msg);

  void schedule_retry_scan_locked(
    bool rollback_power_on_fail,
    const std::string & explicit_tool = "");
  void clear_retry_scan_locked();

  rm_screw_interfaces::msg::ToolSystemState build_state_msg_locked() const;
  void publish_state_locked();
  void set_desired_sync_profile(const std::string & tool_profile);
  void trigger_cross_module_sync(const std::string & tool_profile);
  void retry_pending_cross_module_syncs();

  static bool is_mountable_tool(const std::string & tool_id);
  static bool is_emergency_cancel_request(
    const rm_screw_interfaces::srv::ToolControl::Request & req);
  static bool is_long_op_request(
    const rm_screw_interfaces::srv::ToolControl::Request & req);

  ToolSystemConfig cfg_;
  bool load_params_from_ros_{true};

  // Dedicated callback groups prevent service <-> subscription <-> timer deadlocks
  rclcpp::CallbackGroup::SharedPtr service_cb_group_;
  rclcpp::CallbackGroup::SharedPtr heartbeat_cb_group_;
  rclcpp::CallbackGroup::SharedPtr transport_cb_group_;
  rclcpp::CallbackGroup::SharedPtr sync_cb_group_;

  std::shared_ptr<IModbusTransport> transport_;
  std::shared_ptr<ModbusRtuBus> bus_;
  std::unique_ptr<QuickLinkL2Driver> quicklink_driver_;
  std::unique_ptr<JodellEvs01Driver> suction_driver_;
  std::unique_ptr<ChangingTekGripperDriver> gripper_driver_;
  std::unique_ptr<IScrewdriverDriver> screwdriver_driver_;

  // Strict lock hierarchy: always acquire manager_mutex_ BEFORE ModbusRtuBus::bus_mutex_.
  // force_mutex_ and sync_state_mutex_ are leaf locks only.
  mutable std::mutex manager_mutex_;
  ManagerPhase phase_{ManagerPhase::IDLE_UNMOUNTED};
  std::string active_tool_id_{"empty_quicklink"};
  bool bus_initialized_{false};
  bool state_valid_{false};
  bool last_ql_ready_for_scan_{false};
  int consecutive_hb_failures_{0};
  std::chrono::steady_clock::time_point tool_power_on_time_{};
  bool has_tool_power_on_time_{false};
  bool pending_retry_scan_{false};
  std::chrono::steady_clock::time_point retry_scan_due_time_{};
  bool retry_scan_rollback_power_on_fail_{false};
  std::string retry_scan_explicit_tool_;
  std::chrono::steady_clock::time_point next_hb_probe_time_{};
  bool has_next_hb_probe_time_{false};
  std::chrono::steady_clock::time_point last_bus_reset_time_{};
  bool has_last_bus_reset_time_{false};
  std::atomic<uint64_t> published_state_count_{0};
  std::atomic<bool> op_cancel_requested_{false};
  std::atomic<bool> long_op_in_progress_{false};

  mutable std::mutex force_mutex_;
  std::deque<ForceSample> force_samples_;

  mutable std::mutex sync_state_mutex_;
  std::string desired_sync_profile_{"empty_quicklink"};
  std::string synced_recorder_profile_;
  std::string synced_orchestrator_profile_;
  std::string synced_spacemouse_profile_;
  std::atomic<bool> recorder_sync_in_flight_{false};
  std::atomic<bool> orchestrator_sync_in_flight_{false};
  std::atomic<bool> spacemouse_sync_in_flight_{false};

  rclcpp::Publisher<rm_screw_interfaces::msg::ToolSystemState>::SharedPtr pub_state_;
  rclcpp::Subscription<rm_ros_interfaces::msg::Sixforce>::SharedPtr sub_six_force_;
  rclcpp::Service<rm_screw_interfaces::srv::ToolControl>::SharedPtr srv_tool_control_;
  rclcpp::TimerBase::SharedPtr heartbeat_timer_;

  // [TEMP_BENCH_BYPASS] Remove after real-hardware bench testing is complete.
  std::atomic<bool> bench_bypass_interlocks_{false};
  std::atomic<bool> screwdriver_bench_mode_{false};
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;

  rclcpp::Client<rm_screw_interfaces::srv::SetToolProfile>::SharedPtr recorder_client_;
  std::shared_ptr<rclcpp::AsyncParametersClient> orchestrator_param_client_;
  std::shared_ptr<rclcpp::AsyncParametersClient> spacemouse_param_client_;
};

}  // namespace rm_tool_manager
