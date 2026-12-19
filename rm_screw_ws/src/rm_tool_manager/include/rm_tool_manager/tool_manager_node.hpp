#pragma once

#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>

#include <rclcpp/rclcpp.hpp>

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
  void init_node(std::shared_ptr<IModbusTransport> injected_transport);

  void handle_tool_control_service(
    const std::shared_ptr<rm_screw_interfaces::srv::ToolControl::Request> req,
    std::shared_ptr<rm_screw_interfaces::srv::ToolControl::Response> resp);

  // Per-target handlers (called with manager_mutex_ held)
  std::string handle_quicklink_action_locked(
    const rm_screw_interfaces::srv::ToolControl::Request & req,
    rm_screw_interfaces::srv::ToolControl::Response & resp);

  void handle_suction_action_locked(
    const rm_screw_interfaces::srv::ToolControl::Request & req,
    rm_screw_interfaces::srv::ToolControl::Response & resp);

  void handle_gripper_action_locked(
    const rm_screw_interfaces::srv::ToolControl::Request & req,
    rm_screw_interfaces::srv::ToolControl::Response & resp);

  void handle_screwdriver_action_locked(
    const rm_screw_interfaces::srv::ToolControl::Request & req,
    rm_screw_interfaces::srv::ToolControl::Response & resp);

  void on_heartbeat_timer();

  bool scan_and_activate_mounted_tool_locked(
    bool already_powered, std::string & detected_tool, std::string & detail_msg);

  rm_screw_interfaces::msg::ToolSystemState build_state_msg_locked() const;
  void publish_state_locked();
  void trigger_cross_module_sync(const std::string & tool_profile);

  static bool is_mountable_tool(const std::string & tool_id);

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
  mutable std::mutex manager_mutex_;
  ManagerPhase phase_{ManagerPhase::IDLE_UNMOUNTED};
  std::string active_tool_id_{"empty_quicklink"};
  bool bus_initialized_{false};
  bool state_valid_{false};
  bool last_ql_ready_for_scan_{false};
  int consecutive_hb_failures_{0};
  std::chrono::steady_clock::time_point tool_power_on_time_{};
  bool has_tool_power_on_time_{false};
  std::atomic<uint64_t> published_state_count_{0};

  rclcpp::Publisher<rm_screw_interfaces::msg::ToolSystemState>::SharedPtr pub_state_;
  rclcpp::Service<rm_screw_interfaces::srv::ToolControl>::SharedPtr srv_tool_control_;
  rclcpp::TimerBase::SharedPtr heartbeat_timer_;

  // [TEMP_BENCH_BYPASS] Remove after real-hardware bench testing is complete.
  std::atomic<bool> bench_bypass_interlocks_{false};
  std::atomic<bool> screwdriver_bench_mode_{false};
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;

  rclcpp::Client<rm_screw_interfaces::srv::SetToolProfile>::SharedPtr recorder_client_;
  std::shared_ptr<rclcpp::AsyncParametersClient> orchestrator_param_client_;
};

}  // namespace rm_tool_manager
