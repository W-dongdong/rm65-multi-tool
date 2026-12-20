#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/u_int16.hpp>

#include "rm_ros_interfaces/msg/modbusreaddata.hpp"
#include "rm_ros_interfaces/msg/modbusrtureadparams.hpp"
#include "rm_ros_interfaces/msg/modbusrtuwriteparams.hpp"
#include "rm_ros_interfaces/msg/rs485params.hpp"
#include "rm_tool_manager/modbus_rtu_bus.hpp"

namespace rm_tool_manager
{

struct RmDriverTransportOptions
{
  int controller_type{3};
  int port_type{1};  // 1 = tool-end Modbus master, 0 = controller-end
  int coil_on_value{1};
  int baudrate{115200};
  int min_frame_gap_ms{25};
  // Units of 100 ms on RealMan Gen-3 controller (20 = 2.0 s for QuickLink L2 05H reply).
  int rs485_timeout_100ms{20};
  bool init_tool_voltage{true};
  bool init_rs485_mode{true};
  int init_timeout_ms{1000};
};

// Bridge to official ros2_rm_robot rm_driver Modbus-RTU topics.
// Must receive a dedicated MutuallyExclusive callback group separate from service/timer groups
// so subscription callbacks run while a service waits synchronously on condition_variable.
class RmDriverModbusTransport : public IModbusTransport
{
public:
  RmDriverModbusTransport(
    rclcpp::Node * node,
    rclcpp::CallbackGroup::SharedPtr sub_cb_group,
    const RmDriverTransportOptions & opts);

  std::string backend_name() const override { return "rm_driver"; }

  BusResult initialize_bus() override;

  BusResult reset_bus() override;

  bool wait_until_idle(int max_wait_ms) override;

  BusResult read_coils(
    uint8_t slave_id, uint16_t addr, uint16_t count, std::vector<uint8_t> & out_bits,
    int timeout_ms) override;

  BusResult read_discrete_inputs(
    uint8_t slave_id, uint16_t addr, uint16_t count, std::vector<uint8_t> & out_bits,
    int timeout_ms) override;

  BusResult read_holding_registers(
    uint8_t slave_id, uint16_t addr, uint16_t count, std::vector<uint16_t> & out_regs,
    int timeout_ms) override;

  BusResult read_input_registers(
    uint8_t slave_id, uint16_t addr, uint16_t count, std::vector<uint16_t> & out_regs,
    int timeout_ms) override;

  BusResult write_single_coil(
    uint8_t slave_id, uint16_t addr, bool on, int timeout_ms) override;

  BusResult write_single_register(
    uint8_t slave_id, uint16_t addr, uint16_t value, int timeout_ms) override;

  BusResult write_multiple_registers(
    uint8_t slave_id, uint16_t addr, const std::vector<uint16_t> & values,
    int timeout_ms) override;

  uint64_t stale_replies_discarded() const { return stale_replies_discarded_.load(); }
  int in_flight_orphans() const;

private:
  enum class TxKind
  {
    NONE = 0,
    SET_VOLTAGE,
    SET_RS485_MODE,
    CLOSE_RS485_MODE,
    READ_COILS,
    READ_INPUT_STATUS,
    READ_HOLDING_REGS,
    READ_INPUT_REGS,
    WRITE_COILS,
    WRITE_REGS
  };

  void on_bool_result(TxKind kind, const std_msgs::msg::Bool::SharedPtr msg);
  void on_read_result(TxKind kind, const rm_ros_interfaces::msg::Modbusreaddata::SharedPtr msg);

  static bool is_sub_opt2_kind(TxKind kind);
  bool wait_bus_ready_locked(std::unique_lock<std::mutex> & lock, TxKind kind, int timeout_ms);
  void record_timeout_locked(TxKind kind, int host_timeout_ms);

  BusResult run_bool_tx(TxKind kind, const std::function<void()> & publish_fn, int timeout_ms);
  BusResult run_read_tx(
    TxKind kind,
    const std::function<void()> & publish_fn,
    int timeout_ms,
    std::vector<int32_t> & out_raw);

  rclcpp::Node * node_;
  RmDriverTransportOptions opts_;

  rclcpp::Publisher<std_msgs::msg::UInt16>::SharedPtr pub_set_tool_voltage_;
  rclcpp::Publisher<rm_ros_interfaces::msg::RS485params>::SharedPtr pub_set_tool_rs485_;
  rclcpp::Publisher<rm_ros_interfaces::msg::RS485params>::SharedPtr pub_set_ctrl_rs485_;
  rclcpp::Publisher<std_msgs::msg::UInt16>::SharedPtr pub_close_ctrl_rs485_;
  rclcpp::Publisher<rm_ros_interfaces::msg::Modbusrtureadparams>::SharedPtr pub_read_coils_;
  rclcpp::Publisher<rm_ros_interfaces::msg::Modbusrtureadparams>::SharedPtr pub_read_input_status_;
  rclcpp::Publisher<rm_ros_interfaces::msg::Modbusrtureadparams>::SharedPtr pub_read_holding_;
  rclcpp::Publisher<rm_ros_interfaces::msg::Modbusrtureadparams>::SharedPtr pub_read_input_regs_;
  rclcpp::Publisher<rm_ros_interfaces::msg::Modbusrtuwriteparams>::SharedPtr pub_write_coils_;
  rclcpp::Publisher<rm_ros_interfaces::msg::Modbusrtuwriteparams>::SharedPtr pub_write_regs_;

  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_set_tool_voltage_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_set_tool_rs485_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_set_ctrl_rs485_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_close_ctrl_rs485_;
  rclcpp::Subscription<rm_ros_interfaces::msg::Modbusreaddata>::SharedPtr sub_read_coils_;
  rclcpp::Subscription<rm_ros_interfaces::msg::Modbusreaddata>::SharedPtr sub_read_input_status_;
  rclcpp::Subscription<rm_ros_interfaces::msg::Modbusreaddata>::SharedPtr sub_read_holding_;
  rclcpp::Subscription<rm_ros_interfaces::msg::Modbusreaddata>::SharedPtr sub_read_input_regs_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_write_coils_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_write_regs_;

  mutable std::mutex tx_mutex_;
  std::condition_variable tx_cv_;
  bool tx_active_{false};
  TxKind tx_kind_{TxKind::NONE};
  bool tx_completed_{false};
  bool tx_result_ok_{false};
  std::vector<int32_t> tx_read_data_;
  int bus_orphans_{0};
  std::chrono::steady_clock::time_point bus_quarantine_until_{};
  std::atomic<uint64_t> stale_replies_discarded_{0};
};

}  // namespace rm_tool_manager
