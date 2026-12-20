#pragma once

#include <chrono>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>

#include "rm_tool_manager/modbus_rtu_bus.hpp"
#include "rm_tool_manager/tool_config.hpp"

namespace rm_tool_manager
{

struct DriverResult
{
  bool ok{false};
  std::string message;

  static DriverResult success(std::string msg = "ok")
  {
    return DriverResult{true, std::move(msg)};
  }

  static DriverResult failure(std::string msg)
  {
    return DriverResult{false, std::move(msg)};
  }
};

struct QuickLinkState
{
  bool online{false};
  bool firmware_known{false};
  bool is_v1_1{false};
  std::string firmware_version{"UNKNOWN"};
  bool locked{false};
  bool power_on{false};
  uint16_t lock_detail{0};
  uint16_t temperature_c{0};
  int32_t error_code{0};
};

class QuickLinkL2Driver
{
public:
  QuickLinkL2Driver(std::shared_ptr<ModbusRtuBus> bus, const QuickLinkConfig & cfg);

  DriverResult probe_firmware();
  DriverResult poll_status();
  DriverResult set_power(bool on);
  DriverResult lock();
  DriverResult unlock();

  QuickLinkState state() const { return state_; }
  void mark_offline();

private:
  std::shared_ptr<ModbusRtuBus> bus_;
  QuickLinkConfig cfg_;
  QuickLinkState state_;
};

struct SuctionState
{
  static constexpr int32_t kVolWarningBit = 0x0040;

  bool online{false};
  bool activated{false};
  bool regulating{false};
  uint8_t g_sta{0};
  uint8_t g_obj{0};
  bool attached{false};
  double vacuum_kpa{std::numeric_limits<double>::quiet_NaN()};
  int32_t fault_code{0};
  uint8_t temperature_c{0};
  uint16_t raw_status_reg{0};
  std::string state_name{"OFFLINE"};

  int32_t fatal_fault_code() const { return fault_code & ~kVolWarningBit; }
  bool has_fatal_fault() const { return fatal_fault_code() != 0; }
};

class JodellEvs01Driver
{
public:
  JodellEvs01Driver(std::shared_ptr<ModbusRtuBus> bus, const SuctionConfig & cfg);

  DriverResult initialize_after_power_on();
  DriverResult clear_fault();
  DriverResult suck(
    int target_vacuum_pct, int min_vacuum_pct, int timeout_100ms, bool wait_done = false);
  DriverResult release();
  DriverResult stop();
  DriverResult poll_status();

  SuctionState state() const { return state_; }
  void mark_offline();

private:
  DriverResult activate_with_settle(
    int settle_timeout_ms, bool allow_fc16_fallback, const char * context);

  std::shared_ptr<ModbusRtuBus> bus_;
  SuctionConfig cfg_;
  SuctionState state_;
};

struct GripperState
{
  bool online{false};
  bool enabled{false};
  bool ready{false};
  bool pos_reached{false};
  bool torque_reached{false};
  bool grasped{false};
  bool empty_grasp{false};
  bool calibrating{false};
  uint16_t status_word{0};
  uint16_t flag_word{0};
  double position_mm{std::numeric_limits<double>::quiet_NaN()};
  uint16_t current_raw{0};
  int32_t alarm_code{0};
  std::string state_name{"OFFLINE"};
};

class ChangingTekGripperDriver
{
public:
  ChangingTekGripperDriver(std::shared_ptr<ModbusRtuBus> bus, const GripperConfig & cfg);

  // Handles ~2s power-on self-calibration grace window, then clears alarm & enables.
  DriverResult initialize_after_power_on();
  DriverResult clear_alarm();
  DriverResult set_motion_profile(int speed_pct, int force_pct, int acc = -1, int dec = -1);
  DriverResult enable(bool en);
  // Preserved general position mode.
  DriverResult move_to(double target_mm, int speed_pct, int force_pct, bool wait_done);
  DriverResult open(int speed_pct = -1, int force_pct = -1, bool wait_done = true);
  DriverResult close(int speed_pct = -1, int force_pct = -1, bool wait_done = true);
  // Primary production mode: force-controlled close with empty-grasp detection.
  DriverResult grasp_with_force(
    int force_pct,
    int speed_pct = -1,
    double target_close_mm = -1.0,
    double empty_margin_mm = -1.0,
    bool wait_done = true);
  DriverResult poll_status();

  // Helper used by ToolManagerNode when polling while releasing manager_mutex_.
  bool is_motion_settled(
    bool is_grasp_mode,
    bool & saw_motion,
    double & stable_ref_mm,
    std::chrono::steady_clock::time_point & stable_since) const;
  DriverResult evaluate_grasp_result(
    int force_pct, double target_close_mm = -1.0, double empty_margin_mm = -1.0);
  double pre_cmd_pos_mm() const { return pre_cmd_pos_mm_; }
  double last_target_mm() const { return last_target_mm_; }
  bool is_ctag2f90d_0400() const { return cfg_.feedback_mode == "ctag2f90d_0400"; }

  GripperState state() const { return state_; }
  void mark_offline();

private:
  DriverResult write_target_position(double target_mm);
  DriverResult wait_until_settled(bool is_grasp_mode);
  DriverResult poll_status_0400();
  DriverResult poll_status_v1_0600();

  std::shared_ptr<ModbusRtuBus> bus_;
  GripperConfig cfg_;
  GripperState state_;
  bool last_cmd_was_grasp_{false};
  double last_target_mm_{0.0};
  double pre_cmd_pos_mm_{std::numeric_limits<double>::quiet_NaN()};
};

struct ScrewdriverState
{
  bool online{false};
  bool link_ok{false};
  bool running{false};
  bool reverse{false};
  bool relay_on{false};
  bool torque_reached{false};
  int32_t fault_code{0};
  double elapsed_s{0.0};
  double target_duration_s{0.0};
  std::string state_name{"OFFLINE"};
};

class IScrewdriverDriver
{
public:
  virtual ~IScrewdriverDriver() = default;

  // 旧 Modbus 继电器接口（mock/兼容后端使用）。
  virtual DriverResult start(double duration_s, bool reverse = false) = 0;
  // ESP32 串口后端：上钉标志 / 转动标志。
  virtual DriverResult next_cycle() = 0;
  virtual DriverResult rotate() = 0;
  virtual DriverResult stop() = 0;
  virtual DriverResult poll_status() = 0;

  // Stops the relay if elapsed >= effective duration; returns true if watchdog triggered stop.
  virtual bool check_watchdog(std::string * out_msg = nullptr) = 0;

  virtual ScrewdriverState state() const = 0;
  virtual void mark_offline() = 0;

  // True when the driver has an independent link (ESP32 USB serial) whose
  // relay state must be verified before QuickLink mount/unmount.
  virtual bool uses_external_link() const { return false; }
};

class ScrewdriverRelayDriver : public IScrewdriverDriver
{
public:
  ScrewdriverRelayDriver(std::shared_ptr<ModbusRtuBus> bus, const ScrewdriverConfig & cfg);

  DriverResult start(double duration_s, bool reverse = false) override;
  DriverResult next_cycle() override;
  DriverResult rotate() override;
  DriverResult stop() override;
  DriverResult poll_status() override;

  bool check_watchdog(std::string * out_msg = nullptr) override;

  ScrewdriverState state() const override { return state_; }
  void mark_offline() override;

private:
  std::shared_ptr<ModbusRtuBus> bus_;
  ScrewdriverConfig cfg_;
  ScrewdriverState state_;
  bool has_run_start_{false};
  std::chrono::steady_clock::time_point run_start_;
};

}  // namespace rm_tool_manager
