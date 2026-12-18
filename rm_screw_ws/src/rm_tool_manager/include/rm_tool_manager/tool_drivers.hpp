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
  bool online{false};
  bool activated{false};
  bool regulating{false};
  uint8_t g_sta{0};
  uint8_t g_obj{0};
  bool attached{false};
  double vacuum_kpa{std::numeric_limits<double>::quiet_NaN()};
  int32_t fault_code{0};
  uint8_t temperature_c{0};
  std::string state_name{"OFFLINE"};
};

class JodellEvs01Driver
{
public:
  JodellEvs01Driver(std::shared_ptr<ModbusRtuBus> bus, const SuctionConfig & cfg);

  DriverResult initialize_after_power_on();
  DriverResult suck(int target_vacuum_pct, int min_vacuum_pct, int timeout_100ms);
  DriverResult release();
  DriverResult stop();
  DriverResult poll_status();

  SuctionState state() const { return state_; }
  void mark_offline();

private:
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
  double position_mm{std::numeric_limits<double>::quiet_NaN()};
  uint16_t current_raw{0};
  int32_t alarm_code{0};
  std::string state_name{"OFFLINE"};
};

class ChangingTekGripperDriver
{
public:
  ChangingTekGripperDriver(std::shared_ptr<ModbusRtuBus> bus, const GripperConfig & cfg);

  DriverResult enable(bool en);
  DriverResult move_to(double target_mm, int speed_pct, int force_pct, bool wait_done);
  DriverResult open(int speed_pct = -1, int force_pct = -1, bool wait_done = true);
  DriverResult close(int speed_pct = -1, int force_pct = -1, bool wait_done = true);
  DriverResult poll_status();

  GripperState state() const { return state_; }
  void mark_offline();

private:
  std::shared_ptr<ModbusRtuBus> bus_;
  GripperConfig cfg_;
  GripperState state_;
};

struct ScrewdriverState
{
  bool online{false};
  bool running{false};
  bool reverse{false};
  double elapsed_s{0.0};
  double target_duration_s{0.0};
  std::string state_name{"OFFLINE"};
};

class ScrewdriverRelayDriver
{
public:
  ScrewdriverRelayDriver(std::shared_ptr<ModbusRtuBus> bus, const ScrewdriverConfig & cfg);

  DriverResult start(double duration_s, bool reverse = false);
  DriverResult stop();
  DriverResult poll_status();

  // Stops the relay if elapsed >= effective duration; returns true if watchdog triggered stop.
  bool check_watchdog(std::string * out_msg = nullptr);

  ScrewdriverState state() const { return state_; }
  void mark_offline();

private:
  std::shared_ptr<ModbusRtuBus> bus_;
  ScrewdriverConfig cfg_;
  ScrewdriverState state_;
  std::chrono::steady_clock::time_point run_start_;
};

}  // namespace rm_tool_manager
