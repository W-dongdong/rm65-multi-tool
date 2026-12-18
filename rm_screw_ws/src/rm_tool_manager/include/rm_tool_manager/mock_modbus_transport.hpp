#pragma once

#include <chrono>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <vector>

#include "rm_tool_manager/modbus_rtu_bus.hpp"
#include "rm_tool_manager/tool_config.hpp"

namespace rm_tool_manager
{

enum class PhysicalTool
{
  NONE = 0,
  SUCTION_EVS01,
  GRIPPER_90D,
  SCREWDRIVER
};

// Stateful virtual 4-slave RS485 bus simulator (QuickLink L2, Jodell EVS01,
// ChangingTek CTAG2F90-D, Screwdriver Relay) with fault injection for hardware-free verification.
class MockModbusTransport : public IModbusTransport
{
public:
  explicit MockModbusTransport(const ToolSystemConfig & cfg);

  std::string backend_name() const override { return "mock"; }

  BusResult initialize_bus() override;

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

  // Physical docking & fault injection hooks for tests
  void set_physical_mounted_tool(PhysicalTool tool);
  PhysicalTool physical_mounted_tool() const;

  void set_quicklink_firmware_v1_1(bool is_v1_1);
  void set_quicklink_stuck_power_on(bool stuck);
  void set_quicklink_partial_lock_v1_1(bool partial);
  void set_quicklink_error_code(uint16_t code);

  void set_suction_workpiece_present(bool present);
  void set_suction_fault_bits(uint16_t bits);

  void set_gripper_object_width_mm(double width_mm);  // < 0 means no workpiece
  void set_gripper_alarm_bits(uint16_t bits);

  void set_slave_offline(uint8_t slave_id, bool offline);
  void set_all_slaves_offline(bool offline);
  void inject_next_bus_error(BusError err, int count = 1, uint8_t exception_code = 0);

  // Inspection helpers for tests
  bool is_suction_powered() const;
  bool is_suction_activated() const;
  bool is_gripper_enabled() const;
  bool is_screwdriver_forward() const;
  bool is_screwdriver_reverse() const;
  uint64_t tx_count() const;

private:
  BusResult check_injected_error(uint8_t slave_id);
  bool tool_bus_connected(PhysicalTool required_tool) const;
  void on_tool_power_transition(bool new_power_on);
  void touch_suction_comm_clock();
  bool is_slave_marked_offline(uint8_t slave_id) const;

  ToolSystemConfig cfg_;
  mutable std::mutex sim_mutex_;

  PhysicalTool physical_tool_{PhysicalTool::NONE};
  bool quicklink_v1_1_{true};
  bool quicklink_locked_{false};
  bool quicklink_power_{false};
  bool quicklink_stuck_power_on_{false};
  bool quicklink_partial_lock_v1_1_{false};
  uint16_t quicklink_temp_c_{34};
  uint16_t quicklink_err_{0};

  // Suction (EVS01) state
  bool suction_activated_{false};
  bool suction_sucking_{false};
  bool suction_releasing_{false};
  bool suction_io_mode_{false};
  bool suction_workpiece_present_{true};
  int suction_target_vac_pct_{60};
  uint16_t suction_fault_bits_{0};
  bool has_suction_comm_{false};
  std::chrono::steady_clock::time_point last_suction_comm_;

  // Gripper (CTAG2F90-D) state
  bool gripper_enabled_{false};
  int32_t gripper_target_pos_units_{9000};
  int32_t gripper_real_pos_units_{9000};
  uint16_t gripper_speed_pct_{50};
  uint16_t gripper_force_pct_{50};
  bool gripper_torque_reached_{false};
  bool gripper_pos_reached_{true};
  bool gripper_ready_{true};
  uint16_t gripper_current_ma_{45};
  uint16_t gripper_alarm_{0};
  double gripper_object_width_mm_{-1.0};

  // Screwdriver relay state
  bool screw_fwd_{false};
  bool screw_rev_{false};

  // Fault injection
  bool ql_offline_{false};
  bool suction_offline_{false};
  bool gripper_offline_{false};
  bool screw_offline_{false};

  struct InjectedErr
  {
    BusError err;
    uint8_t exc;
  };
  std::deque<InjectedErr> injected_errors_;
  uint64_t tx_count_{0};
};

}  // namespace rm_tool_manager
