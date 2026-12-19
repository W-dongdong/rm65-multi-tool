#include "rm_tool_manager/mock_modbus_transport.hpp"

#include <algorithm>
#include <cmath>

namespace rm_tool_manager
{

MockModbusTransport::MockModbusTransport(const ToolSystemConfig & cfg)
: cfg_(cfg)
{
}

BusResult MockModbusTransport::initialize_bus()
{
  return BusResult::success();
}

void MockModbusTransport::set_physical_mounted_tool(PhysicalTool tool)
{
  std::lock_guard<std::mutex> lock(sim_mutex_);
  physical_tool_ = tool;
}

PhysicalTool MockModbusTransport::physical_mounted_tool() const
{
  std::lock_guard<std::mutex> lock(sim_mutex_);
  return physical_tool_;
}

void MockModbusTransport::set_quicklink_firmware_v1_1(bool is_v1_1)
{
  std::lock_guard<std::mutex> lock(sim_mutex_);
  quicklink_v1_1_ = is_v1_1;
}

void MockModbusTransport::set_quicklink_stuck_power_on(bool stuck)
{
  std::lock_guard<std::mutex> lock(sim_mutex_);
  quicklink_stuck_power_on_ = stuck;
  if (stuck) {
    quicklink_power_ = true;
  }
}

void MockModbusTransport::set_quicklink_partial_lock_v1_1(bool partial)
{
  std::lock_guard<std::mutex> lock(sim_mutex_);
  quicklink_partial_lock_v1_1_ = partial;
}

void MockModbusTransport::set_quicklink_error_code(uint16_t code)
{
  std::lock_guard<std::mutex> lock(sim_mutex_);
  quicklink_err_ = code;
}

void MockModbusTransport::set_suction_workpiece_present(bool present)
{
  std::lock_guard<std::mutex> lock(sim_mutex_);
  suction_workpiece_present_ = present;
}

void MockModbusTransport::set_suction_fault_bits(uint16_t bits)
{
  std::lock_guard<std::mutex> lock(sim_mutex_);
  suction_fault_bits_ = bits;
}

void MockModbusTransport::set_gripper_object_width_mm(double width_mm)
{
  std::lock_guard<std::mutex> lock(sim_mutex_);
  gripper_object_width_mm_ = width_mm;
}

void MockModbusTransport::set_gripper_alarm_bits(uint16_t bits)
{
  std::lock_guard<std::mutex> lock(sim_mutex_);
  gripper_alarm_ = bits;
}

void MockModbusTransport::set_slave_offline(uint8_t slave_id, bool offline)
{
  std::lock_guard<std::mutex> lock(sim_mutex_);
  if (slave_id == cfg_.quicklink.slave_id) {
    ql_offline_ = offline;
  } else if (slave_id == cfg_.suction.slave_id) {
    suction_offline_ = offline;
  } else if (slave_id == cfg_.gripper.slave_id) {
    gripper_offline_ = offline;
  } else if (slave_id == cfg_.screwdriver.slave_id) {
    screw_offline_ = offline;
  }
}

void MockModbusTransport::set_all_slaves_offline(bool offline)
{
  std::lock_guard<std::mutex> lock(sim_mutex_);
  ql_offline_ = offline;
  suction_offline_ = offline;
  gripper_offline_ = offline;
  screw_offline_ = offline;
}

void MockModbusTransport::inject_next_bus_error(BusError err, int count, uint8_t exception_code)
{
  std::lock_guard<std::mutex> lock(sim_mutex_);
  for (int i = 0; i < count; ++i) {
    injected_errors_.push_back(InjectedErr{err, exception_code});
  }
}

bool MockModbusTransport::is_suction_powered() const
{
  std::lock_guard<std::mutex> lock(sim_mutex_);
  return tool_bus_connected(PhysicalTool::SUCTION_EVS01);
}

bool MockModbusTransport::is_suction_activated() const
{
  std::lock_guard<std::mutex> lock(sim_mutex_);
  return suction_activated_;
}

bool MockModbusTransport::is_gripper_enabled() const
{
  std::lock_guard<std::mutex> lock(sim_mutex_);
  return gripper_enabled_;
}

bool MockModbusTransport::is_screwdriver_forward() const
{
  std::lock_guard<std::mutex> lock(sim_mutex_);
  return screw_fwd_;
}

bool MockModbusTransport::is_screwdriver_reverse() const
{
  std::lock_guard<std::mutex> lock(sim_mutex_);
  return screw_rev_;
}

uint64_t MockModbusTransport::tx_count() const
{
  std::lock_guard<std::mutex> lock(sim_mutex_);
  return tx_count_;
}

bool MockModbusTransport::is_slave_marked_offline(uint8_t slave_id) const
{
  if (slave_id == cfg_.quicklink.slave_id) {
    return ql_offline_;
  }
  if (slave_id == cfg_.suction.slave_id) {
    return suction_offline_;
  }
  if (slave_id == cfg_.gripper.slave_id) {
    return gripper_offline_;
  }
  if (slave_id == cfg_.screwdriver.slave_id) {
    return screw_offline_;
  }
  return true;
}

BusResult MockModbusTransport::check_injected_error(uint8_t slave_id)
{
  ++tx_count_;
  if (!injected_errors_.empty()) {
    const InjectedErr e = injected_errors_.front();
    injected_errors_.pop_front();
    return BusResult::failure(e.err, "Mock injected bus error", e.exc);
  }
  if (is_slave_marked_offline(slave_id)) {
    return BusResult::failure(BusError::TIMEOUT, "Mock slave offline");
  }
  return BusResult::success();
}

bool MockModbusTransport::tool_bus_connected(PhysicalTool required_tool) const
{
  return quicklink_locked_ && quicklink_power_ && (physical_tool_ == required_tool);
}

void MockModbusTransport::on_tool_power_transition(bool new_power_on)
{
  if (new_power_on == quicklink_power_) {
    return;
  }
  quicklink_power_ = new_power_on;
  // Power loss / fresh power-on resets downstream tool MCUs (per EVS01 & CRT manuals!)
  suction_activated_ = false;
  suction_sucking_ = false;
  suction_releasing_ = false;
  suction_io_mode_ = false;
  suction_fault_bits_ &= ~(1u << 2);  // clear commOverTim on power cycle
  has_suction_comm_ = new_power_on;
  if (new_power_on) {
    last_suction_comm_ = std::chrono::steady_clock::now();
  }

  gripper_enabled_ = false;
  gripper_torque_reached_ = false;
  gripper_pos_reached_ = false;
  gripper_ready_ = false;

  screw_fwd_ = false;
  screw_rev_ = false;
}

void MockModbusTransport::touch_suction_comm_clock()
{
  const auto now = std::chrono::steady_clock::now();
  if (has_suction_comm_) {
    const auto elapsed_ms =
      std::chrono::duration_cast<std::chrono::milliseconds>(now - last_suction_comm_).count();
    if (elapsed_ms > 1000) {
      suction_fault_bits_ |= (1u << 2);  // bit2 = commOverTim (>1s silence)
    }
  }
  has_suction_comm_ = true;
  last_suction_comm_ = now;
}

BusResult MockModbusTransport::read_coils(
  uint8_t slave_id, uint16_t addr, uint16_t count, std::vector<uint8_t> & out_bits,
  int /*timeout_ms*/)
{
  std::lock_guard<std::mutex> lock(sim_mutex_);
  auto inj = check_injected_error(slave_id);
  if (!inj.ok) {
    return inj;
  }

  if (slave_id == cfg_.quicklink.slave_id) {
    out_bits.clear();
    for (uint16_t i = 0; i < count; ++i) {
      const uint16_t a = static_cast<uint16_t>(addr + i);
      if (a == cfg_.quicklink.coil_lock) {
        out_bits.push_back(quicklink_locked_ ? 1 : 0);
      } else if (a == cfg_.quicklink.coil_power) {
        out_bits.push_back(quicklink_power_ ? 1 : 0);
      } else {
        return BusResult::failure(BusError::EXCEPTION_RESPONSE, "Invalid QL coil addr", 0x02);
      }
    }
    return BusResult::success();
  }

  if (slave_id == cfg_.screwdriver.slave_id) {
    if (!tool_bus_connected(PhysicalTool::SCREWDRIVER)) {
      return BusResult::failure(BusError::TIMEOUT, "Screwdriver unmounted or unpowered");
    }
    out_bits.clear();
    for (uint16_t i = 0; i < count; ++i) {
      const uint16_t a = static_cast<uint16_t>(addr + i);
      if (a == cfg_.screwdriver.coil_forward) {
        out_bits.push_back(screw_fwd_ ? 1 : 0);
      } else if (a == cfg_.screwdriver.coil_reverse) {
        out_bits.push_back(screw_rev_ ? 1 : 0);
      } else {
        return BusResult::failure(
          BusError::EXCEPTION_RESPONSE, "Invalid screwdriver coil addr", 0x02);
      }
    }
    return BusResult::success();
  }

  return BusResult::failure(BusError::TIMEOUT, "Slave did not respond to read_coils");
}

BusResult MockModbusTransport::read_discrete_inputs(
  uint8_t slave_id, uint16_t addr, uint16_t count, std::vector<uint8_t> & out_bits,
  int timeout_ms)
{
  return read_coils(slave_id, addr, count, out_bits, timeout_ms);
}

BusResult MockModbusTransport::read_holding_registers(
  uint8_t slave_id, uint16_t addr, uint16_t count, std::vector<uint16_t> & out_regs,
  int /*timeout_ms*/)
{
  std::lock_guard<std::mutex> lock(sim_mutex_);
  auto inj = check_injected_error(slave_id);
  if (!inj.ok) {
    return inj;
  }

  if (slave_id == cfg_.quicklink.slave_id) {
    out_regs.clear();
    for (uint16_t i = 0; i < count; ++i) {
      const uint16_t a = static_cast<uint16_t>(addr + i);
      if (a == cfg_.quicklink.reg_temp) {
        out_regs.push_back(quicklink_temp_c_);
      } else if (a == cfg_.quicklink.reg_firmware) {
        out_regs.push_back(quicklink_v1_1_ ? 0x0101 : 0x0100);
      } else if (a == 0x0002) {
        out_regs.push_back(cfg_.quicklink.slave_id);
      } else if (a == 0x0003) {
        out_regs.push_back(quicklink_v1_1_ ? 5 : 3);
      } else if (a == cfg_.quicklink.reg_error_v1_1) {
        if (!quicklink_v1_1_) {
          return BusResult::failure(
            BusError::EXCEPTION_RESPONSE, "V1.0 does not support 0x0004", 0x02);
        }
        out_regs.push_back(quicklink_err_);
      } else if (a == cfg_.quicklink.reg_lock_detail_v1_1) {
        if (!quicklink_v1_1_) {
          return BusResult::failure(
            BusError::EXCEPTION_RESPONSE, "V1.0 does not support 0x0005", 0x02);
        }
        if (!quicklink_locked_) {
          out_regs.push_back(0);
        } else if (quicklink_partial_lock_v1_1_) {
          out_regs.push_back(2);  // mechanical-side only
        } else {
          out_regs.push_back(1);  // dual sensor verified full lock
        }
      } else {
        return BusResult::failure(BusError::EXCEPTION_RESPONSE, "Invalid QL reg addr", 0x02);
      }
    }
    return BusResult::success();
  }

  if (slave_id == cfg_.gripper.slave_id) {
    if (!tool_bus_connected(PhysicalTool::GRIPPER_90D)) {
      return BusResult::failure(BusError::TIMEOUT, "Gripper unmounted or unpowered");
    }
    out_regs.clear();
    for (uint16_t i = 0; i < count; ++i) {
      const uint16_t a = static_cast<uint16_t>(addr + i);
      if (a == cfg_.gripper.reg_enable) {
        out_regs.push_back(gripper_enabled_ ? 1 : 0);
      } else if (a == cfg_.gripper.reg_torque_reached) {
        out_regs.push_back(gripper_torque_reached_ ? 1 : 0);
      } else if (a == cfg_.gripper.reg_pos_reached) {
        out_regs.push_back(gripper_pos_reached_ ? 1 : 0);
      } else if (a == cfg_.gripper.reg_ready) {
        out_regs.push_back(gripper_ready_ ? 1 : 0);
      } else if (a == cfg_.gripper.reg_real_pos) {
        out_regs.push_back(static_cast<uint16_t>((gripper_real_pos_units_ >> 16) & 0xFFFF));
      } else if (a == static_cast<uint16_t>(cfg_.gripper.reg_real_pos + 1)) {
        out_regs.push_back(static_cast<uint16_t>(gripper_real_pos_units_ & 0xFFFF));
      } else if (a == cfg_.gripper.reg_current) {
        out_regs.push_back(gripper_current_ma_);
      } else if (a == cfg_.gripper.reg_alarm) {
        out_regs.push_back(gripper_alarm_);
      } else if (a == cfg_.gripper.reg_status_word) {
        uint16_t sw = gripper_ready_ ? 0x0015 : 0x0000;
        if (gripper_torque_reached_) {
          sw = static_cast<uint16_t>(sw | 0x0008);
        }
        out_regs.push_back(sw);
      } else if (a == cfg_.gripper.reg_flag_word) {
        out_regs.push_back(0);
      } else if (a == cfg_.gripper.reg_real_pos_0400) {
        out_regs.push_back(static_cast<uint16_t>((gripper_real_pos_units_ >> 16) & 0xFFFF));
      } else if (a == static_cast<uint16_t>(cfg_.gripper.reg_real_pos_0400 + 1)) {
        out_regs.push_back(static_cast<uint16_t>(gripper_real_pos_units_ & 0xFFFF));
      } else if (a == cfg_.gripper.reg_current_0400) {
        out_regs.push_back(0);
      } else if (a == static_cast<uint16_t>(cfg_.gripper.reg_current_0400 + 1)) {
        out_regs.push_back(gripper_torque_reached_ ? gripper_force_pct_ : 5);
      } else {
        out_regs.push_back(0);
      }
    }
    return BusResult::success();
  }

  if (slave_id == cfg_.suction.slave_id) {
    if (!tool_bus_connected(PhysicalTool::SUCTION_EVS01)) {
      return BusResult::failure(BusError::TIMEOUT, "Suction unmounted or unpowered");
    }
    touch_suction_comm_clock();
    out_regs.clear();
    for (uint16_t i = 0; i < count; ++i) {
      const uint16_t a = static_cast<uint16_t>(addr + i);
      if (a == 0x138C) {
        out_regs.push_back(0x0101);
      } else if (a == 0x138D) {
        out_regs.push_back(cfg_.suction.slave_id);
      } else {
        out_regs.push_back(0);
      }
    }
    return BusResult::success();
  }

  return BusResult::failure(BusError::TIMEOUT, "Slave did not respond to read_holding_registers");
}

BusResult MockModbusTransport::read_input_registers(
  uint8_t slave_id, uint16_t addr, uint16_t count, std::vector<uint16_t> & out_regs,
  int /*timeout_ms*/)
{
  std::lock_guard<std::mutex> lock(sim_mutex_);
  auto inj = check_injected_error(slave_id);
  if (!inj.ok) {
    return inj;
  }

  if (slave_id == cfg_.suction.slave_id) {
    if (!tool_bus_connected(PhysicalTool::SUCTION_EVS01)) {
      return BusResult::failure(BusError::TIMEOUT, "Suction unmounted or unpowered");
    }
    touch_suction_comm_clock();

    // Compute EVS01 registers 0x07D0..0x07D6
    uint8_t g_obj = 0;
    uint8_t g_po = 100;  // 0 kPa gauge
    if (suction_activated_ && suction_sucking_) {
      if (suction_workpiece_present_) {
        g_obj = 2;  // workpiece detected, reached target vacuum
        g_po = static_cast<uint8_t>(std::max(30, 100 - suction_target_vac_pct_));
      } else {
        g_obj = 3;  // no object / dropped
        g_po = 95;  // slight leak -5 kPa
      }
    } else if (suction_activated_ && suction_releasing_) {
      g_obj = 3;
      g_po = 105;  // positive blow-off +5 kPa
    }

    const uint16_t g_sta = suction_activated_ ? 3 : 0;
    const uint16_t reg0 = static_cast<uint16_t>(
      (suction_activated_ ? 0x0001 : 0x0000) |
      (suction_sucking_ ? 0x0008 : 0x0000) |
      (g_sta << 4) |
      (static_cast<uint16_t>(g_obj) << 6));
    const uint16_t reg1 = suction_fault_bits_;
    const uint16_t g_pr = static_cast<uint16_t>(std::max(30, 100 - suction_target_vac_pct_));
    const uint16_t reg2 = static_cast<uint16_t>((static_cast<uint16_t>(g_po) << 8) | g_pr);
    const uint16_t reg6 = static_cast<uint16_t>((35u << 8) | 24u);  // 35C, 24V

    out_regs.clear();
    for (uint16_t i = 0; i < count; ++i) {
      const uint16_t a = static_cast<uint16_t>(addr + i);
      if (a == cfg_.suction.reg_status) {
        out_regs.push_back(reg0);
      } else if (a == cfg_.suction.reg_fault) {
        out_regs.push_back(reg1);
      } else if (a == cfg_.suction.reg_vacuum) {
        out_regs.push_back(reg2);
      } else if (a == cfg_.suction.reg_temp_volt) {
        out_regs.push_back(reg6);
      } else {
        out_regs.push_back(0);
      }
    }
    return BusResult::success();
  }

  return BusResult::failure(BusError::TIMEOUT, "Slave did not respond to read_input_registers");
}

BusResult MockModbusTransport::write_single_coil(
  uint8_t slave_id, uint16_t addr, bool on, int /*timeout_ms*/)
{
  std::lock_guard<std::mutex> lock(sim_mutex_);
  auto inj = check_injected_error(slave_id);
  if (!inj.ok) {
    return inj;
  }

  if (slave_id == cfg_.quicklink.slave_id) {
    if (addr == cfg_.quicklink.coil_lock) {
      if (on) {
        quicklink_locked_ = true;
        // QuickLink L2 Ch7 built-in flow auto-enables tool power after successful full lock
        if (!quicklink_partial_lock_v1_1_) {
          on_tool_power_transition(true);
        }
      } else {
        quicklink_locked_ = false;
        if (!quicklink_stuck_power_on_) {
          on_tool_power_transition(false);
        }
      }
      return BusResult::success();
    }
    if (addr == cfg_.quicklink.coil_power) {
      if (on) {
        if (!quicklink_locked_) {
          return BusResult::failure(BusError::EXCEPTION_RESPONSE, "Cannot power ON while unlocked", 0x04);
        }
        on_tool_power_transition(true);
      } else {
        if (!quicklink_stuck_power_on_) {
          on_tool_power_transition(false);
        }
      }
      return BusResult::success();
    }
    return BusResult::failure(BusError::EXCEPTION_RESPONSE, "Invalid QL coil addr", 0x02);
  }

  if (slave_id == cfg_.screwdriver.slave_id) {
    if (!tool_bus_connected(PhysicalTool::SCREWDRIVER)) {
      return BusResult::failure(BusError::TIMEOUT, "Screwdriver unmounted or unpowered");
    }
    if (addr == cfg_.screwdriver.coil_forward) {
      screw_fwd_ = on;
      if (on) {
        screw_rev_ = false;
      }
      return BusResult::success();
    }
    if (addr == cfg_.screwdriver.coil_reverse) {
      screw_rev_ = on;
      if (on) {
        screw_fwd_ = false;
      }
      return BusResult::success();
    }
    return BusResult::failure(
      BusError::EXCEPTION_RESPONSE, "Invalid screwdriver coil addr", 0x02);
  }

  return BusResult::failure(BusError::TIMEOUT, "Slave did not respond to write_single_coil");
}

BusResult MockModbusTransport::write_single_register(
  uint8_t slave_id, uint16_t addr, uint16_t value, int /*timeout_ms*/)
{
  std::lock_guard<std::mutex> lock(sim_mutex_);
  auto inj = check_injected_error(slave_id);
  if (!inj.ok) {
    return inj;
  }

  if (slave_id == cfg_.gripper.slave_id) {
    if (!tool_bus_connected(PhysicalTool::GRIPPER_90D)) {
      return BusResult::failure(BusError::TIMEOUT, "Gripper unmounted or unpowered");
    }
    if (addr == cfg_.gripper.reg_enable) {
      gripper_enabled_ = (value != 0);
      gripper_ready_ = gripper_enabled_;
      return BusResult::success();
    }
    if (addr == cfg_.gripper.reg_speed) {
      gripper_speed_pct_ = value;
      return BusResult::success();
    }
    if (addr == cfg_.gripper.reg_target_pos) {
      gripper_target_pos_units_ =
        (static_cast<int32_t>(value) << 16) | (gripper_target_pos_units_ & 0xFFFF);
      return BusResult::success();
    }
    if (addr == static_cast<uint16_t>(cfg_.gripper.reg_target_pos + 1)) {
      gripper_target_pos_units_ =
        (gripper_target_pos_units_ & ~0xFFFF) | static_cast<int32_t>(value);
      return BusResult::success();
    }
    if (addr == cfg_.gripper.reg_force) {
      gripper_force_pct_ = value;
      return BusResult::success();
    }
    if (addr == cfg_.gripper.reg_alarm_reset) {
      gripper_alarm_ = 0;
      return BusResult::success();
    }
    if (addr == cfg_.gripper.reg_trigger) {
      if (!gripper_enabled_) {
        return BusResult::failure(BusError::EXCEPTION_RESPONSE, "Gripper not enabled", 0x04);
      }
      if (value == 1) {
        const double target_mm =
          static_cast<double>(gripper_target_pos_units_) / cfg_.gripper.pos_units_per_mm;
        const double current_mm =
          static_cast<double>(gripper_real_pos_units_) / cfg_.gripper.pos_units_per_mm;
        const bool close_increases = cfg_.gripper.close_position_mm > cfg_.gripper.open_position_mm;
        if (close_increases) {
          const double stop_mm = std::clamp(
            cfg_.gripper.close_position_mm - gripper_object_width_mm_,
            cfg_.gripper.open_position_mm, cfg_.gripper.close_position_mm);
          if (
            gripper_object_width_mm_ > 0.0 &&
            target_mm > stop_mm + 0.1 &&
            current_mm <= stop_mm + 0.1)
          {
            gripper_real_pos_units_ =
              static_cast<int32_t>(std::llround(stop_mm * cfg_.gripper.pos_units_per_mm));
            gripper_torque_reached_ = true;
            gripper_pos_reached_ = false;
            gripper_current_ma_ = 420;
          } else {
            gripper_real_pos_units_ = gripper_target_pos_units_;
            gripper_torque_reached_ =
              std::abs(target_mm - cfg_.gripper.close_position_mm) <= 0.5;
            gripper_pos_reached_ = true;
            gripper_current_ma_ = gripper_torque_reached_ ? 120 : 55;
          }
        } else {
          if (
            gripper_object_width_mm_ >= 0.0 &&
            target_mm < gripper_object_width_mm_ - 0.1 &&
            current_mm >= gripper_object_width_mm_ - 0.1)
          {
            // Blocked by grasped workpiece
            gripper_real_pos_units_ =
              static_cast<int32_t>(std::llround(gripper_object_width_mm_ * cfg_.gripper.pos_units_per_mm));
            gripper_torque_reached_ = true;
            gripper_pos_reached_ = false;
            gripper_current_ma_ = 420;
          } else {
            gripper_real_pos_units_ = gripper_target_pos_units_;
            gripper_torque_reached_ = false;
            gripper_pos_reached_ = true;
            gripper_current_ma_ = 55;
          }
        }
        gripper_ready_ = true;
      }
      return BusResult::success();
    }
    return BusResult::success();
  }

  return BusResult::failure(BusError::TIMEOUT, "Slave did not respond to write_single_register");
}

BusResult MockModbusTransport::write_multiple_registers(
  uint8_t slave_id, uint16_t addr, const std::vector<uint16_t> & values, int /*timeout_ms*/)
{
  std::lock_guard<std::mutex> lock(sim_mutex_);
  auto inj = check_injected_error(slave_id);
  if (!inj.ok) {
    return inj;
  }

  if (slave_id == cfg_.suction.slave_id) {
    if (!tool_bus_connected(PhysicalTool::SUCTION_EVS01)) {
      return BusResult::failure(BusError::TIMEOUT, "Suction unmounted or unpowered");
    }
    touch_suction_comm_clock();
    for (size_t i = 0; i < values.size(); ++i) {
      const uint16_t a = static_cast<uint16_t>(addr + i);
      const uint16_t v = values[i];
      if (a == cfg_.suction.reg_mode) {
        suction_io_mode_ = ((v & 0x00FF) != 0);
      } else if (a == cfg_.suction.reg_adv_param) {
        // High byte is maxVal = 100 - target_vac_pct
        const int max_val = static_cast<int>((v >> 8) & 0xFF);
        suction_target_vac_pct_ = std::clamp(100 - max_val, 0, cfg_.suction.max_vacuum_pct);
      } else if (a == cfg_.suction.reg_ctrl) {
        if (suction_io_mode_) {
          continue;  // ignores 485 motion when in IO mode
        }
        const bool r_act = (v & 0x0001) != 0;
        const bool r_atr = (v & 0x0004) != 0;
        const bool r_gto = (v & 0x0008) != 0;
        if (!r_act) {
          suction_activated_ = false;
          suction_sucking_ = false;
          suction_releasing_ = false;
          suction_fault_bits_ = 0;  // reset clearable faults on rACT=0
        } else {
          suction_activated_ = true;
          if (r_atr) {
            suction_releasing_ = true;
            suction_sucking_ = false;
          } else if (r_gto) {
            suction_sucking_ = true;
            suction_releasing_ = false;
          } else {
            suction_sucking_ = false;
            suction_releasing_ = false;
          }
        }
      }
    }
    return BusResult::success();
  }

  if (slave_id == cfg_.gripper.slave_id) {
    if (!tool_bus_connected(PhysicalTool::GRIPPER_90D)) {
      return BusResult::failure(BusError::TIMEOUT, "Gripper unmounted or unpowered");
    }
    if (addr == cfg_.gripper.reg_target_pos && values.size() == 2) {
      const uint32_t u =
        (static_cast<uint32_t>(values[0]) << 16) | static_cast<uint32_t>(values[1]);
      gripper_target_pos_units_ = static_cast<int32_t>(u);
      return BusResult::success();
    }
    for (size_t i = 0; i < values.size(); ++i) {
      const uint16_t a = static_cast<uint16_t>(addr + i);
      if (a == cfg_.gripper.reg_enable) {
        gripper_enabled_ = (values[i] != 0);
        gripper_ready_ = gripper_enabled_;
      } else if (a == cfg_.gripper.reg_speed) {
        gripper_speed_pct_ = values[i];
      } else if (a == cfg_.gripper.reg_force) {
        gripper_force_pct_ = values[i];
      }
    }
    return BusResult::success();
  }

  return BusResult::failure(BusError::TIMEOUT, "Slave did not respond to write_multiple_registers");
}

}  // namespace rm_tool_manager
