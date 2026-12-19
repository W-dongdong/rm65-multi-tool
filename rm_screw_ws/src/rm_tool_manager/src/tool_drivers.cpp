#include "rm_tool_manager/tool_drivers.hpp"

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <thread>

namespace rm_tool_manager
{

namespace
{

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

}  // namespace

// ======================== QuickLinkL2Driver ========================

QuickLinkL2Driver::QuickLinkL2Driver(
  std::shared_ptr<ModbusRtuBus> bus, const QuickLinkConfig & cfg)
: bus_(std::move(bus)), cfg_(cfg)
{
}

void QuickLinkL2Driver::mark_offline()
{
  state_.online = false;
  state_.locked = false;
  state_.power_on = false;
  state_.lock_detail = 0;
}

DriverResult QuickLinkL2Driver::probe_firmware()
{
  uint16_t fw = 0;
  const BusResult res = bus_->read_holding_register(cfg_.slave_id, cfg_.reg_firmware, fw);
  if (!res.ok) {
    return DriverResult::failure("QuickLink probe firmware failed: " + res.detail);
  }
  state_.online = true;
  state_.firmware_known = true;
  if (fw == 0x0101) {
    state_.is_v1_1 = true;
    state_.firmware_version = "V1.1";
  } else if (fw == 0x0100) {
    state_.is_v1_1 = false;
    state_.firmware_version = "V1.0";
  } else {
    state_.is_v1_1 = (fw > 0x0100);
    state_.firmware_version = "0x" + std::to_string(fw);
  }
  return DriverResult::success("Firmware " + state_.firmware_version);
}

DriverResult QuickLinkL2Driver::poll_status()
{
  if (!state_.firmware_known) {
    auto fw_res = probe_firmware();
    if (!fw_res.ok) {
      state_.online = false;
      return fw_res;
    }
  }

  std::vector<uint8_t> lock_bit;
  const auto r1 = bus_->read_coils(cfg_.slave_id, cfg_.coil_lock, 1, lock_bit);
  if (!r1.ok || lock_bit.empty()) {
    state_.online = false;
    return DriverResult::failure("QuickLink read lock coil failed: " + r1.detail);
  }

  std::vector<uint8_t> power_bit;
  const auto r2 = bus_->read_coils(cfg_.slave_id, cfg_.coil_power, 1, power_bit);
  if (!r2.ok || power_bit.empty()) {
    state_.online = false;
    return DriverResult::failure("QuickLink read power coil failed: " + r2.detail);
  }

  const bool coil_locked = (lock_bit[0] != 0);
  state_.power_on = (power_bit[0] != 0);

  uint16_t temp = 0;
  const auto r3 = bus_->read_holding_register(cfg_.slave_id, cfg_.reg_temp, temp);
  if (r3.ok) {
    state_.temperature_c = temp;
  }

  if (state_.is_v1_1) {
    uint16_t err_reg = 0;
    const auto r4 = bus_->read_holding_register(cfg_.slave_id, cfg_.reg_error_v1_1, err_reg);
    if (!r4.ok) {
      state_.online = false;
      return DriverResult::failure("QuickLink V1.1 read error reg failed: " + r4.detail);
    }
    state_.error_code = static_cast<int32_t>(err_reg);

    uint16_t detail_reg = 0;
    const auto r5 = bus_->read_holding_register(cfg_.slave_id, cfg_.reg_lock_detail_v1_1, detail_reg);
    if (!r5.ok) {
      state_.online = false;
      return DriverResult::failure("QuickLink V1.1 read lock_detail failed: " + r5.detail);
    }
    state_.lock_detail = detail_reg;
    state_.locked = coil_locked && (detail_reg == 1);
  } else {
    state_.error_code = 0;
    state_.lock_detail = coil_locked ? 1 : 0;
    state_.locked = coil_locked;
  }

  state_.online = true;
  return DriverResult::success();
}

DriverResult QuickLinkL2Driver::set_power(bool on)
{
  const auto wr = bus_->write_single_coil(cfg_.slave_id, cfg_.coil_power, on);
  if (!wr.ok) {
    return DriverResult::failure("QuickLink set_power write failed: " + wr.detail);
  }

  const auto deadline =
    std::chrono::steady_clock::now() + std::chrono::milliseconds(cfg_.power_verify_timeout_ms);
  while (true) {
    const auto st = poll_status();
    if (st.ok && state_.power_on == on) {
      return DriverResult::success(on ? "QuickLink power ON verified" : "QuickLink power OFF verified");
    }
    if (std::chrono::steady_clock::now() >= deadline) {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
  }

  return DriverResult::failure(
    std::string("QuickLink power readback verification failed (expected ") +
    (on ? "ON" : "OFF") + ", observed " + (state_.power_on ? "ON" : "OFF") + ")");
}

DriverResult QuickLinkL2Driver::lock()
{
  if (!state_.firmware_known) {
    auto fw_res = probe_firmware();
    if (!fw_res.ok) {
      return fw_res;
    }
  }

  const auto wr = bus_->write_single_coil(cfg_.slave_id, cfg_.coil_lock, true);
  if (!wr.ok) {
    return DriverResult::failure("QuickLink lock write failed: " + wr.detail);
  }

  const auto deadline =
    std::chrono::steady_clock::now() + std::chrono::milliseconds(cfg_.lock_verify_timeout_ms);
  while (true) {
    const auto st = poll_status();
    if (st.ok) {
      if (state_.error_code != 0) {
        return DriverResult::failure(
          "QuickLink V1.1 reported error code " + std::to_string(state_.error_code) +
          " during lock");
      }
      if (state_.locked) {
        return DriverResult::success("QuickLink lock verified (" + state_.firmware_version + ")");
      }
    }
    if (std::chrono::steady_clock::now() >= deadline) {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(40));
  }

  if (state_.is_v1_1 && state_.lock_detail != 1) {
    return DriverResult::failure(
      "QuickLink V1.1 lock incomplete: lock_detail=" + std::to_string(state_.lock_detail) +
      " (requires 1 = dual-sensor verified)");
  }
  return DriverResult::failure("QuickLink lock verification timed out");
}

DriverResult QuickLinkL2Driver::unlock()
{
  // CRITICAL SAFETY GUARD: Never unlock while tool-side 24V power is ON or unreadable.
  std::vector<uint8_t> power_bit;
  const auto pwr_res = bus_->read_coils(cfg_.slave_id, cfg_.coil_power, 1, power_bit);
  if (!pwr_res.ok || power_bit.empty()) {
    return DriverResult::failure(
      "Refusing unlock: unable to read tool power state (" + pwr_res.detail + ")");
  }
  state_.power_on = (power_bit[0] != 0);
  if (state_.power_on) {
    return DriverResult::failure(
      "Anti-hot-plug violation: tool-side 24V power is still ON (0x0001==1); refusing unlock");
  }

  const auto wr = bus_->write_single_coil(cfg_.slave_id, cfg_.coil_lock, false);
  if (!wr.ok) {
    return DriverResult::failure("QuickLink unlock write failed: " + wr.detail);
  }

  const auto deadline =
    std::chrono::steady_clock::now() + std::chrono::milliseconds(cfg_.lock_verify_timeout_ms);
  while (true) {
    const auto st = poll_status();
    if (st.ok && !state_.locked && state_.lock_detail == 0) {
      return DriverResult::success("QuickLink unlock verified");
    }
    if (std::chrono::steady_clock::now() >= deadline) {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(40));
  }

  return DriverResult::failure("QuickLink unlock verification timed out");
}

// ======================== JodellEvs01Driver ========================

JodellEvs01Driver::JodellEvs01Driver(
  std::shared_ptr<ModbusRtuBus> bus, const SuctionConfig & cfg)
: bus_(std::move(bus)), cfg_(cfg)
{
}

void JodellEvs01Driver::mark_offline()
{
  state_.online = false;
  state_.activated = false;
  state_.regulating = false;
  state_.g_sta = 0;
  state_.g_obj = 0;
  state_.attached = false;
  state_.vacuum_kpa = kNaN;
  state_.fault_code = 0;
  state_.temperature_c = 0;
  state_.state_name = "OFFLINE";
}

DriverResult JodellEvs01Driver::initialize_after_power_on()
{
  // Per EVS manual & EvsClawControl_01: ensure Modbus mode (0x03ED = 0), then re-send rACT=1 (0x03E8 = 1)
  const auto m_res = bus_->write_multiple_registers(cfg_.slave_id, cfg_.reg_mode, {0x0000});
  if (!m_res.ok) {
    return DriverResult::failure("EVS01 set Modbus mode (0x03ED) failed: " + m_res.detail);
  }
  const auto e_res = bus_->write_multiple_registers(cfg_.slave_id, cfg_.reg_ctrl, {0x0001});
  if (!e_res.ok) {
    return DriverResult::failure("EVS01 enable (rACT=1) failed: " + e_res.detail);
  }
  const auto st = poll_status();
  if (!st.ok) {
    return st;
  }
  if (!state_.activated) {
    return DriverResult::failure("EVS01 did not report gACT=1 after enable");
  }
  return DriverResult::success("EVS01 enabled (rACT=1)");
}

DriverResult JodellEvs01Driver::suck(int target_vacuum_pct, int min_vacuum_pct, int timeout_100ms)
{
  const int tgt = std::clamp(
    target_vacuum_pct > 0 ? target_vacuum_pct : cfg_.default_target_vacuum_pct,
    1, cfg_.max_vacuum_pct);
  const int min_pct = std::clamp(
    min_vacuum_pct > 0 ? min_vacuum_pct : cfg_.default_min_vacuum_pct,
    0, tgt);
  const int to_100ms = std::clamp(
    timeout_100ms > 0 ? timeout_100ms : cfg_.default_timeout_100ms,
    1, 255);

  const uint16_t max_val = static_cast<uint16_t>(100 - tgt);
  const uint16_t min_val = static_cast<uint16_t>(100 - min_pct);
  const uint16_t reg1 = static_cast<uint16_t>(max_val << 8);
  const uint16_t reg2 = static_cast<uint16_t>((min_val << 8) | (to_100ms & 0xFF));

  const auto p_res =
    bus_->write_multiple_registers(cfg_.slave_id, cfg_.reg_adv_param, {reg1, reg2});
  if (!p_res.ok) {
    return DriverResult::failure("EVS01 write suction params failed: " + p_res.detail);
  }

  // rACT=1 (bit0) | rMODE=1 (bit1, adv) | rGTO=1 (bit3) => 0x000B
  const auto c_res = bus_->write_multiple_registers(cfg_.slave_id, cfg_.reg_ctrl, {0x000B});
  if (!c_res.ok) {
    return DriverResult::failure("EVS01 suck command failed: " + c_res.detail);
  }

  const auto st = poll_status();
  if (!st.ok) {
    return st;
  }
  return DriverResult::success(
    state_.attached ? "Suction active and workpiece attached" : "Suction active (no workpiece detected yet)");
}

DriverResult JodellEvs01Driver::release()
{
  // rACT=1 (bit0) | rATR=1 (bit2, blow-off release) => 0x0005
  const auto c_res = bus_->write_multiple_registers(cfg_.slave_id, cfg_.reg_ctrl, {0x0005});
  if (!c_res.ok) {
    return DriverResult::failure("EVS01 release command failed: " + c_res.detail);
  }
  const auto st = poll_status();
  if (!st.ok) {
    return st;
  }
  state_.state_name = "RELEASING";
  return DriverResult::success("Suction release (blow-off) executed");
}

DriverResult JodellEvs01Driver::stop()
{
  // Keep rACT=1 so device remains ready; clear rGTO & rATR => 0x0001
  const auto c_res = bus_->write_multiple_registers(cfg_.slave_id, cfg_.reg_ctrl, {0x0001});
  if (!c_res.ok) {
    return DriverResult::failure("EVS01 stop command failed: " + c_res.detail);
  }
  return poll_status();
}

DriverResult JodellEvs01Driver::poll_status()
{
  const uint16_t min_reg = std::min({cfg_.reg_status, cfg_.reg_fault, cfg_.reg_vacuum, cfg_.reg_temp_volt});
  const uint16_t max_reg = std::max({cfg_.reg_status, cfg_.reg_fault, cfg_.reg_vacuum, cfg_.reg_temp_volt});
  const uint16_t span = static_cast<uint16_t>(max_reg - min_reg + 1);

  uint16_t reg_st = 0;
  uint16_t reg_flt = 0;
  uint16_t reg_vac = 0;
  uint16_t reg_tv = 0;

  if (span <= 32) {
    std::vector<uint16_t> regs;
    const auto r = bus_->read_input_registers(cfg_.slave_id, min_reg, span, regs);
    if (!r.ok || regs.size() < span) {
      mark_offline();
      return DriverResult::failure("EVS01 poll input registers failed: " + r.detail);
    }
    reg_st = regs[cfg_.reg_status - min_reg];
    reg_flt = regs[cfg_.reg_fault - min_reg];
    reg_vac = regs[cfg_.reg_vacuum - min_reg];
    reg_tv = regs[cfg_.reg_temp_volt - min_reg];
  } else {
    std::vector<uint16_t> tmp;
    if (!bus_->read_input_registers(cfg_.slave_id, cfg_.reg_status, 1, tmp).ok || tmp.empty()) {
      mark_offline();
      return DriverResult::failure("EVS01 read status failed");
    }
    reg_st = tmp[0];
    if (!bus_->read_input_registers(cfg_.slave_id, cfg_.reg_fault, 1, tmp).ok || tmp.empty()) {
      mark_offline();
      return DriverResult::failure("EVS01 read fault failed");
    }
    reg_flt = tmp[0];
    if (!bus_->read_input_registers(cfg_.slave_id, cfg_.reg_vacuum, 1, tmp).ok || tmp.empty()) {
      mark_offline();
      return DriverResult::failure("EVS01 read vacuum failed");
    }
    reg_vac = tmp[0];
    if (!bus_->read_input_registers(cfg_.slave_id, cfg_.reg_temp_volt, 1, tmp).ok || tmp.empty()) {
      mark_offline();
      return DriverResult::failure("EVS01 read temp/volt failed");
    }
    reg_tv = tmp[0];
  }

  state_.online = true;
  state_.activated = (reg_st & 0x0001) != 0;
  state_.regulating = (reg_st & 0x0008) != 0;
  state_.g_sta = static_cast<uint8_t>((reg_st >> 4) & 0x03);
  state_.g_obj = static_cast<uint8_t>((reg_st >> 6) & 0x03);
  state_.attached = (state_.g_obj == 1 || state_.g_obj == 2);

  const uint8_t g_po = static_cast<uint8_t>((reg_vac >> 8) & 0xFF);
  state_.vacuum_kpa = static_cast<double>(g_po) - 100.0;
  state_.fault_code = static_cast<int32_t>(reg_flt);
  state_.temperature_c = static_cast<uint8_t>((reg_tv >> 8) & 0xFF);

  if (state_.fault_code != 0) {
    state_.state_name = "FAULT";
  } else if (!state_.activated) {
    state_.state_name = "DISABLED";
  } else if (state_.attached) {
    state_.state_name = "ATTACHED";
  } else if (state_.regulating) {
    state_.state_name = (state_.g_obj == 3) ? "NO_OBJECT" : "SUCKING";
  } else {
    state_.state_name = "IDLE";
  }

  return DriverResult::success();
}

// ======================== ChangingTekGripperDriver ========================

ChangingTekGripperDriver::ChangingTekGripperDriver(
  std::shared_ptr<ModbusRtuBus> bus, const GripperConfig & cfg)
: bus_(std::move(bus)), cfg_(cfg)
{
}

void ChangingTekGripperDriver::mark_offline()
{
  state_.online = false;
  state_.enabled = false;
  state_.ready = false;
  state_.pos_reached = false;
  state_.torque_reached = false;
  state_.grasped = false;
  state_.position_mm = kNaN;
  state_.current_raw = 0;
  state_.alarm_code = 0;
  state_.state_name = "OFFLINE";
}

DriverResult ChangingTekGripperDriver::enable(bool en)
{
  const auto res = bus_->write_single_register(cfg_.slave_id, cfg_.reg_enable, en ? 1 : 0);
  if (!res.ok) {
    return DriverResult::failure("Gripper enable write failed: " + res.detail);
  }
  const auto st = poll_status();
  if (!st.ok) {
    return st;
  }
  if (state_.enabled != en) {
    return DriverResult::failure("Gripper enable state mismatch after write");
  }
  return DriverResult::success(en ? "Gripper enabled" : "Gripper disabled");
}

DriverResult ChangingTekGripperDriver::move_to(
  double target_mm, int speed_pct, int force_pct, bool wait_done)
{
  const double clamped_mm = std::clamp(target_mm, 0.0, cfg_.max_stroke_mm);
  const int spd = std::clamp(
    speed_pct > 0 ? speed_pct : cfg_.default_speed_pct, 1, 100);
  const int frc = std::clamp(
    force_pct > 0 ? force_pct : cfg_.default_force_pct, 1, 100);

  const int32_t units =
    static_cast<int32_t>(std::llround(clamped_mm * cfg_.pos_units_per_mm));
  const uint32_t u_units = static_cast<uint32_t>(units);
  const uint16_t hi = static_cast<uint16_t>((u_units >> 16) & 0xFFFF);
  const uint16_t lo = static_cast<uint16_t>(u_units & 0xFFFF);

  if (const auto r = bus_->write_multiple_registers(cfg_.slave_id, cfg_.reg_target_pos, {hi, lo});
      !r.ok)
  {
    return DriverResult::failure("Gripper write target position failed: " + r.detail);
  }
  if (const auto r = bus_->write_single_register(cfg_.slave_id, cfg_.reg_speed, static_cast<uint16_t>(spd));
      !r.ok)
  {
    return DriverResult::failure("Gripper write speed failed: " + r.detail);
  }
  if (const auto r = bus_->write_single_register(cfg_.slave_id, cfg_.reg_force, static_cast<uint16_t>(frc));
      !r.ok)
  {
    return DriverResult::failure("Gripper write force failed: " + r.detail);
  }
  if (const auto r = bus_->write_single_register(cfg_.slave_id, cfg_.reg_trigger, 1); !r.ok) {
    return DriverResult::failure("Gripper trigger move failed: " + r.detail);
  }

  if (!wait_done) {
    return poll_status();
  }

  const auto deadline =
    std::chrono::steady_clock::now() + std::chrono::milliseconds(cfg_.move_timeout_ms);
  while (true) {
    const auto st = poll_status();
    if (!st.ok) {
      return st;
    }
    if (state_.alarm_code != 0) {
      return DriverResult::failure(
        "Gripper alarm bitmask=0x" + std::to_string(state_.alarm_code));
    }
    if (state_.ready || state_.torque_reached || state_.pos_reached) {
      return DriverResult::success(
        state_.grasped ? "Gripper grasped object (torque reached)" : "Gripper reached target position");
    }
    if (std::chrono::steady_clock::now() >= deadline) {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
  }

  return DriverResult::failure("Gripper move timed out waiting for completion");
}

DriverResult ChangingTekGripperDriver::open(int speed_pct, int force_pct, bool wait_done)
{
  return move_to(cfg_.open_position_mm, speed_pct, force_pct, wait_done);
}

DriverResult ChangingTekGripperDriver::close(int speed_pct, int force_pct, bool wait_done)
{
  return move_to(cfg_.close_position_mm, speed_pct, force_pct, wait_done);
}

DriverResult ChangingTekGripperDriver::poll_status()
{
  uint16_t en_reg = 0;
  const auto r_en = bus_->read_holding_register(cfg_.slave_id, cfg_.reg_enable, en_reg);
  if (!r_en.ok) {
    mark_offline();
    return DriverResult::failure("Gripper read enable state failed: " + r_en.detail);
  }

  const uint16_t min_reg = std::min({
    cfg_.reg_torque_reached,
    cfg_.reg_pos_reached,
    cfg_.reg_ready,
    cfg_.reg_real_pos,
    cfg_.reg_current,
    cfg_.reg_alarm,
  });
  const uint16_t max_reg = std::max({
    cfg_.reg_torque_reached,
    cfg_.reg_pos_reached,
    cfg_.reg_ready,
    static_cast<uint16_t>(cfg_.reg_real_pos + 1),
    cfg_.reg_current,
    cfg_.reg_alarm,
  });
  const uint16_t span = static_cast<uint16_t>(max_reg - min_reg + 1);

  uint16_t torque_reg = 0;
  uint16_t pos_reg = 0;
  uint16_t ready_reg = 0;
  uint16_t pos_hi = 0;
  uint16_t pos_lo = 0;
  uint16_t cur_reg = 0;
  uint16_t alarm_reg = 0;

  if (span <= 64) {
    std::vector<uint16_t> regs;
    const auto r = bus_->read_holding_registers(cfg_.slave_id, min_reg, span, regs);
    if (!r.ok || regs.size() < span) {
      mark_offline();
      return DriverResult::failure("Gripper poll feedback registers failed: " + r.detail);
    }
    torque_reg = regs[cfg_.reg_torque_reached - min_reg];
    pos_reg = regs[cfg_.reg_pos_reached - min_reg];
    ready_reg = regs[cfg_.reg_ready - min_reg];
    pos_hi = regs[cfg_.reg_real_pos - min_reg];
    pos_lo = regs[cfg_.reg_real_pos + 1 - min_reg];
    cur_reg = regs[cfg_.reg_current - min_reg];
    alarm_reg = regs[cfg_.reg_alarm - min_reg];
  } else {
    std::vector<uint16_t> pos_pair;
    if (!bus_->read_holding_register(cfg_.slave_id, cfg_.reg_torque_reached, torque_reg).ok ||
        !bus_->read_holding_register(cfg_.slave_id, cfg_.reg_pos_reached, pos_reg).ok ||
        !bus_->read_holding_register(cfg_.slave_id, cfg_.reg_ready, ready_reg).ok ||
        !bus_->read_holding_registers(cfg_.slave_id, cfg_.reg_real_pos, 2, pos_pair).ok ||
        pos_pair.size() < 2 ||
        !bus_->read_holding_register(cfg_.slave_id, cfg_.reg_current, cur_reg).ok ||
        !bus_->read_holding_register(cfg_.slave_id, cfg_.reg_alarm, alarm_reg).ok)
    {
      mark_offline();
      return DriverResult::failure("Gripper individual register read failed");
    }
    pos_hi = pos_pair[0];
    pos_lo = pos_pair[1];
  }

  state_.online = true;
  state_.enabled = (en_reg != 0);
  state_.torque_reached = (torque_reg != 0);
  state_.pos_reached = (pos_reg != 0);
  state_.ready = (ready_reg != 0);
  const uint32_t u_pos = (static_cast<uint32_t>(pos_hi) << 16) | static_cast<uint32_t>(pos_lo);
  const int32_t s_pos = static_cast<int32_t>(u_pos);
  state_.position_mm = static_cast<double>(s_pos) / cfg_.pos_units_per_mm;
  state_.current_raw = cur_reg;
  state_.alarm_code = static_cast<int32_t>(alarm_reg);
  state_.grasped = state_.torque_reached && ((state_.alarm_code & 0x20) == 0);

  if (state_.alarm_code != 0) {
    state_.state_name = "ALARM";
  } else if (!state_.enabled) {
    state_.state_name = "DISABLED";
  } else if (state_.grasped) {
    state_.state_name = "GRASPED";
  } else if (state_.pos_reached) {
    state_.state_name = "REACHED";
  } else if (!state_.ready) {
    state_.state_name = "MOVING";
  } else {
    state_.state_name = "READY";
  }

  return DriverResult::success();
}

// ======================== ScrewdriverRelayDriver ========================

ScrewdriverRelayDriver::ScrewdriverRelayDriver(
  std::shared_ptr<ModbusRtuBus> bus, const ScrewdriverConfig & cfg)
: bus_(std::move(bus)), cfg_(cfg)
{
}

void ScrewdriverRelayDriver::mark_offline()
{
  state_.online = false;
  state_.link_ok = false;
  state_.running = false;
  state_.reverse = false;
  state_.relay_on = false;
  state_.torque_reached = false;
  state_.elapsed_s = 0.0;
  state_.target_duration_s = 0.0;
  state_.state_name = "OFFLINE";
}

DriverResult ScrewdriverRelayDriver::next_cycle()
{
  return DriverResult::failure(
    "Split NEXT/ROTATE cycle is only supported by the ESP32 serial screwdriver backend");
}

DriverResult ScrewdriverRelayDriver::rotate()
{
  return DriverResult::failure(
    "Split NEXT/ROTATE cycle is only supported by the ESP32 serial screwdriver backend");
}

DriverResult ScrewdriverRelayDriver::start(double duration_s, bool reverse)
{
  if (reverse && !cfg_.supports_reverse) {
    return DriverResult::failure("Screwdriver relay does not support reverse in config");
  }

  double eff = (duration_s > 0.0) ? duration_s : cfg_.default_run_duration_s;
  eff = std::min(eff, cfg_.max_run_duration_s);

  if (cfg_.supports_reverse) {
    const uint16_t off_coil = reverse ? cfg_.coil_forward : cfg_.coil_reverse;
    const auto off_res = bus_->write_single_coil(cfg_.slave_id, off_coil, false);
    if (!off_res.ok) {
      return DriverResult::failure("Screwdriver interlock off-coil write failed: " + off_res.detail);
    }
  }

  const uint16_t on_coil = reverse ? cfg_.coil_reverse : cfg_.coil_forward;
  const auto on_res = bus_->write_single_coil(cfg_.slave_id, on_coil, true);
  if (!on_res.ok) {
    return DriverResult::failure("Screwdriver start coil write failed: " + on_res.detail);
  }

  run_start_ = std::chrono::steady_clock::now();
  state_.target_duration_s = eff;
  state_.elapsed_s = 0.0;

  const auto st = poll_status();
  if (!st.ok) {
    return st;
  }
  return DriverResult::success(
    reverse ? "Screwdriver reverse started" : "Screwdriver forward started");
}

DriverResult ScrewdriverRelayDriver::stop()
{
  const auto r1 = bus_->write_single_coil(cfg_.slave_id, cfg_.coil_forward, false);
  if (!r1.ok) {
    return DriverResult::failure("Screwdriver stop forward coil failed: " + r1.detail);
  }
  if (cfg_.supports_reverse) {
    const auto r2 = bus_->write_single_coil(cfg_.slave_id, cfg_.coil_reverse, false);
    if (!r2.ok) {
      return DriverResult::failure("Screwdriver stop reverse coil failed: " + r2.detail);
    }
  }
  state_.target_duration_s = 0.0;
  return poll_status();
}

bool ScrewdriverRelayDriver::check_watchdog(std::string * out_msg)
{
  if (!state_.running) {
    return false;
  }
  const double elapsed =
    std::chrono::duration<double>(std::chrono::steady_clock::now() - run_start_).count();
  state_.elapsed_s = elapsed;

  const double limit =
    (state_.target_duration_s > 0.0)
      ? std::min(state_.target_duration_s, cfg_.max_run_duration_s)
      : cfg_.max_run_duration_s;
  if (elapsed >= limit) {
    const auto st = stop();
    if (out_msg) {
      *out_msg = st.ok ? "Screwdriver auto-stopped after duration/watchdog limit"
                       : ("Screwdriver watchdog stop failed: " + st.message);
    }
    return true;
  }
  return false;
}

DriverResult ScrewdriverRelayDriver::poll_status()
{
  std::vector<uint8_t> fwd_bit;
  const auto r1 = bus_->read_coils(cfg_.slave_id, cfg_.coil_forward, 1, fwd_bit);
  if (!r1.ok || fwd_bit.empty()) {
    mark_offline();
    return DriverResult::failure("Screwdriver read forward coil failed: " + r1.detail);
  }

  bool rev_on = false;
  if (cfg_.supports_reverse) {
    std::vector<uint8_t> rev_bit;
    const auto r2 = bus_->read_coils(cfg_.slave_id, cfg_.coil_reverse, 1, rev_bit);
    if (!r2.ok || rev_bit.empty()) {
      mark_offline();
      return DriverResult::failure("Screwdriver read reverse coil failed: " + r2.detail);
    }
    rev_on = (rev_bit[0] != 0);
  }

  const bool fwd_on = (fwd_bit[0] != 0);
  state_.online = true;
  state_.link_ok = true;
  state_.running = fwd_on || rev_on;
  state_.relay_on = fwd_on || rev_on;
  state_.reverse = rev_on && !fwd_on;
  if (state_.running) {
    state_.elapsed_s =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - run_start_).count();
    state_.state_name = state_.reverse ? "RUNNING_REV" : "RUNNING_FWD";
  } else {
    state_.elapsed_s = 0.0;
    state_.state_name = "STOPPED";
  }

  return DriverResult::success();
}

}  // namespace rm_tool_manager
