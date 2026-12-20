#include "rm_tool_manager/tool_drivers.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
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
    const unsigned maj = (fw >> 8) & 0xFFU;
    const unsigned min = fw & 0xFFU;
    state_.firmware_version = "V" + std::to_string(maj) + "." + std::to_string(min);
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

  // Frame 1: read lock + power coils together when contiguous (default 0x0000, count 2).
  bool coil_locked = false;
  bool coil_power = false;
  if (cfg_.coil_power == static_cast<uint16_t>(cfg_.coil_lock + 1)) {
    std::vector<uint8_t> coils;
    const auto rc = bus_->read_coils(cfg_.slave_id, cfg_.coil_lock, 2, coils);
    if (!rc.ok || coils.size() < 2) {
      state_.online = false;
      return DriverResult::failure("QuickLink read lock/power coils failed: " + rc.detail);
    }
    coil_locked = (coils[0] != 0);
    coil_power = (coils[1] != 0);
  } else {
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
    coil_locked = (lock_bit[0] != 0);
    coil_power = (power_bit[0] != 0);
  }

  // Frame 2: read holding registers in a single frame (0x0000..0x0005 on V1.1).
  if (state_.is_v1_1) {
    const uint16_t min_reg =
      std::min({cfg_.reg_temp, cfg_.reg_error_v1_1, cfg_.reg_lock_detail_v1_1});
    const uint16_t max_reg =
      std::max({cfg_.reg_temp, cfg_.reg_error_v1_1, cfg_.reg_lock_detail_v1_1});
    const uint16_t span = static_cast<uint16_t>(max_reg - min_reg + 1);

    if (span <= 12) {
      std::vector<uint16_t> regs;
      const auto rh = bus_->read_holding_registers(cfg_.slave_id, min_reg, span, regs);
      if (!rh.ok || regs.size() < span) {
        state_.online = false;
        return DriverResult::failure("QuickLink V1.1 read status block failed: " + rh.detail);
      }
      state_.temperature_c = regs[cfg_.reg_temp - min_reg];
      state_.error_code = static_cast<int32_t>(regs[cfg_.reg_error_v1_1 - min_reg]);
      state_.lock_detail = regs[cfg_.reg_lock_detail_v1_1 - min_reg];
    } else {
      uint16_t temp = 0;
      uint16_t err_reg = 0;
      uint16_t detail_reg = 0;
      const auto r3 = bus_->read_holding_register(cfg_.slave_id, cfg_.reg_temp, temp);
      if (r3.ok) {
        state_.temperature_c = temp;
      }
      const auto r4 = bus_->read_holding_register(cfg_.slave_id, cfg_.reg_error_v1_1, err_reg);
      if (!r4.ok) {
        state_.online = false;
        return DriverResult::failure("QuickLink V1.1 read error reg failed: " + r4.detail);
      }
      const auto r5 =
        bus_->read_holding_register(cfg_.slave_id, cfg_.reg_lock_detail_v1_1, detail_reg);
      if (!r5.ok) {
        state_.online = false;
        return DriverResult::failure("QuickLink V1.1 read lock_detail failed: " + r5.detail);
      }
      state_.error_code = static_cast<int32_t>(err_reg);
      state_.lock_detail = detail_reg;
    }
    state_.power_on = coil_power;
    state_.locked = coil_locked && (state_.lock_detail == 1);
  } else {
    uint16_t temp = 0;
    const auto r3 = bus_->read_holding_register(cfg_.slave_id, cfg_.reg_temp, temp);
    if (r3.ok) {
      state_.temperature_c = temp;
    }
    state_.power_on = coil_power;
    state_.error_code = 0;
    state_.lock_detail = coil_locked ? 1 : 0;
    state_.locked = coil_locked;
  }

  state_.online = true;
  return DriverResult::success();
}

DriverResult QuickLinkL2Driver::set_power(bool on)
{
  const auto wr = bus_->write_single_coil(cfg_.slave_id, cfg_.coil_power, on, 1200, 1);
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

  // Single-shot 3.0s timeout: QuickLink L2 replies to 05H only after mechanical lock finishes.
  const auto wr = bus_->write_single_coil(cfg_.slave_id, cfg_.coil_lock, true, 3000, 0);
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

  // Single-shot 3.0s timeout: QuickLink L2 replies to 05H only after mechanical unlock finishes.
  const auto wr = bus_->write_single_coil(cfg_.slave_id, cfg_.coil_lock, false, 3000, 0);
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
  state_.raw_status_reg = 0;
  state_.state_name = "OFFLINE";
}

DriverResult JodellEvs01Driver::activate_with_settle(
  int settle_timeout_ms, bool allow_fc16_fallback, const char * context)
{
  // Ensure Modbus-RTU control mode (0x03ED = 0) before activation.
  const auto m_res = bus_->write_multiple_registers(cfg_.slave_id, cfg_.reg_mode, {0x0000});
  if (!m_res.ok) {
    return DriverResult::failure(
      std::string("EVS01 ") + context + " set Modbus mode (0x03ED) failed: " + m_res.detail);
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(40));

  // Per EVS08 Manual V1.1 §6.2.1 / §7.1 / §7.2: mandatory rACT=0 -> rACT=1 rising edge
  // stops and clears latched power-on / commOverTim / voltage faults before enabling.
  const auto clr_res = bus_->write_multiple_registers(cfg_.slave_id, cfg_.reg_ctrl, {0x0000});
  if (!clr_res.ok) {
    return DriverResult::failure(
      std::string("EVS01 ") + context + " clear (rACT=0) failed: " + clr_res.detail);
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(60));

  const auto e_res = bus_->write_multiple_registers(cfg_.slave_id, cfg_.reg_ctrl, {0x0001});
  if (!e_res.ok) {
    return DriverResult::failure(
      std::string("EVS01 ") + context + " enable (rACT=1) failed: " + e_res.detail);
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(60));

  const auto start = std::chrono::steady_clock::now();
  const auto deadline = start + std::chrono::milliseconds(std::max(120, settle_timeout_ms));
  bool tried_fc16_fallback = false;
  DriverResult last_st = DriverResult::success();

  while (true) {
    last_st = poll_status();
    if (last_st.ok && state_.activated) {
      return DriverResult::success(
        std::string("EVS01 enabled (rACT=1") + (tried_fc16_fallback ? ", FC16)" : ")"));
    }

    const auto now = std::chrono::steady_clock::now();
    if (now >= deadline) {
      break;
    }

    const auto elapsed_ms =
      std::chrono::duration_cast<std::chrono::milliseconds>(now - start).count();
    if (allow_fc16_fallback && !tried_fc16_fallback && elapsed_ms >= 450) {
      tried_fc16_fallback = true;
      // On Gen-3 rm_driver, num=1 emits FC06 while num=2 emits FC16 (10H), matching the
      // official Jodell manual & Python SDK. Keep rGTO=0 so the pump stays OFF.
      const int tgt = std::clamp(cfg_.default_target_vacuum_pct, 1, cfg_.max_vacuum_pct);
      const uint16_t reg_adv1 = static_cast<uint16_t>((100 - tgt) << 8);
      const auto fb0 =
        bus_->write_multiple_registers(cfg_.slave_id, cfg_.reg_ctrl, {0x0000, reg_adv1});
      if (!fb0.ok) {
        return DriverResult::failure(
          std::string("EVS01 ") + context + " FC16 fallback (rACT=0) failed: " + fb0.detail);
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(60));
      const auto fb1 =
        bus_->write_multiple_registers(cfg_.slave_id, cfg_.reg_ctrl, {0x0001, reg_adv1});
      if (!fb1.ok) {
        return DriverResult::failure(
          std::string("EVS01 ") + context + " FC16 fallback (rACT=1) failed: " + fb1.detail);
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(60));
      continue;
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(60));
  }

  if (!last_st.ok) {
    return last_st;
  }
  char diag[128];
  std::snprintf(
    diag, sizeof(diag),
    "raw_status=0x%04X, fault_code=0x%04X, g_sta=%u, g_obj=%u",
    static_cast<unsigned>(state_.raw_status_reg),
    static_cast<unsigned>(state_.fault_code & 0xFFFF),
    static_cast<unsigned>(state_.g_sta),
    static_cast<unsigned>(state_.g_obj));
  return DriverResult::failure(
    std::string("EVS01 did not report gACT=1 after ") + context + " (" + diag + ")");
}

DriverResult JodellEvs01Driver::initialize_after_power_on()
{
  return activate_with_settle(1200, true, "enable");
}

DriverResult JodellEvs01Driver::clear_fault()
{
  const auto act = activate_with_settle(600, true, "clear_fault");
  if (!act.ok) {
    return act;
  }
  if (state_.has_fatal_fault()) {
    return DriverResult::failure(
      "EVS01 fault remains after clear_fault (fault_code=" + std::to_string(state_.fault_code) + ")");
  }
  return DriverResult::success("EVS01 fault cleared and re-enabled");
}

DriverResult JodellEvs01Driver::suck(
  int target_vacuum_pct, int min_vacuum_pct, int timeout_100ms, bool wait_done)
{
  // Poll fresh fault state before commanding suction.
  const auto pre_st = poll_status();
  if (!pre_st.ok) {
    return pre_st;
  }
  if (state_.has_fatal_fault()) {
    const auto clr = clear_fault();
    if (!clr.ok) {
      return clr;
    }
  }

  const int tgt = std::clamp(
    target_vacuum_pct > 0 ? target_vacuum_pct : cfg_.default_target_vacuum_pct,
    1, cfg_.max_vacuum_pct);
  const int min_pct = std::clamp(
    min_vacuum_pct >= 0 ? min_vacuum_pct : cfg_.default_min_vacuum_pct,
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
  if (!wait_done) {
    return DriverResult::success(
      state_.attached ? "Suction active and workpiece attached" : "Suction active (no workpiece detected yet)");
  }

  const auto deadline = std::chrono::steady_clock::now() +
    std::chrono::milliseconds(to_100ms * 100 + 1500);
  while (true) {
    if (state_.attached) {
      return DriverResult::success(
        "Suction attached (vacuum=" + std::to_string(static_cast<int>(std::llround(state_.vacuum_kpa))) + " kPa)");
    }
    if (state_.has_fatal_fault()) {
      return DriverResult::failure(
        "Suction failed/timeout (fault_code=" + std::to_string(state_.fault_code) + ")");
    }
    if (std::chrono::steady_clock::now() >= deadline) {
      return DriverResult::failure("Suction wait_done timeout (no workpiece attached)");
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(80));
    const auto p = poll_status();
    if (!p.ok) {
      return p;
    }
  }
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
  if (state_.state_name != "FAULT" && state_.state_name != "DISABLED") {
    state_.state_name = "RELEASING";
  }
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
  state_.raw_status_reg = reg_st;
  state_.activated = (reg_st & 0x0001) != 0;
  state_.regulating = (reg_st & 0x0008) != 0;
  state_.g_sta = static_cast<uint8_t>((reg_st >> 4) & 0x03);
  state_.g_obj = static_cast<uint8_t>((reg_st >> 6) & 0x03);
  state_.attached = (state_.g_obj == 1 || state_.g_obj == 2);

  const uint8_t g_po = static_cast<uint8_t>((reg_vac >> 8) & 0xFF);
  state_.vacuum_kpa = static_cast<double>(g_po) - 100.0;
  state_.fault_code = static_cast<int32_t>(reg_flt);
  state_.temperature_c = static_cast<uint8_t>((reg_tv >> 8) & 0xFF);

  if (state_.has_fatal_fault()) {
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
  state_.empty_grasp = false;
  state_.calibrating = false;
  state_.status_word = 0;
  state_.flag_word = 0;
  state_.position_mm = kNaN;
  state_.current_raw = 0;
  state_.alarm_code = 0;
  state_.state_name = "OFFLINE";
}

DriverResult ChangingTekGripperDriver::initialize_after_power_on()
{
  // CTAG2F90-D performs ~2s self-calibration after 24V power-on during which RS485 may not reply.
  const int cal_ms = std::max(0, cfg_.power_on_calibration_ms);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(cal_ms);
  state_.calibrating = true;
  state_.state_name = "CALIBRATING";

  DriverResult last_poll = DriverResult::failure("No response during gripper power-on calibration");
  while (true) {
    last_poll = poll_status();
    if (last_poll.ok) {
      break;
    }
    if (std::chrono::steady_clock::now() >= deadline) {
      state_.calibrating = false;
      return DriverResult::failure(
        "Gripper did not come online after power-on calibration window (" +
        std::to_string(cal_ms) + " ms): " + last_poll.message);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
  }

  state_.calibrating = false;
  if (is_ctag2f90d_0400()) {
    (void)clear_alarm();
  }
  return enable(true);
}

DriverResult ChangingTekGripperDriver::clear_alarm()
{
  const auto r = bus_->write_single_register(cfg_.slave_id, cfg_.reg_alarm_reset, 1);
  if (!r.ok) {
    return DriverResult::failure("Gripper clear_alarm write failed: " + r.detail);
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  const auto st = poll_status();
  if (!st.ok) {
    return st;
  }
  return DriverResult::success("Gripper alarm cleared");
}

DriverResult ChangingTekGripperDriver::set_motion_profile(
  int speed_pct, int force_pct, int acc, int dec)
{
  const int spd = std::clamp(speed_pct > 0 ? speed_pct : cfg_.default_speed_pct, 1, 100);
  const int frc = std::clamp(force_pct > 0 ? force_pct : cfg_.default_force_pct, 1, 100);
  if (const auto r = bus_->write_single_register(
        cfg_.slave_id, cfg_.reg_speed, static_cast<uint16_t>(spd)); !r.ok)
  {
    return DriverResult::failure("Gripper write speed failed: " + r.detail);
  }
  if (const auto r = bus_->write_single_register(
        cfg_.slave_id, cfg_.reg_force, static_cast<uint16_t>(frc)); !r.ok)
  {
    return DriverResult::failure("Gripper write force failed: " + r.detail);
  }
  if (acc > 0) {
    if (const auto r = bus_->write_single_register(
          cfg_.slave_id, cfg_.reg_acc, static_cast<uint16_t>(acc)); !r.ok)
    {
      return DriverResult::failure("Gripper write acc failed: " + r.detail);
    }
  }
  if (dec > 0) {
    if (const auto r = bus_->write_single_register(
          cfg_.slave_id, cfg_.reg_dec, static_cast<uint16_t>(dec)); !r.ok)
    {
      return DriverResult::failure("Gripper write dec failed: " + r.detail);
    }
  }
  return DriverResult::success("Gripper motion profile updated");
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

DriverResult ChangingTekGripperDriver::write_target_position(double target_mm)
{
  const double clamped_mm = std::clamp(target_mm, 0.0, cfg_.max_stroke_mm);
  const int32_t units =
    static_cast<int32_t>(std::llround(clamped_mm * cfg_.pos_units_per_mm));
  const uint32_t u_units = static_cast<uint32_t>(units);
  const uint16_t hi = static_cast<uint16_t>((u_units >> 16) & 0xFFFF);
  const uint16_t lo = static_cast<uint16_t>(u_units & 0xFFFF);

  if (is_ctag2f90d_0400()) {
    // Verified on real CTAG2F90-D: 06H single-register writes to 0x0102/0x0103 are clean & reliable.
    if (const auto r = bus_->write_single_register(cfg_.slave_id, cfg_.reg_target_pos, hi); !r.ok) {
      return DriverResult::failure("Gripper write target pos hi failed: " + r.detail);
    }
    if (const auto r = bus_->write_single_register(
          cfg_.slave_id, static_cast<uint16_t>(cfg_.reg_target_pos + 1), lo); !r.ok)
    {
      return DriverResult::failure("Gripper write target pos lo failed: " + r.detail);
    }
    return DriverResult::success();
  }

  if (const auto r = bus_->write_multiple_registers(cfg_.slave_id, cfg_.reg_target_pos, {hi, lo});
      !r.ok)
  {
    return DriverResult::failure("Gripper write target position failed: " + r.detail);
  }
  return DriverResult::success();
}

bool ChangingTekGripperDriver::is_motion_settled(
  bool is_grasp_mode,
  bool & saw_motion,
  double & stable_ref_mm,
  std::chrono::steady_clock::time_point & stable_since) const
{
  if (!is_ctag2f90d_0400()) {
    return state_.ready || state_.torque_reached || state_.pos_reached;
  }

  const auto now = std::chrono::steady_clock::now();
  const int settle_ms = std::max(100, cfg_.settle_window_ms);
  const double tol_mm = std::max(0.05, cfg_.settle_pos_tol_mm);
  const double near_tol_mm = std::max(0.8, tol_mm);

  if (!std::isfinite(state_.position_mm)) {
    return false;
  }

  if (!state_.ready || state_.status_word == 0x0000 ||
      (std::isfinite(pre_cmd_pos_mm_) && std::abs(state_.position_mm - pre_cmd_pos_mm_) > tol_mm))
  {
    saw_motion = true;
  }

  if (!std::isfinite(stable_ref_mm) || std::abs(state_.position_mm - stable_ref_mm) > tol_mm) {
    stable_ref_mm = state_.position_mm;
    stable_since = now;
  }

  const auto stable_elapsed_ms =
    std::chrono::duration_cast<std::chrono::milliseconds>(now - stable_since).count();
  const bool settled_by_pos = stable_elapsed_ms >= settle_ms;
  const bool settled_by_status = state_.pos_reached || state_.torque_reached;
  const bool near_target = std::abs(state_.position_mm - last_target_mm_) <= near_tol_mm;
  const bool started_at_target =
    std::isfinite(pre_cmd_pos_mm_) && std::abs(pre_cmd_pos_mm_ - last_target_mm_) <= near_tol_mm;
  const bool at_open =
    std::abs(state_.position_mm - cfg_.open_position_mm) <= std::max(0.5, cfg_.empty_close_margin_mm);

  if (is_grasp_mode) {
    // Reject stale pre-move 0x15 settled flags at open position with no motion or torque.
    if (state_.torque_reached && settled_by_pos && (saw_motion || !at_open)) {
      return true;
    }
    if (near_target && settled_by_pos && (saw_motion || started_at_target)) {
      return true;
    }
    return false;
  }

  // General position mode: accept either arrival near target or post-motion settle.
  if (near_target && (settled_by_status || settled_by_pos) && (saw_motion || started_at_target)) {
    return true;
  }
  if (saw_motion && state_.torque_reached && settled_by_pos) {
    return true;
  }
  return false;
}

DriverResult ChangingTekGripperDriver::wait_until_settled(bool is_grasp_mode)
{
  const auto deadline =
    std::chrono::steady_clock::now() + std::chrono::milliseconds(cfg_.move_timeout_ms);

  if (!is_ctag2f90d_0400()) {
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
          state_.grasped ? "Gripper grasped object (torque reached)"
                         : "Gripper reached target position");
      }
      if (std::chrono::steady_clock::now() >= deadline) {
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(30));
    }
    return DriverResult::failure("Gripper move timed out waiting for completion");
  }

  // Give CTAG2F90-D time to start motion and clear previous 0x0401 settled flags.
  std::this_thread::sleep_for(std::chrono::milliseconds(120));
  double stable_ref_mm = kNaN;
  auto stable_since = std::chrono::steady_clock::now();
  bool saw_motion = false;

  while (true) {
    const auto st = poll_status();
    if (!st.ok) {
      return st;
    }
    if (state_.alarm_code != 0) {
      return DriverResult::failure(
        "Gripper alarm bitmask=0x" + std::to_string(state_.alarm_code));
    }
    if (is_motion_settled(is_grasp_mode, saw_motion, stable_ref_mm, stable_since)) {
      return DriverResult::success("Gripper motion settled");
    }
    if (std::chrono::steady_clock::now() >= deadline) {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  return DriverResult::failure("Gripper move timed out waiting for completion");
}

DriverResult ChangingTekGripperDriver::evaluate_grasp_result(
  int force_pct, double target_close_mm, double empty_margin_mm)
{
  const double close_mm = std::clamp(
    target_close_mm >= 0.0 ? target_close_mm : cfg_.close_position_mm, 0.0, cfg_.max_stroke_mm);
  const double margin_mm =
    empty_margin_mm >= 0.0 ? empty_margin_mm : cfg_.empty_close_margin_mm;
  const int frc = std::clamp(force_pct > 0 ? force_pct : cfg_.default_force_pct, 1, 100);

  if (state_.alarm_code != 0) {
    state_.grasped = false;
    state_.empty_grasp = false;
    state_.state_name = "ALARM";
    return DriverResult::failure(
      "Gripper alarm during grasp: 0x" + std::to_string(state_.alarm_code));
  }

  const double dist_to_empty = std::abs(state_.position_mm - close_mm);
  if (!std::isfinite(state_.position_mm) || dist_to_empty <= margin_mm) {
    state_.grasped = false;
    state_.empty_grasp = true;
    state_.state_name = "EMPTY_GRASP";
    return DriverResult::failure(
      "EMPTY_GRASP: gripper closed empty at " + std::to_string(state_.position_mm) +
      " mm (no object detected)");
  }

  const double dist_to_open = std::abs(state_.position_mm - cfg_.open_position_mm);
  const bool at_open = dist_to_open <= margin_mm;
  if (at_open && !state_.torque_reached) {
    state_.grasped = false;
    state_.empty_grasp = false;
    state_.state_name = "OPEN";
    return DriverResult::failure(
      "GRASP_FAILED: gripper stayed at open position " + std::to_string(state_.position_mm) +
      " mm without torque");
  }

  if (!state_.torque_reached) {
    state_.grasped = false;
    state_.empty_grasp = true;
    state_.state_name = "EMPTY_GRASP";
    return DriverResult::failure("EMPTY_GRASP: torque not reached during grasp");
  }

  state_.grasped = true;
  state_.empty_grasp = false;
  state_.state_name = "GRASPED";
  return DriverResult::success(
    "GRASPED: object held at " + std::to_string(state_.position_mm) +
    " mm with force=" + std::to_string(frc) + "%");
}

DriverResult ChangingTekGripperDriver::move_to(
  double target_mm, int speed_pct, int force_pct, bool wait_done)
{
  const double clamped_mm = std::clamp(target_mm, 0.0, cfg_.max_stroke_mm);
  pre_cmd_pos_mm_ = state_.position_mm;
  last_cmd_was_grasp_ = false;
  last_target_mm_ = clamped_mm;
  state_.grasped = false;
  state_.empty_grasp = false;

  if (const auto r = write_target_position(clamped_mm); !r.ok) {
    return r;
  }
  if (const auto r = set_motion_profile(speed_pct, force_pct); !r.ok) {
    return r;
  }
  if (const auto r = bus_->write_single_register(cfg_.slave_id, cfg_.reg_trigger, 1); !r.ok) {
    return DriverResult::failure("Gripper trigger move failed: " + r.detail);
  }
  if (!wait_done) {
    return poll_status();
  }
  const auto res = wait_until_settled(false);
  if (!res.ok) {
    return res;
  }
  return DriverResult::success(
    state_.grasped ? "Gripper grasped object (torque reached)" : "Gripper reached target position");
}

DriverResult ChangingTekGripperDriver::open(int speed_pct, int force_pct, bool wait_done)
{
  const auto res = move_to(cfg_.open_position_mm, speed_pct, force_pct, wait_done);
  if (res.ok) {
    state_.grasped = false;
    state_.empty_grasp = false;
  }
  return res;
}

DriverResult ChangingTekGripperDriver::close(int speed_pct, int force_pct, bool wait_done)
{
  return move_to(cfg_.close_position_mm, speed_pct, force_pct, wait_done);
}

DriverResult ChangingTekGripperDriver::grasp_with_force(
  int force_pct, int speed_pct, double target_close_mm, double empty_margin_mm, bool wait_done)
{
  const double close_mm = std::clamp(
    target_close_mm >= 0.0 ? target_close_mm : cfg_.close_position_mm, 0.0, cfg_.max_stroke_mm);
  const int frc = std::clamp(force_pct > 0 ? force_pct : cfg_.default_force_pct, 1, 100);
  const int spd = std::clamp(speed_pct > 0 ? speed_pct : cfg_.default_speed_pct, 1, 100);

  pre_cmd_pos_mm_ = state_.position_mm;
  last_cmd_was_grasp_ = true;
  last_target_mm_ = close_mm;
  state_.grasped = false;
  state_.empty_grasp = false;

  if (const auto r = write_target_position(close_mm); !r.ok) {
    return r;
  }
  if (const auto r = set_motion_profile(spd, frc); !r.ok) {
    return r;
  }
  if (const auto r = bus_->write_single_register(cfg_.slave_id, cfg_.reg_trigger, 1); !r.ok) {
    return DriverResult::failure("Gripper trigger grasp failed: " + r.detail);
  }
  if (!wait_done) {
    return poll_status();
  }

  const auto wait_res = wait_until_settled(true);
  if (!wait_res.ok) {
    state_.grasped = false;
    return wait_res;
  }

  return evaluate_grasp_result(frc, target_close_mm, empty_margin_mm);
}

DriverResult ChangingTekGripperDriver::poll_status()
{
  if (is_ctag2f90d_0400()) {
    return poll_status_0400();
  }
  return poll_status_v1_0600();
}

DriverResult ChangingTekGripperDriver::poll_status_0400()
{
  uint16_t en_reg = 0;
  const auto r_en = bus_->read_holding_register(cfg_.slave_id, cfg_.reg_enable, en_reg);
  if (!r_en.ok) {
    mark_offline();
    return DriverResult::failure("Gripper read enable state failed: " + r_en.detail);
  }

  uint16_t status_word = 0;
  uint16_t flag_word = 0;
  const uint16_t b0_min = std::min(cfg_.reg_status_word, cfg_.reg_flag_word);
  const uint16_t b0_max = std::max(cfg_.reg_status_word, cfg_.reg_flag_word);
  const uint16_t b0_span = static_cast<uint16_t>(b0_max - b0_min + 1);
  if (b0_span <= 12) {
    std::vector<uint16_t> b0;
    const auto r0 = bus_->read_holding_registers(cfg_.slave_id, b0_min, b0_span, b0);
    if (!r0.ok || b0.size() < b0_span) {
      mark_offline();
      return DriverResult::failure("Gripper read 0x0400 status block failed: " + r0.detail);
    }
    status_word = b0[cfg_.reg_status_word - b0_min];
    flag_word = b0[cfg_.reg_flag_word - b0_min];
  } else {
    if (!bus_->read_holding_register(cfg_.slave_id, cfg_.reg_status_word, status_word).ok ||
        !bus_->read_holding_register(cfg_.slave_id, cfg_.reg_flag_word, flag_word).ok)
    {
      mark_offline();
      return DriverResult::failure("Gripper read status/flag registers failed");
    }
  }

  uint16_t pos_hi = 0;
  uint16_t pos_lo = 0;
  uint16_t cur_mag = 0;
  const uint16_t b1_min = std::min(cfg_.reg_real_pos_0400, cfg_.reg_current_0400);
  const uint16_t b1_max = std::max(
    static_cast<uint16_t>(cfg_.reg_real_pos_0400 + 1),
    static_cast<uint16_t>(cfg_.reg_current_0400 + 1));
  const uint16_t b1_span = static_cast<uint16_t>(b1_max - b1_min + 1);
  if (b1_span <= 12) {
    std::vector<uint16_t> b1;
    const auto r1 = bus_->read_holding_registers(cfg_.slave_id, b1_min, b1_span, b1);
    if (!r1.ok || b1.size() < b1_span) {
      mark_offline();
      return DriverResult::failure("Gripper read 0x0414 telemetry block failed: " + r1.detail);
    }
    pos_hi = b1[cfg_.reg_real_pos_0400 - b1_min];
    pos_lo = b1[cfg_.reg_real_pos_0400 + 1 - b1_min];
    cur_mag = b1[cfg_.reg_current_0400 + 1 - b1_min];
  } else {
    std::vector<uint16_t> pos_pair;
    std::vector<uint16_t> cur_pair;
    if (!bus_->read_holding_registers(cfg_.slave_id, cfg_.reg_real_pos_0400, 2, pos_pair).ok ||
        pos_pair.size() < 2 ||
        !bus_->read_holding_registers(cfg_.slave_id, cfg_.reg_current_0400, 2, cur_pair).ok ||
        cur_pair.size() < 2)
    {
      mark_offline();
      return DriverResult::failure("Gripper read pos/current registers failed");
    }
    pos_hi = pos_pair[0];
    pos_lo = pos_pair[1];
    cur_mag = cur_pair[1];
  }

  const uint32_t u_pos = (static_cast<uint32_t>(pos_hi) << 16) | static_cast<uint32_t>(pos_lo);
  const int32_t s_pos = static_cast<int32_t>(u_pos);
  const double pos_mm = static_cast<double>(s_pos) / cfg_.pos_units_per_mm;

  state_.online = true;
  state_.enabled = (en_reg != 0);
  state_.status_word = status_word;
  state_.flag_word = flag_word;
  state_.position_mm = pos_mm;
  state_.current_raw = cur_mag;
  state_.alarm_code = 0;

  // Verified on real CTAG2F90-D via 8 Hz trace:
  //   0x0401 == 0x00 -> actively moving
  //   0x0401 == 0x15 -> settled / in-position idle (bits 0, 2, 4)
  //   0x0401 == 0x18 / 0x1D -> torque/force holding active (bit 3 = 0x08; valid even when bit 0 is 0)
  state_.torque_reached = (status_word & 0x0008) != 0;
  state_.ready = ((status_word & 0x0001) != 0) || state_.torque_reached;
  state_.pos_reached = (status_word & 0x0005) == 0x0005;

  const double dist_to_empty = std::abs(pos_mm - cfg_.close_position_mm);
  const double dist_to_open = std::abs(pos_mm - cfg_.open_position_mm);
  const bool at_empty = dist_to_empty <= cfg_.empty_close_margin_mm;
  const bool at_open = dist_to_open <= cfg_.empty_close_margin_mm;

  if (!state_.torque_reached || at_open || at_empty) {
    state_.grasped = false;
    if (at_open) {
      state_.empty_grasp = false;
    } else if (at_empty && last_cmd_was_grasp_ && state_.ready) {
      state_.empty_grasp = true;
    }
  } else {
    state_.grasped = true;
    state_.empty_grasp = false;
  }

  if (state_.alarm_code != 0) {
    state_.state_name = "ALARM";
  } else if (!state_.enabled) {
    state_.state_name = "DISABLED";
  } else if (state_.empty_grasp) {
    state_.state_name = "EMPTY_GRASP";
  } else if (state_.grasped) {
    state_.state_name = "GRASPED";
  } else if (status_word == 0x0000) {
    state_.state_name = "MOVING";
  } else if (at_open && state_.ready) {
    state_.state_name = "OPEN";
  } else if (state_.ready) {
    state_.state_name = "READY";
  } else {
    state_.state_name = "MOVING";
  }

  return DriverResult::success();
}

DriverResult ChangingTekGripperDriver::poll_status_v1_0600()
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
  } else if (state_.empty_grasp) {
    state_.state_name = "EMPTY_GRASP";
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
  state_.fault_code = 0;
  state_.elapsed_s = 0.0;
  state_.target_duration_s = 0.0;
  state_.state_name = "OFFLINE";
  has_run_start_ = false;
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
  has_run_start_ = true;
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
  has_run_start_ = false;
  return poll_status();
}

bool ScrewdriverRelayDriver::check_watchdog(std::string * out_msg)
{
  if (!state_.running) {
    return false;
  }
  if (!has_run_start_) {
    run_start_ = std::chrono::steady_clock::now();
    has_run_start_ = true;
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

  const bool was_running = state_.running;
  const bool fwd_on = (fwd_bit[0] != 0);
  state_.online = true;
  state_.link_ok = true;
  state_.running = fwd_on || rev_on;
  state_.relay_on = fwd_on || rev_on;
  state_.reverse = rev_on && !fwd_on;
  if (state_.running) {
    if (!was_running || !has_run_start_) {
      run_start_ = std::chrono::steady_clock::now();
      has_run_start_ = true;
    }
    state_.elapsed_s =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - run_start_).count();
    state_.state_name = state_.reverse ? "RUNNING_REV" : "RUNNING_FWD";
  } else {
    has_run_start_ = false;
    state_.elapsed_s = 0.0;
    state_.state_name = "STOPPED";
  }

  return DriverResult::success();
}

}  // namespace rm_tool_manager
