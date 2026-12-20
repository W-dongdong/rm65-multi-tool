#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <memory>
#include <thread>
#include <vector>

#include "rm_tool_manager/mock_modbus_transport.hpp"
#include "rm_tool_manager/modbus_rtu_bus.hpp"
#include "rm_tool_manager/tool_config.hpp"
#include "rm_tool_manager/tool_drivers.hpp"

using namespace rm_tool_manager;

namespace
{

class RawGripperStubTransport : public IModbusTransport
{
public:
  std::string backend_name() const override { return "stub_gripper"; }
  BusResult initialize_bus() override { return BusResult::success(); }
  BusResult read_coils(uint8_t, uint16_t, uint16_t, std::vector<uint8_t> &, int) override
  {
    return BusResult::failure(BusError::TIMEOUT, "unused");
  }
  BusResult read_discrete_inputs(uint8_t, uint16_t, uint16_t, std::vector<uint8_t> &, int) override
  {
    return BusResult::failure(BusError::TIMEOUT, "unused");
  }
  BusResult read_holding_registers(
    uint8_t, uint16_t addr, uint16_t count, std::vector<uint16_t> & out_regs, int) override
  {
    out_regs.clear();
    for (uint16_t i = 0; i < count; ++i) {
      const uint16_t a = static_cast<uint16_t>(addr + i);
      if (a == 0x0100) {
        out_regs.push_back(1);
      } else if (a == 0x0401) {
        out_regs.push_back(status_word);
      } else if (a == 0x0403) {
        out_regs.push_back(0);
      } else if (a == 0x0418) {
        const uint32_t u = static_cast<uint32_t>(pos_units);
        out_regs.push_back(static_cast<uint16_t>((u >> 16) & 0xFFFF));
      } else if (a == 0x0419) {
        const uint32_t u = static_cast<uint32_t>(pos_units);
        out_regs.push_back(static_cast<uint16_t>(u & 0xFFFF));
      } else if (a == 0x041B) {
        out_regs.push_back(current_raw);
      } else {
        out_regs.push_back(0);
      }
    }
    return BusResult::success();
  }
  BusResult read_input_registers(uint8_t, uint16_t, uint16_t, std::vector<uint16_t> &, int) override
  {
    return BusResult::failure(BusError::TIMEOUT, "unused");
  }
  BusResult write_single_coil(uint8_t, uint16_t, bool, int) override
  {
    return BusResult::success();
  }
  BusResult write_single_register(uint8_t, uint16_t, uint16_t, int) override
  {
    return BusResult::success();
  }
  BusResult write_multiple_registers(uint8_t, uint16_t, const std::vector<uint16_t> &, int) override
  {
    return BusResult::success();
  }

  uint16_t status_word{0x0015};
  int32_t pos_units{0};
  uint16_t current_raw{10};
};

class SuctionParamCaptureTransport : public MockModbusTransport
{
public:
  explicit SuctionParamCaptureTransport(const ToolSystemConfig & cfg)
  : MockModbusTransport(cfg), suction_cfg_(cfg.suction)
  {
  }

  BusResult write_multiple_registers(
    uint8_t slave_id, uint16_t addr, const std::vector<uint16_t> & values, int timeout_ms) override
  {
    if (slave_id == suction_cfg_.slave_id && addr == suction_cfg_.reg_adv_param &&
        values.size() >= 2)
    {
      last_adv_reg1 = values[0];
      last_adv_reg2 = values[1];
    }
    return MockModbusTransport::write_multiple_registers(slave_id, addr, values, timeout_ms);
  }

  uint16_t last_adv_reg1{0};
  uint16_t last_adv_reg2{0};

private:
  SuctionConfig suction_cfg_;
};

}  // namespace

TEST(ToolDriversSafetyTest, QuickLinkV10AndV11DetectionAndPartialLock)
{
  auto cfg = ToolSystemConfig::defaults();
  cfg.quicklink.lock_verify_timeout_ms = 120;
  cfg.quicklink.power_verify_timeout_ms = 120;

  auto mock = std::make_shared<MockModbusTransport>(cfg);
  auto bus = std::make_shared<ModbusRtuBus>(mock, 1, 100, 1);
  ASSERT_TRUE(bus->initialize().ok);

  // 1) Test V1.0 firmware
  mock->set_quicklink_firmware_v1_1(false);
  QuickLinkL2Driver ql_v10(bus, cfg.quicklink);
  ASSERT_TRUE(ql_v10.probe_firmware().ok);
  EXPECT_EQ(ql_v10.state().firmware_version, "V1.0");
  EXPECT_FALSE(ql_v10.state().is_v1_1);
  ASSERT_TRUE(ql_v10.lock().ok);
  EXPECT_TRUE(ql_v10.state().locked);
  EXPECT_TRUE(ql_v10.state().power_on);
  ASSERT_TRUE(ql_v10.set_power(false).ok);
  ASSERT_TRUE(ql_v10.unlock().ok);
  EXPECT_FALSE(ql_v10.state().locked);

  // 2) Test V1.1 partial-lock rejection (0x0005 == 2 != 1)
  mock->set_quicklink_firmware_v1_1(true);
  mock->set_quicklink_partial_lock_v1_1(true);
  QuickLinkL2Driver ql_v11(bus, cfg.quicklink);
  ASSERT_TRUE(ql_v11.probe_firmware().ok);
  EXPECT_EQ(ql_v11.state().firmware_version, "V1.1");
  EXPECT_TRUE(ql_v11.state().is_v1_1);
  const auto partial_res = ql_v11.lock();
  EXPECT_FALSE(partial_res.ok);
  EXPECT_NE(partial_res.message.find("incomplete"), std::string::npos);

  // Clear partial-lock fault -> full dual-sensor lock succeeds
  mock->set_quicklink_partial_lock_v1_1(false);
  ASSERT_TRUE(ql_v11.lock().ok);
  EXPECT_TRUE(ql_v11.state().locked);
  EXPECT_EQ(ql_v11.state().lock_detail, 1u);
}

TEST(ToolDriversSafetyTest, QuickLinkAntiHotPlugRejectsUnlockWhilePowered)
{
  auto cfg = ToolSystemConfig::defaults();
  cfg.quicklink.power_verify_timeout_ms = 120;
  auto mock = std::make_shared<MockModbusTransport>(cfg);
  auto bus = std::make_shared<ModbusRtuBus>(mock, 1, 100, 1);

  QuickLinkL2Driver ql(bus, cfg.quicklink);
  ASSERT_TRUE(ql.lock().ok);
  EXPECT_TRUE(ql.state().power_on);

  // Attempting to unlock without powering off first MUST fail
  const auto hot_res = ql.unlock();
  EXPECT_FALSE(hot_res.ok);
  EXPECT_NE(hot_res.message.find("Anti-hot-plug"), std::string::npos);
  ASSERT_TRUE(ql.poll_status().ok);
  EXPECT_TRUE(ql.state().locked);

  // Stuck-power fault: even set_power(false) fails readback -> unlock refuses
  mock->set_quicklink_stuck_power_on(true);
  EXPECT_FALSE(ql.set_power(false).ok);
  EXPECT_FALSE(ql.unlock().ok);

  mock->set_quicklink_stuck_power_on(false);
  ASSERT_TRUE(ql.set_power(false).ok);
  ASSERT_TRUE(ql.unlock().ok);
}

TEST(ToolDriversSafetyTest, JodellSuctionProtocolAndCommTimeout)
{
  auto cfg = ToolSystemConfig::defaults();
  auto mock = std::make_shared<MockModbusTransport>(cfg);
  mock->set_physical_mounted_tool(PhysicalTool::SUCTION_EVS01);
  auto bus = std::make_shared<ModbusRtuBus>(mock, 1, 100, 1);

  QuickLinkL2Driver ql(bus, cfg.quicklink);
  JodellEvs01Driver suction(bus, cfg.suction);

  // Before locking QuickLink, suction is disconnected (timeout)
  EXPECT_FALSE(suction.poll_status().ok);
  EXPECT_TRUE(std::isnan(suction.state().vacuum_kpa));

  ASSERT_TRUE(ql.lock().ok);
  EXPECT_FALSE(mock->is_suction_activated());

  ASSERT_TRUE(suction.initialize_after_power_on().ok);
  EXPECT_TRUE(mock->is_suction_activated());

  // Suck with workpiece present at 60% -> -60 kPa (gPO = 40)
  mock->set_suction_workpiece_present(true);
  ASSERT_TRUE(suction.suck(60, 30, 30).ok);
  EXPECT_TRUE(suction.state().attached);
  EXPECT_DOUBLE_EQ(suction.state().vacuum_kpa, -60.0);

  // Workpiece drop -> -5 kPa (gPO = 95), g_obj == 3
  mock->set_suction_workpiece_present(false);
  ASSERT_TRUE(suction.poll_status().ok);
  EXPECT_FALSE(suction.state().attached);
  EXPECT_DOUBLE_EQ(suction.state().vacuum_kpa, -5.0);
  EXPECT_EQ(suction.state().g_obj, 3u);

  // Release -> positive blow-off +5 kPa
  ASSERT_TRUE(suction.release().ok);
  EXPECT_DOUBLE_EQ(suction.state().vacuum_kpa, 5.0);
  EXPECT_EQ(suction.state().state_name, "RELEASING");

  // Power cycle clears rACT=1
  ASSERT_TRUE(ql.set_power(false).ok);
  ASSERT_TRUE(ql.set_power(true).ok);
  EXPECT_FALSE(mock->is_suction_activated());

  // Test 1s commOverTim fault when silence exceeds 1000 ms
  ASSERT_TRUE(suction.initialize_after_power_on().ok);
  std::this_thread::sleep_for(std::chrono::milliseconds(1050));
  ASSERT_TRUE(suction.poll_status().ok);
  EXPECT_NE((suction.state().fault_code & (1 << 2)), 0);

  // clear_fault clears latched fault and re-enables
  ASSERT_TRUE(suction.clear_fault().ok);
  EXPECT_TRUE(suction.state().activated);
  EXPECT_EQ(suction.state().fault_code, 0);

  // wait_done=true returns ok when workpiece present
  mock->set_suction_workpiece_present(true);
  ASSERT_TRUE(suction.suck(55, 25, 10, true).ok);
  EXPECT_TRUE(suction.state().attached);

  // wait_done=true fails when no workpiece present
  mock->set_suction_workpiece_present(false);
  EXPECT_FALSE(suction.suck(55, 25, 1, true).ok);
}

TEST(ToolDriversSafetyTest, Evs01VolWarningNonFatalAndZeroMinVacuum)
{
  auto cfg = ToolSystemConfig::defaults();
  auto cap = std::make_shared<SuctionParamCaptureTransport>(cfg);
  cap->set_physical_mounted_tool(PhysicalTool::SUCTION_EVS01);
  auto bus = std::make_shared<ModbusRtuBus>(cap, 1, 100, 1);

  QuickLinkL2Driver ql(bus, cfg.quicklink);
  JodellEvs01Driver suction(bus, cfg.suction);

  ASSERT_TRUE(ql.lock().ok);
  ASSERT_TRUE(suction.initialize_after_power_on().ok);

  // bit6 (0x0040) = volWarning is non-fatal and must NOT trigger FAULT or block suck(wait_done=true).
  cap->set_suction_fault_bits(0x0040);
  ASSERT_TRUE(suction.poll_status().ok);
  EXPECT_EQ(suction.state().fault_code, 0x0040);
  EXPECT_FALSE(suction.state().has_fatal_fault());
  EXPECT_NE(suction.state().state_name, "FAULT");

  cap->set_suction_workpiece_present(true);
  // min_vacuum_pct == 0 must be encoded as minVal = 100 (0x64), NOT default 30% (70 = 0x46).
  ASSERT_TRUE(suction.suck(60, 0, 10, true).ok);
  EXPECT_EQ(static_cast<uint8_t>((cap->last_adv_reg2 >> 8) & 0xFF), 100u);
  EXPECT_TRUE(suction.state().attached);

  // release() while DISABLED must not overwrite state_name with RELEASING.
  cap->set_suction_fault_bits(0x0004);  // fatal fault
  ASSERT_TRUE(suction.release().ok);
  EXPECT_EQ(suction.state().state_name, "FAULT");
}

namespace
{

class ColdBootEvs01Transport : public MockModbusTransport
{
public:
  explicit ColdBootEvs01Transport(const ToolSystemConfig & cfg)
  : MockModbusTransport(cfg), suction_cfg_(cfg.suction)
  {
  }

  BusResult write_multiple_registers(
    uint8_t slave_id, uint16_t addr, const std::vector<uint16_t> & values, int timeout_ms) override
  {
    if (slave_id == suction_cfg_.slave_id && addr == suction_cfg_.reg_ctrl && !values.empty()) {
      ctrl_writes.push_back(values);
      if (require_fc16_two_regs && values.size() < 2) {
        // Ignore single-register (FC06 on Gen-3 rm_driver) writes to force FC16 fallback.
        return BusResult::success();
      }
      if (values[0] == 0x0000) {
        saw_reset_zero = true;
      } else if (values[0] == 0x0001 && require_fc16_two_regs && values.size() >= 2) {
        fc16_enabled = true;
      }
    }
    return MockModbusTransport::write_multiple_registers(slave_id, addr, values, timeout_ms);
  }

  BusResult read_input_registers(
    uint8_t slave_id, uint16_t addr, uint16_t count, std::vector<uint16_t> & out_regs,
    int timeout_ms) override
  {
    const auto res = MockModbusTransport::read_input_registers(slave_id, addr, count, out_regs, timeout_ms);
    if (!res.ok || slave_id != suction_cfg_.slave_id || addr > suction_cfg_.reg_status ||
        addr + count <= suction_cfg_.reg_status)
    {
      return res;
    }
    if (require_fc16_two_regs && !fc16_enabled) {
      out_regs[suction_cfg_.reg_status - addr] &= ~static_cast<uint16_t>(0x0001);
      return res;
    }
    if (hide_gact_polls_remaining > 0) {
      --hide_gact_polls_remaining;
      out_regs[suction_cfg_.reg_status - addr] &= ~static_cast<uint16_t>(0x0001);
    }
    return res;
  }

  std::vector<std::vector<uint16_t>> ctrl_writes;
  bool saw_reset_zero{false};
  bool require_fc16_two_regs{false};
  bool fc16_enabled{false};
  int hide_gact_polls_remaining{0};

private:
  SuctionConfig suction_cfg_;
};

}  // namespace

TEST(ToolDriversSafetyTest, Evs01ColdBootRisingEdgeSettleAndFc16Fallback)
{
  auto cfg = ToolSystemConfig::defaults();

  // Case A: Latched commOverTim fault + 3-poll settle delay after rACT=0 -> rACT=1 rising edge.
  {
    auto tr = std::make_shared<ColdBootEvs01Transport>(cfg);
    tr->set_physical_mounted_tool(PhysicalTool::SUCTION_EVS01);
    tr->set_suction_fault_bits(0x0004);
    tr->hide_gact_polls_remaining = 3;
    auto bus = std::make_shared<ModbusRtuBus>(tr, 1, 100, 1);
    QuickLinkL2Driver ql(bus, cfg.quicklink);
    JodellEvs01Driver suction(bus, cfg.suction);

    ASSERT_TRUE(ql.lock().ok);
    const auto res = suction.initialize_after_power_on();
    EXPECT_TRUE(res.ok) << res.message;
    EXPECT_TRUE(tr->saw_reset_zero);
    ASSERT_GE(tr->ctrl_writes.size(), 2u);
    EXPECT_EQ(tr->ctrl_writes[0][0], 0x0000);
    EXPECT_EQ(tr->ctrl_writes[1][0], 0x0001);
    EXPECT_TRUE(suction.state().activated);
    EXPECT_EQ(suction.state().fault_code, 0);
  }

  // Case B: Single-register (FC06) enable ignored -> falls back to 2-register FC16 and succeeds.
  {
    auto tr = std::make_shared<ColdBootEvs01Transport>(cfg);
    tr->set_physical_mounted_tool(PhysicalTool::SUCTION_EVS01);
    tr->require_fc16_two_regs = true;
    auto bus = std::make_shared<ModbusRtuBus>(tr, 1, 100, 1);
    QuickLinkL2Driver ql(bus, cfg.quicklink);
    JodellEvs01Driver suction(bus, cfg.suction);

    ASSERT_TRUE(ql.lock().ok);
    const auto res = suction.initialize_after_power_on();
    EXPECT_TRUE(res.ok) << res.message;
    EXPECT_TRUE(tr->fc16_enabled);
    EXPECT_TRUE(suction.state().activated);
  }
}

TEST(ToolDriversSafetyTest, ChangingTekGripper32BitAndGrasp)
{
  auto cfg = ToolSystemConfig::defaults();
  cfg.gripper.feedback_mode = "v1_0600";
  cfg.gripper.open_position_mm = 90.0;
  cfg.gripper.close_position_mm = 0.0;
  auto mock = std::make_shared<MockModbusTransport>(cfg);
  mock->set_physical_mounted_tool(PhysicalTool::GRIPPER_90D);
  auto bus = std::make_shared<ModbusRtuBus>(mock, 1, 100, 1);

  QuickLinkL2Driver ql(bus, cfg.quicklink);
  ChangingTekGripperDriver gripper(bus, cfg.gripper);

  ASSERT_TRUE(ql.lock().ok);
  ASSERT_TRUE(gripper.enable(true).ok);
  EXPECT_TRUE(mock->is_gripper_enabled());

  mock->set_gripper_object_width_mm(35.0);
  ASSERT_TRUE(gripper.open(80, 60, true).ok);
  EXPECT_NEAR(gripper.state().position_mm, 90.0, 0.05);
  EXPECT_FALSE(gripper.state().grasped);
  EXPECT_TRUE(gripper.state().pos_reached);

  ASSERT_TRUE(gripper.close(50, 70, true).ok);
  EXPECT_NEAR(gripper.state().position_mm, 35.0, 0.05);
  EXPECT_TRUE(gripper.state().grasped);
  EXPECT_TRUE(gripper.state().torque_reached);

  // Drop alarm bit 0x20 clears grasped
  mock->set_gripper_alarm_bits(0x20);
  ASSERT_TRUE(gripper.poll_status().ok);
  EXPECT_FALSE(gripper.state().grasped);
  EXPECT_EQ(gripper.state().alarm_code, 0x20);
}

TEST(ToolDriversSafetyTest, Ctag2f90d0400ForceGraspEmptyAndCalibration)
{
  auto cfg = ToolSystemConfig::defaults();
  cfg.gripper.power_on_calibration_ms = 800;
  cfg.gripper.settle_window_ms = 120;
  cfg.gripper.move_timeout_ms = 1500;

  auto mock = std::make_shared<MockModbusTransport>(cfg);
  mock->set_physical_mounted_tool(PhysicalTool::GRIPPER_90D);
  auto bus = std::make_shared<ModbusRtuBus>(mock, 1, 100, 1);

  QuickLinkL2Driver ql(bus, cfg.quicklink);
  ChangingTekGripperDriver gripper(bus, cfg.gripper);

  ASSERT_TRUE(ql.lock().ok);

  // Power-on calibration retry tolerance: first 2 polls timeout, then succeeds.
  mock->inject_next_bus_error(BusError::TIMEOUT, 2);
  ASSERT_TRUE(gripper.initialize_after_power_on().ok);
  EXPECT_TRUE(mock->is_gripper_enabled());

  // Move open to 0.0 mm
  ASSERT_TRUE(gripper.open(40, 40, true).ok);
  EXPECT_NEAR(gripper.state().position_mm, 0.0, 0.1);
  EXPECT_FALSE(gripper.state().grasped);
  EXPECT_FALSE(gripper.state().empty_grasp);

  // Force grasp with object (25mm wide -> stops at 65.0 mm)
  mock->set_gripper_object_width_mm(25.0);
  const auto g_ok = gripper.grasp_with_force(35, 30, -1.0, -1.0, true);
  ASSERT_TRUE(g_ok.ok) << g_ok.message;
  EXPECT_TRUE(gripper.state().grasped);
  EXPECT_FALSE(gripper.state().empty_grasp);
  EXPECT_EQ(gripper.state().state_name, "GRASPED");
  EXPECT_NEAR(gripper.state().position_mm, 65.0, 0.2);

  // Reopen, remove object -> force grasp closes empty at 90.0 mm -> EMPTY_GRASP failure
  ASSERT_TRUE(gripper.open(40, 40, true).ok);
  mock->set_gripper_object_width_mm(-1.0);
  const auto g_empty = gripper.grasp_with_force(35, 30, -1.0, -1.0, true);
  EXPECT_FALSE(g_empty.ok);
  EXPECT_FALSE(gripper.state().grasped);
  EXPECT_TRUE(gripper.state().empty_grasp);
  EXPECT_EQ(gripper.state().state_name, "EMPTY_GRASP");
  EXPECT_NEAR(gripper.state().position_mm, 90.0, 0.2);

  // Alarm reset helper still works cleanly
  ASSERT_TRUE(gripper.clear_alarm().ok);
}

TEST(ToolDriversSafetyTest, Ctag2f90d0400TorqueHold0x18AndNoFalsePositiveAtOpen)
{
  auto cfg = ToolSystemConfig::defaults();
  cfg.gripper.settle_window_ms = 100;
  cfg.gripper.move_timeout_ms = 350;

  auto stub = std::make_shared<RawGripperStubTransport>();
  auto bus = std::make_shared<ModbusRtuBus>(stub, 1, 100, 0);
  ChangingTekGripperDriver gripper(bus, cfg.gripper);

  // 0x18 has torque-hold bit3=1 and bit0=0; must be recognized as valid torque-hold settled state.
  stub->status_word = 0x0018;
  stub->pos_units = 6500;  // 65.0 mm
  ASSERT_TRUE(gripper.poll_status().ok);
  EXPECT_TRUE(gripper.state().torque_reached);
  EXPECT_TRUE(gripper.state().ready);
  EXPECT_TRUE(gripper.state().grasped);
  EXPECT_EQ(gripper.state().state_name, "GRASPED");

  // Stale 0x15 at 0.0 mm (open) must NOT produce false-positive GRASPED.
  stub->status_word = 0x0015;
  stub->pos_units = 0;  // 0.0 mm
  ASSERT_TRUE(gripper.poll_status().ok);
  EXPECT_FALSE(gripper.state().grasped);
  const auto g_stale = gripper.grasp_with_force(40, 40, -1.0, -1.0, true);
  EXPECT_FALSE(g_stale.ok);
  EXPECT_FALSE(gripper.state().grasped);

  const auto eval_open = gripper.evaluate_grasp_result(40, -1.0, -1.0);
  EXPECT_FALSE(eval_open.ok);
  EXPECT_FALSE(gripper.state().grasped);
}

TEST(ToolDriversSafetyTest, ScrewdriverWatchdogAutoStopAndMaxClamp)
{
  auto cfg = ToolSystemConfig::defaults();
  cfg.screwdriver.max_run_duration_s = 0.20;
  auto mock = std::make_shared<MockModbusTransport>(cfg);
  mock->set_physical_mounted_tool(PhysicalTool::SCREWDRIVER);
  auto bus = std::make_shared<ModbusRtuBus>(mock, 1, 100, 1);

  QuickLinkL2Driver ql(bus, cfg.quicklink);
  ScrewdriverRelayDriver sd(bus, cfg.screwdriver);

  ASSERT_TRUE(ql.lock().ok);
  // Request 5.0s -> clamped to max_run_duration_s (0.20s)
  ASSERT_TRUE(sd.start(5.0, false).ok);
  EXPECT_TRUE(sd.state().running);
  EXPECT_TRUE(mock->is_screwdriver_forward());
  EXPECT_LE(sd.state().target_duration_s, 0.20 + 1e-6);

  std::this_thread::sleep_for(std::chrono::milliseconds(230));
  std::string msg;
  EXPECT_TRUE(sd.check_watchdog(&msg));
  EXPECT_FALSE(sd.state().running);
  EXPECT_FALSE(mock->is_screwdriver_forward());
}
