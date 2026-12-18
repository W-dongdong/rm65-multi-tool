#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <memory>
#include <thread>

#include "rm_tool_manager/mock_modbus_transport.hpp"
#include "rm_tool_manager/modbus_rtu_bus.hpp"
#include "rm_tool_manager/tool_config.hpp"
#include "rm_tool_manager/tool_drivers.hpp"

using namespace rm_tool_manager;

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
}

TEST(ToolDriversSafetyTest, ChangingTekGripper32BitAndGrasp)
{
  auto cfg = ToolSystemConfig::defaults();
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
