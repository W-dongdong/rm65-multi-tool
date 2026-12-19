#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/u_int16.hpp>

#include "rm_ros_interfaces/msg/modbusreaddata.hpp"
#include "rm_ros_interfaces/msg/modbusrtureadparams.hpp"
#include "rm_ros_interfaces/msg/modbusrtuwriteparams.hpp"
#include "rm_ros_interfaces/msg/rs485params.hpp"
#include "rm_screw_interfaces/msg/tool_system_state.hpp"
#include "rm_screw_interfaces/srv/set_tool_profile.hpp"
#include "rm_screw_interfaces/srv/tool_control.hpp"

#include "rm_tool_manager/mock_modbus_transport.hpp"
#include "rm_tool_manager/rm_driver_modbus_transport.hpp"
#include "rm_tool_manager/tool_config.hpp"
#include "rm_tool_manager/tool_manager_node.hpp"

using namespace rm_tool_manager;
using namespace std::chrono_literals;

namespace
{

class MockRecorderSyncServer : public rclcpp::Node
{
public:
  MockRecorderSyncServer() : Node("robot_state_aggregator_mock")
  {
    srv_ = this->create_service<rm_screw_interfaces::srv::SetToolProfile>(
      "/robot_state_aggregator/set_tool_profile",
      [this](
        const std::shared_ptr<rm_screw_interfaces::srv::SetToolProfile::Request> req,
        std::shared_ptr<rm_screw_interfaces::srv::SetToolProfile::Response> resp)
      {
        std::lock_guard<std::mutex> lock(mu_);
        history_.push_back(req->tool_profile);
        resp->success = true;
        resp->gravity_comp_valid = true;
        resp->active_tool_profile = req->tool_profile;
        resp->message = "ok";
      });
  }

  std::vector<std::string> history() const
  {
    std::lock_guard<std::mutex> lock(mu_);
    return history_;
  }

private:
  mutable std::mutex mu_;
  std::vector<std::string> history_;
  rclcpp::Service<rm_screw_interfaces::srv::SetToolProfile>::SharedPtr srv_;
};

class MockOrchestratorParamNode : public rclcpp::Node
{
public:
  MockOrchestratorParamNode() : Node("trajectory_recorder_replayer_node")
  {
    this->declare_parameter<std::string>("tool_profile", "none");
    this->declare_parameter<std::vector<double>>("tcp_offset_xyz", {0.0, 0.0, 0.0});
  }
};

class MockRmDriverNode : public rclcpp::Node
{
public:
  MockRmDriverNode(
    std::shared_ptr<MockModbusTransport> backing,
    int controller_type = 4)
  : Node("rm_driver_mock"),
    backing_(std::move(backing)),
    controller_type_(controller_type)
  {
    const auto qos = rclcpp::ParametersQoS();

    pub_voltage_res_ = this->create_publisher<std_msgs::msg::Bool>(
      "rm_driver/set_tool_voltage_result", qos);
    pub_rs485_tool_res_ = this->create_publisher<std_msgs::msg::Bool>(
      "rm_driver/set_tool_rs485_mode_result", qos);
    pub_rs485_ctrl_res_ = this->create_publisher<std_msgs::msg::Bool>(
      "rm_driver/set_controller_rs485_mode_result", qos);
    pub_read_coils_res_ = this->create_publisher<rm_ros_interfaces::msg::Modbusreaddata>(
      "rm_driver/read_modbus_rtu_coils_result", qos);
    pub_write_coils_res_ = this->create_publisher<std_msgs::msg::Bool>(
      "rm_driver/write_modbus_rtu_coils_result", qos);
    pub_read_holding_res_ = this->create_publisher<rm_ros_interfaces::msg::Modbusreaddata>(
      "rm_driver/read_modbus_rtu_holding_registers_result", qos);
    pub_write_regs_res_ = this->create_publisher<std_msgs::msg::Bool>(
      "rm_driver/write_modbus_rtu_registers_result", qos);
    pub_read_input_res_ = this->create_publisher<rm_ros_interfaces::msg::Modbusreaddata>(
      "rm_driver/read_modbus_rtu_input_registers_result", qos);

    sub_voltage_cmd_ = this->create_subscription<std_msgs::msg::UInt16>(
      "rm_driver/set_tool_voltage_cmd", qos,
      [this](const std_msgs::msg::UInt16::SharedPtr msg) {
        voltage_cmds_.push_back(msg->data);
        std_msgs::msg::Bool out;
        out.data = (msg->data == 3);
        pub_voltage_res_->publish(out);
      });

    sub_rs485_tool_cmd_ = this->create_subscription<rm_ros_interfaces::msg::RS485params>(
      "rm_driver/set_tool_rs485_mode_cmd", qos,
      [this](const rm_ros_interfaces::msg::RS485params::SharedPtr msg) {
        rs485_mode_calls_++;
        std_msgs::msg::Bool out;
        out.data = (msg->mode == 1 && msg->baudrate == 115200);
        pub_rs485_tool_res_->publish(out);
      });

    sub_rs485_ctrl_cmd_ = this->create_subscription<rm_ros_interfaces::msg::RS485params>(
      "rm_driver/set_controller_rs485_mode_cmd", qos,
      [this](const rm_ros_interfaces::msg::RS485params::SharedPtr msg) {
        rs485_mode_calls_++;
        std_msgs::msg::Bool out;
        out.data = (msg->mode == 1 && msg->baudrate == 115200);
        pub_rs485_ctrl_res_->publish(out);
      });

    sub_read_coils_ = this->create_subscription<rm_ros_interfaces::msg::Modbusrtureadparams>(
      "rm_driver/read_modbus_rtu_coils_cmd", qos,
      [this](const rm_ros_interfaces::msg::Modbusrtureadparams::SharedPtr cmd) {
        std::vector<uint8_t> bits;
        const auto res = backing_->read_coils(
          static_cast<uint8_t>(cmd->device), static_cast<uint16_t>(cmd->address),
          static_cast<uint16_t>(cmd->num), bits, 200);
        rm_ros_interfaces::msg::Modbusreaddata out;
        out.state = res.ok;
        if (res.ok) {
          for (uint8_t b : bits) {
            out.read_data.push_back(b);
          }
        }
        pub_read_coils_res_->publish(out);
      });

    sub_write_coils_ = this->create_subscription<rm_ros_interfaces::msg::Modbusrtuwriteparams>(
      "rm_driver/write_modbus_rtu_coils_cmd", qos,
      [this](const rm_ros_interfaces::msg::Modbusrtuwriteparams::SharedPtr cmd) {
        const bool on = !cmd->data.empty() && cmd->data[0] != 0;
        const auto res = backing_->write_single_coil(
          static_cast<uint8_t>(cmd->device), static_cast<uint16_t>(cmd->address), on, 200);
        std_msgs::msg::Bool out;
        out.data = res.ok;
        pub_write_coils_res_->publish(out);
      });

    sub_read_holding_ = this->create_subscription<rm_ros_interfaces::msg::Modbusrtureadparams>(
      "rm_driver/read_modbus_rtu_holding_registers_cmd", qos,
      [this](const rm_ros_interfaces::msg::Modbusrtureadparams::SharedPtr cmd) {
        const int delay = next_holding_delay_ms_.exchange(0);
        if (delay > 0) {
          std::this_thread::sleep_for(std::chrono::milliseconds(delay));
        }
        std::vector<uint16_t> regs;
        const auto res = backing_->read_holding_registers(
          static_cast<uint8_t>(cmd->device), static_cast<uint16_t>(cmd->address),
          static_cast<uint16_t>(cmd->num), regs, 200);
        rm_ros_interfaces::msg::Modbusreaddata out;
        out.state = res.ok;
        if (res.ok) {
          for (uint16_t v : regs) {
            out.read_data.push_back(v);
          }
        }
        pub_read_holding_res_->publish(out);
      });

    sub_write_regs_ = this->create_subscription<rm_ros_interfaces::msg::Modbusrtuwriteparams>(
      "rm_driver/write_modbus_rtu_registers_cmd", qos,
      [this](const rm_ros_interfaces::msg::Modbusrtuwriteparams::SharedPtr cmd) {
        std::lock_guard<std::mutex> lock(cap_mu_);
        last_write_num_ = cmd->num;
        last_write_data_size_ = cmd->data.size();
        write_history_.push_back({cmd->address, cmd->num, cmd->data.size()});

        std::vector<uint16_t> words;
        if (controller_type_ == 3 && cmd->num > 1) {
          if (static_cast<int>(cmd->data.size()) != cmd->num * 2) {
            std_msgs::msg::Bool out;
            out.data = false;
            pub_write_regs_res_->publish(out);
            return;
          }
          for (int i = 0; i < cmd->num; ++i) {
            const uint16_t hi = static_cast<uint16_t>(cmd->data[2 * i] & 0xFF);
            const uint16_t lo = static_cast<uint16_t>(cmd->data[2 * i + 1] & 0xFF);
            words.push_back(static_cast<uint16_t>((hi << 8) | lo));
          }
        } else {
          for (int32_t v : cmd->data) {
            words.push_back(static_cast<uint16_t>(v & 0xFFFF));
          }
        }
        const auto res = backing_->write_multiple_registers(
          static_cast<uint8_t>(cmd->device), static_cast<uint16_t>(cmd->address), words, 200);
        std_msgs::msg::Bool out;
        out.data = res.ok;
        pub_write_regs_res_->publish(out);
      });

    sub_read_input_ = this->create_subscription<rm_ros_interfaces::msg::Modbusrtureadparams>(
      "rm_driver/read_modbus_rtu_input_registers_cmd", qos,
      [this](const rm_ros_interfaces::msg::Modbusrtureadparams::SharedPtr cmd) {
        std::vector<uint16_t> regs;
        const auto res = backing_->read_input_registers(
          static_cast<uint8_t>(cmd->device), static_cast<uint16_t>(cmd->address),
          static_cast<uint16_t>(cmd->num), regs, 200);
        rm_ros_interfaces::msg::Modbusreaddata out;
        out.state = res.ok;
        if (res.ok) {
          for (uint16_t v : regs) {
            out.read_data.push_back(v);
          }
        }
        pub_read_input_res_->publish(out);
      });
  }

  struct WriteRec
  {
    int32_t addr;
    int num;
    size_t data_size;
  };

  std::shared_ptr<MockModbusTransport> backing_;
  int controller_type_;
  std::vector<uint16_t> voltage_cmds_;
  std::atomic<int> rs485_mode_calls_{0};
  std::atomic<int> next_holding_delay_ms_{0};
  std::mutex cap_mu_;
  std::vector<WriteRec> write_history_;
  int last_write_num_{0};
  size_t last_write_data_size_{0};

  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_voltage_res_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_rs485_tool_res_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_rs485_ctrl_res_;
  rclcpp::Publisher<rm_ros_interfaces::msg::Modbusreaddata>::SharedPtr pub_read_coils_res_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_write_coils_res_;
  rclcpp::Publisher<rm_ros_interfaces::msg::Modbusreaddata>::SharedPtr pub_read_holding_res_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_write_regs_res_;
  rclcpp::Publisher<rm_ros_interfaces::msg::Modbusreaddata>::SharedPtr pub_read_input_res_;

  rclcpp::Subscription<std_msgs::msg::UInt16>::SharedPtr sub_voltage_cmd_;
  rclcpp::Subscription<rm_ros_interfaces::msg::RS485params>::SharedPtr sub_rs485_tool_cmd_;
  rclcpp::Subscription<rm_ros_interfaces::msg::RS485params>::SharedPtr sub_rs485_ctrl_cmd_;
  rclcpp::Subscription<rm_ros_interfaces::msg::Modbusrtureadparams>::SharedPtr sub_read_coils_;
  rclcpp::Subscription<rm_ros_interfaces::msg::Modbusrtuwriteparams>::SharedPtr sub_write_coils_;
  rclcpp::Subscription<rm_ros_interfaces::msg::Modbusrtureadparams>::SharedPtr sub_read_holding_;
  rclcpp::Subscription<rm_ros_interfaces::msg::Modbusrtuwriteparams>::SharedPtr sub_write_regs_;
  rclcpp::Subscription<rm_ros_interfaces::msg::Modbusrtureadparams>::SharedPtr sub_read_input_;
};

rm_screw_interfaces::srv::ToolControl::Response::SharedPtr call_tool(
  rclcpp::Client<rm_screw_interfaces::srv::ToolControl>::SharedPtr client,
  const std::string & target,
  const std::string & action,
  const std::string & tool_profile = "",
  double value = 0.0,
  double aux_value = 0.0,
  double limit_value = 0.0,
  bool wait_done = true)
{
  EXPECT_TRUE(client->wait_for_service(2s));
  auto req = std::make_shared<rm_screw_interfaces::srv::ToolControl::Request>();
  req->target = target;
  req->action = action;
  req->tool_profile = tool_profile;
  req->value = value;
  req->aux_value = aux_value;
  req->limit_value = limit_value;
  req->wait_done = wait_done;

  auto fut = client->async_send_request(req);
  auto status = fut.wait_for(5s);
  EXPECT_EQ(status, std::future_status::ready);
  return fut.get();
}

}  // namespace

TEST(FullWorkflowSimTest, FullFactoryWorkflowAndCrossModuleSync)
{
  ToolSystemConfig cfg = ToolSystemConfig::defaults();
  cfg.bus.min_frame_gap_ms = 5;
  cfg.bus.timeout_ms = 200;
  cfg.bus.power_on_boot_delay_ms = 20;
  cfg.bus.heartbeat_hz = 25.0;
  cfg.bus.heartbeat_fail_threshold = 3;
  cfg.screwdriver.max_run_duration_s = 0.25;
  cfg.screwdriver.default_run_duration_s = 0.08;

  auto mock = std::make_shared<MockModbusTransport>(cfg);
  auto manager = std::make_shared<ToolManagerNode>(cfg, mock);
  auto rec_srv = std::make_shared<MockRecorderSyncServer>();
  auto orch_node = std::make_shared<MockOrchestratorParamNode>();
  auto client_node = rclcpp::Node::make_shared("workflow_test_client");

  std::mutex state_mu;
  rm_screw_interfaces::msg::ToolSystemState latest_state;
  bool has_state = false;
  auto sub_state = client_node->create_subscription<rm_screw_interfaces::msg::ToolSystemState>(
    "/tool_manager/state", 10,
    [&](const rm_screw_interfaces::msg::ToolSystemState::SharedPtr msg) {
      std::lock_guard<std::mutex> lock(state_mu);
      latest_state = *msg;
      has_state = true;
    });

  auto cli = client_node->create_client<rm_screw_interfaces::srv::ToolControl>(
    "/tool_manager/control");

  rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 4);
  exec.add_node(manager);
  exec.add_node(rec_srv);
  exec.add_node(orch_node);
  exec.add_node(client_node);

  std::thread spin_thread([&]() { exec.spin(); });
  auto cleanup = [&]() {
    exec.cancel();
    if (spin_thread.joinable()) {
      spin_thread.join();
    }
  };

  // 1) Initial unmounted state: cross-tool interlocks MUST reject all tool commands
  EXPECT_FALSE(call_tool(cli, "suction", "suck")->success);
  EXPECT_FALSE(call_tool(cli, "gripper", "open")->success);
  EXPECT_FALSE(call_tool(cli, "screwdriver", "start")->success);
  EXPECT_FALSE(call_tool(cli, "unknown_target", "ping")->success);

  // 2) Dock & Mount Suction -> Pick / Hold / Release -> Anti-hot-plug checks -> Safe Unmount
  mock->set_physical_mounted_tool(PhysicalTool::SUCTION_EVS01);
  {
    auto resp = call_tool(cli, "quicklink", "mount", "suction_evs01");
    ASSERT_TRUE(resp->success) << resp->message;
    EXPECT_TRUE(resp->state.quicklink_locked);
    EXPECT_TRUE(resp->state.quicklink_power_on);
    EXPECT_EQ(resp->state.active_tool_id, "suction_evs01");
  }
  std::this_thread::sleep_for(60ms);
  EXPECT_EQ(orch_node->get_parameter("tool_profile").as_string(), "suction_evs01");
  EXPECT_NEAR(orch_node->get_parameter("tcp_offset_xyz").as_double_array()[2], 0.220, 1e-6);

  {
    mock->set_suction_workpiece_present(true);
    auto sresp = call_tool(cli, "suction", "suck", "", 60.0, 30.0, 30.0);
    ASSERT_TRUE(sresp->success) << sresp->message;
    EXPECT_TRUE(sresp->state.suction_attached);
    EXPECT_DOUBLE_EQ(sresp->state.suction_vacuum_kpa, -60.0);

    // Cross-tool rejection while suction is mounted
    EXPECT_FALSE(call_tool(cli, "gripper", "open")->success);

    // Direct unlock rejection while powered ON
    EXPECT_FALSE(call_tool(cli, "quicklink", "unlock")->success);

    // Mounting another tool without unmounting must fail
    EXPECT_FALSE(call_tool(cli, "quicklink", "mount", "gripper_90d")->success);

    sresp = call_tool(cli, "suction", "release");
    ASSERT_TRUE(sresp->success);
    EXPECT_DOUBLE_EQ(sresp->state.suction_vacuum_kpa, 5.0);
  }

  {
    auto resp = call_tool(cli, "quicklink", "unmount");
    ASSERT_TRUE(resp->success) << resp->message;
    EXPECT_FALSE(resp->state.quicklink_locked);
    EXPECT_FALSE(resp->state.quicklink_power_on);
    EXPECT_EQ(resp->state.active_tool_id, "empty_quicklink");
  }
  mock->set_physical_mounted_tool(PhysicalTool::NONE);

  // 3) Dock & Mount Gripper -> Open / Grasp 35mm / Open -> Safe Unmount
  mock->set_physical_mounted_tool(PhysicalTool::GRIPPER_90D);
  ASSERT_TRUE(call_tool(cli, "quicklink", "mount", "gripper_90d")->success);
  std::this_thread::sleep_for(60ms);
  EXPECT_EQ(orch_node->get_parameter("tool_profile").as_string(), "gripper_90d");
  EXPECT_NEAR(orch_node->get_parameter("tcp_offset_xyz").as_double_array()[2], 0.276, 1e-6);

  {
    mock->set_gripper_object_width_mm(35.0);
    auto gresp = call_tool(cli, "gripper", "open", "", 0.0, 50.0, 60.0, true);
    ASSERT_TRUE(gresp->success);
    EXPECT_NEAR(gresp->state.gripper_position, 90.0, 0.05);

    gresp = call_tool(cli, "gripper", "close", "", 0.0, 50.0, 70.0, true);
    ASSERT_TRUE(gresp->success);
    EXPECT_TRUE(gresp->state.gripper_grasped);
    EXPECT_NEAR(gresp->state.gripper_position, 35.0, 0.05);

    ASSERT_TRUE(call_tool(cli, "gripper", "open", "", 0.0, 50.0, 60.0, true)->success);
  }
  ASSERT_TRUE(call_tool(cli, "quicklink", "unmount")->success);
  mock->set_physical_mounted_tool(PhysicalTool::NONE);

  // 4) Dock & Mount Screwdriver -> 12-hole screw sequence + watchdog + Safe Unmount
  mock->set_physical_mounted_tool(PhysicalTool::SCREWDRIVER);
  ASSERT_TRUE(call_tool(cli, "quicklink", "mount", "screwdriver")->success);
  std::this_thread::sleep_for(60ms);
  EXPECT_EQ(orch_node->get_parameter("tool_profile").as_string(), "screwdriver");
  EXPECT_NEAR(orch_node->get_parameter("tcp_offset_xyz").as_double_array()[2], 0.250, 1e-6);

  for (int hole = 0; hole < 12; ++hole) {
    auto dresp = call_tool(cli, "screwdriver", "start", "", 0.05);
    ASSERT_TRUE(dresp->success) << "Hole " << hole << " failed: " << dresp->message;
    EXPECT_TRUE(dresp->state.screwdriver_running);

    dresp = call_tool(cli, "screwdriver", "stop");
    ASSERT_TRUE(dresp->success);
    EXPECT_FALSE(dresp->state.screwdriver_running);
  }

  // Test automatic watchdog stop on overrun
  {
    auto dresp = call_tool(cli, "screwdriver", "reverse", "", 5.0);  // clamped to 0.25s
    ASSERT_TRUE(dresp->success);
    EXPECT_TRUE(dresp->state.screwdriver_running);
    std::this_thread::sleep_for(350ms);
    dresp = call_tool(cli, "screwdriver", "status");
    ASSERT_TRUE(dresp->success);
    EXPECT_FALSE(dresp->state.screwdriver_running);
  }

  // 5) Mid-run bus disconnect -> zero fake data (state_valid=false, NaN fields)
  mock->set_all_slaves_offline(true);
  std::this_thread::sleep_for(250ms);
  {
    std::lock_guard<std::mutex> lock(state_mu);
    ASSERT_TRUE(has_state);
    EXPECT_FALSE(latest_state.state_valid);
    EXPECT_TRUE(std::isnan(latest_state.suction_vacuum_kpa));
    EXPECT_TRUE(std::isnan(latest_state.gripper_position));
    EXPECT_FALSE(latest_state.screwdriver_running);
  }

  // Restore bus -> recovers state_valid=true -> clean unmount
  mock->set_all_slaves_offline(false);
  std::this_thread::sleep_for(150ms);
  EXPECT_TRUE(manager->state_valid());
  ASSERT_TRUE(call_tool(cli, "quicklink", "unmount")->success);

  // Cross-module sync is delivered asynchronously; wait for the final callback.
  for (int i = 0; i < 50 && rec_srv->history().size() < 6u; ++i) {
    std::this_thread::sleep_for(20ms);
  }

  const auto rec_hist = rec_srv->history();
  ASSERT_GE(rec_hist.size(), 6u);
  EXPECT_EQ(rec_hist[0], "suction_evs01");
  EXPECT_EQ(rec_hist[1], "empty_quicklink");
  EXPECT_EQ(rec_hist[2], "gripper_90d");
  EXPECT_EQ(rec_hist[3], "empty_quicklink");
  EXPECT_EQ(rec_hist[4], "screwdriver");
  EXPECT_EQ(rec_hist[5], "empty_quicklink");

  cleanup();
}

TEST(FullWorkflowSimTest, RmDriverTransportV4V3PayloadsAndLateReply)
{
  // 1) Controller v4 write_multiple_registers & late stale reply discard
  {
    ToolSystemConfig cfg = ToolSystemConfig::defaults();
    cfg.bus.min_frame_gap_ms = 5;
    cfg.bus.timeout_ms = 120;
    cfg.bus.max_retries = 0;
    cfg.bus.controller_type = 4;

    auto backing = std::make_shared<MockModbusTransport>(cfg);
    backing->set_physical_mounted_tool(PhysicalTool::SUCTION_EVS01);
    auto mock_rm = std::make_shared<MockRmDriverNode>(backing, 4);

    auto dummy = rclcpp::Node::make_shared("rm_driver_host_v4");
    auto cb_grp = dummy->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    RmDriverTransportOptions opts;
    opts.controller_type = 4;
    opts.port_type = 1;
    opts.coil_on_value = 1;
    opts.baudrate = 115200;
    opts.init_tool_voltage = true;
    opts.init_rs485_mode = true;
    opts.init_timeout_ms = 500;
    auto rm_transport = std::make_shared<RmDriverModbusTransport>(dummy.get(), cb_grp, opts);

    rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 4);
    exec.add_node(mock_rm);
    exec.add_node(dummy);
    std::thread spin_thread([&]() { exec.spin(); });

    std::this_thread::sleep_for(50ms);

    auto bus = std::make_shared<ModbusRtuBus>(rm_transport, 5, 120, 0);
    ASSERT_TRUE(bus->initialize().ok);
    ASSERT_EQ(mock_rm->voltage_cmds_.size(), 1u);
    EXPECT_EQ(mock_rm->voltage_cmds_[0], 3u);
    EXPECT_GE(mock_rm->rs485_mode_calls_.load(), 1);

    QuickLinkL2Driver ql(bus, cfg.quicklink);
    JodellEvs01Driver suc(bus, cfg.suction);
    ASSERT_TRUE(ql.lock().ok);
    ASSERT_TRUE(suc.initialize_after_power_on().ok);
    ASSERT_TRUE(suc.suck(60, 30, 30).ok);

    {
      std::lock_guard<std::mutex> lock(mock_rm->cap_mu_);
      bool saw_v4_multi = false;
      for (const auto & w : mock_rm->write_history_) {
        if (w.addr == 0x03E9 && w.num == 2 && w.data_size == 2u) {
          saw_v4_multi = true;
        }
      }
      EXPECT_TRUE(saw_v4_multi);
      EXPECT_EQ(mock_rm->last_write_num_, 1);
      EXPECT_EQ(mock_rm->last_write_data_size_, 1u);
    }
    EXPECT_TRUE(suc.state().attached);
    EXPECT_DOUBLE_EQ(suc.state().vacuum_kpa, -60.0);

    mock_rm->next_holding_delay_ms_.store(220);
    uint16_t tmp = 0;
    const auto stale_res = bus->read_holding_register(cfg.quicklink.slave_id, 0x0001, tmp);
    EXPECT_FALSE(stale_res.ok);
    EXPECT_EQ(stale_res.error, BusError::TIMEOUT);
    std::this_thread::sleep_for(200ms);
    EXPECT_GE(rm_transport->stale_replies_discarded(), 1u);

    exec.cancel();
    spin_thread.join();
  }

  // 2) Controller v3 byte-split write_multiple_registers verification
  {
    ToolSystemConfig cfg = ToolSystemConfig::defaults();
    auto backing = std::make_shared<MockModbusTransport>(cfg);
    backing->set_physical_mounted_tool(PhysicalTool::SUCTION_EVS01);
    auto mock_rm = std::make_shared<MockRmDriverNode>(backing, 3);
    auto dummy = rclcpp::Node::make_shared("rm_driver_host_v3");
    auto cb_grp = dummy->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    RmDriverTransportOptions opts;
    opts.controller_type = 3;
    opts.port_type = 1;
    opts.init_tool_voltage = false;
    opts.init_rs485_mode = false;
    auto rm_transport = std::make_shared<RmDriverModbusTransport>(dummy.get(), cb_grp, opts);

    rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 4);
    exec.add_node(mock_rm);
    exec.add_node(dummy);
    std::thread spin_thread([&]() { exec.spin(); });

    std::this_thread::sleep_for(50ms);

    auto bus = std::make_shared<ModbusRtuBus>(rm_transport, 5, 200, 0);
    ASSERT_TRUE(bus->initialize().ok);
    ASSERT_TRUE(bus->write_single_coil(cfg.quicklink.slave_id, cfg.quicklink.coil_lock, true).ok);
    ASSERT_TRUE(bus->write_multiple_registers(cfg.suction.slave_id, 0x03E9, {0x2800, 0x461E}).ok);

    {
      std::lock_guard<std::mutex> lock(mock_rm->cap_mu_);
      EXPECT_EQ(mock_rm->last_write_num_, 2);
      EXPECT_EQ(mock_rm->last_write_data_size_, 4u);
    }

    exec.cancel();
    spin_thread.join();
  }
}

TEST(FullWorkflowSimTest, AutoScanOnMountLockAndStartup)
{
  ToolSystemConfig cfg = ToolSystemConfig::defaults();
  cfg.bus.min_frame_gap_ms = 5;
  cfg.bus.timeout_ms = 200;
  cfg.bus.power_on_boot_delay_ms = 20;
  cfg.bus.heartbeat_hz = 20.0;
  cfg.bus.heartbeat_fail_threshold = 3;
  cfg.gripper.power_on_calibration_ms = 200;

  auto mock = std::make_shared<MockModbusTransport>(cfg);
  mock->set_physical_mounted_tool(PhysicalTool::SUCTION_EVS01);
  // Pre-lock QuickLink BEFORE starting ToolManagerNode to simulate startup auto-detection
  {
    auto pre_bus = std::make_shared<ModbusRtuBus>(mock, 1, 100, 1);
    QuickLinkL2Driver pre_ql(pre_bus, cfg.quicklink);
    ASSERT_TRUE(pre_ql.lock().ok);
    ASSERT_TRUE(pre_ql.state().power_on);
  }

  auto manager = std::make_shared<ToolManagerNode>(cfg, mock);
  auto rec_srv = std::make_shared<MockRecorderSyncServer>();
  auto orch_node = std::make_shared<MockOrchestratorParamNode>();
  auto client_node = rclcpp::Node::make_shared("autoscan_test_client");
  auto cli = client_node->create_client<rm_screw_interfaces::srv::ToolControl>(
    "/tool_manager/control");

  rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 4);
  exec.add_node(manager);
  exec.add_node(rec_srv);
  exec.add_node(orch_node);
  exec.add_node(client_node);
  std::thread spin_thread([&]() { exec.spin(); });
  auto cleanup = [&]() {
    exec.cancel();
    if (spin_thread.joinable()) {
      spin_thread.join();
    }
  };

  // 1) Startup heartbeat auto-detects SUCTION_EVS01 once & async syncs orchestrator
  bool startup_ok = false;
  for (int i = 0; i < 60; ++i) {
    if (manager->active_tool_id() == "suction_evs01" &&
        orch_node->get_parameter("tool_profile").as_string() == "suction_evs01")
    {
      startup_ok = true;
      break;
    }
    std::this_thread::sleep_for(25ms);
  }
  EXPECT_TRUE(startup_ok);
  EXPECT_EQ(manager->active_tool_id(), "suction_evs01");
  EXPECT_EQ(orch_node->get_parameter("tool_profile").as_string(), "suction_evs01");

  // 2) Unmount -> swap to GRIPPER_90D -> quicklink lock auto-scans once
  ASSERT_TRUE(call_tool(cli, "quicklink", "unmount")->success);
  mock->set_physical_mounted_tool(PhysicalTool::GRIPPER_90D);
  {
    auto resp = call_tool(cli, "quicklink", "lock");
    ASSERT_TRUE(resp->success) << resp->message;
    EXPECT_EQ(resp->state.active_tool_id, "gripper_90d");
  }

  // 3) Unmount -> swap to SCREWDRIVER -> quicklink mount(tool_profile="auto") auto-scans once
  ASSERT_TRUE(call_tool(cli, "quicklink", "unmount")->success);
  mock->set_physical_mounted_tool(PhysicalTool::SCREWDRIVER);
  {
    auto resp = call_tool(cli, "quicklink", "mount", "auto");
    ASSERT_TRUE(resp->success) << resp->message;
    EXPECT_EQ(resp->state.active_tool_id, "screwdriver");
  }

  // 4) Unmount -> quicklink scan when unlocked reports empty_quicklink
  ASSERT_TRUE(call_tool(cli, "quicklink", "unmount")->success);
  mock->set_physical_mounted_tool(PhysicalTool::NONE);
  {
    auto resp = call_tool(cli, "quicklink", "scan");
    ASSERT_TRUE(resp->success) << resp->message;
    EXPECT_EQ(resp->state.active_tool_id, "empty_quicklink");
  }

  cleanup();
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  const int rc = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return rc;
}
