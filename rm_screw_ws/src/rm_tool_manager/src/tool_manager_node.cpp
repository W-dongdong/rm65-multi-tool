#include "rm_tool_manager/tool_manager_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <thread>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>

#include "rm_tool_manager/esp32_screwdriver_driver.hpp"
#include "rm_tool_manager/mock_modbus_transport.hpp"
#include "rm_tool_manager/rm_driver_modbus_transport.hpp"
#include "rm_tool_manager/serial_rtu_transport.hpp"

namespace rm_tool_manager
{

namespace
{

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

}  // namespace

ToolManagerNode::ToolManagerNode(const rclcpp::NodeOptions & options)
: Node("tool_manager_node", options),
  cfg_(ToolSystemConfig::defaults()),
  load_params_from_ros_(true)
{
  init_node(nullptr);
}

ToolManagerNode::ToolManagerNode(
  const ToolSystemConfig & cfg,
  std::shared_ptr<IModbusTransport> injected_transport,
  const rclcpp::NodeOptions & options)
: Node("tool_manager_node", options),
  cfg_(cfg),
  load_params_from_ros_(false)
{
  init_node(std::move(injected_transport));
}

void ToolManagerNode::init_node(std::shared_ptr<IModbusTransport> injected_transport)
{
  service_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  heartbeat_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  transport_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  sync_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);

  if (load_params_from_ros_) {
    std::string default_cfg_path;
    try {
      default_cfg_path =
        ament_index_cpp::get_package_share_directory("rm_tool_manager") + "/config/tools_modbus.yaml";
    } catch (const std::exception &) {
      default_cfg_path = "";
    }

    this->declare_parameter<std::string>("config_file", default_cfg_path);
    this->declare_parameter<std::string>("transport_mode", "");
    this->declare_parameter<std::string>("serial_port", "");
    this->declare_parameter<int>("controller_type", -1);
    this->declare_parameter<double>("heartbeat_hz", -1.0);
    this->declare_parameter<int>("power_on_boot_delay_ms", -1);
    // [TEMP_BENCH_BYPASS] Remove after bench testing.
    this->declare_parameter<bool>("bench_bypass_interlocks", false);
    this->declare_parameter<bool>("screwdriver_bench_mode", false);

    const std::string cfg_path = this->get_parameter("config_file").as_string();
    if (!cfg_path.empty()) {
      cfg_ = ToolSystemConfig::load_from_yaml(cfg_path);
    }

    const std::string mode_ov = this->get_parameter("transport_mode").as_string();
    if (!mode_ov.empty()) {
      cfg_.bus.transport_mode = mode_ov;
    }
    const std::string port_ov = this->get_parameter("serial_port").as_string();
    if (!port_ov.empty()) {
      cfg_.bus.serial_port = port_ov;
    }
    const int ctrl_ov = this->get_parameter("controller_type").as_int();
    if (ctrl_ov == 3 || ctrl_ov == 4) {
      cfg_.bus.controller_type = ctrl_ov;
    }
    const double hb_ov = this->get_parameter("heartbeat_hz").as_double();
    if (hb_ov > 0.0) {
      cfg_.bus.heartbeat_hz = hb_ov;
    }
    const int boot_ov = this->get_parameter("power_on_boot_delay_ms").as_int();
    if (boot_ov >= 0) {
      cfg_.bus.power_on_boot_delay_ms = boot_ov;
    }
    // [TEMP_BENCH_BYPASS] Initial load + live runtime parameter callback.
    bench_bypass_interlocks_.store(this->get_parameter("bench_bypass_interlocks").as_bool());
    screwdriver_bench_mode_.store(this->get_parameter("screwdriver_bench_mode").as_bool());
    if (bench_bypass_interlocks_.load() || screwdriver_bench_mode_.load()) {
      RCLCPP_WARN(
        this->get_logger(),
        "[TEMP_BENCH_BYPASS] Active at startup: bench_bypass_interlocks=%d screwdriver_bench_mode=%d",
        bench_bypass_interlocks_.load(), screwdriver_bench_mode_.load());
    }
    param_cb_handle_ = this->add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & params) {
        rcl_interfaces::msg::SetParametersResult res;
        res.successful = true;
        for (const auto & p : params) {
          if (p.get_name() == "bench_bypass_interlocks" && p.get_type() == rclcpp::ParameterType::PARAMETER_BOOL) {
            bench_bypass_interlocks_.store(p.as_bool());
            RCLCPP_WARN(
              this->get_logger(),
              "[TEMP_BENCH_BYPASS] bench_bypass_interlocks -> %s",
              p.as_bool() ? "TRUE (INTERLOCKS BYPASSED!)" : "false (normal)");
          } else if (p.get_name() == "screwdriver_bench_mode" && p.get_type() == rclcpp::ParameterType::PARAMETER_BOOL) {
            screwdriver_bench_mode_.store(p.as_bool());
            RCLCPP_WARN(
              this->get_logger(),
              "[TEMP_BENCH_BYPASS] screwdriver_bench_mode -> %s",
              p.as_bool() ? "TRUE (SCREWDRIVER MOUNT/UNMOUNT BYPASSED!)" : "false (normal)");
          }
        }
        return res;
      });
  }

  if (injected_transport) {
    transport_ = std::move(injected_transport);
  } else if (cfg_.bus.transport_mode == "mock") {
    transport_ = std::make_shared<MockModbusTransport>(cfg_);
  } else if (cfg_.bus.transport_mode == "serial_rtu") {
    transport_ = std::make_shared<SerialRtuTransport>(cfg_.bus.serial_port, cfg_.bus.baudrate);
  } else if (cfg_.bus.transport_mode == "rm_driver") {
    RmDriverTransportOptions opts;
    opts.controller_type = cfg_.bus.controller_type;
    opts.port_type = cfg_.bus.rm_driver_port_type;
    opts.coil_on_value = cfg_.bus.rm_driver_coil_on_value;
    opts.baudrate = cfg_.bus.baudrate;
    opts.init_tool_voltage = cfg_.bus.init_tool_voltage;
    opts.init_rs485_mode = cfg_.bus.init_rs485_mode;
    transport_ = std::make_shared<RmDriverModbusTransport>(this, transport_cb_group_, opts);
  } else {
    throw std::runtime_error("Unsupported transport_mode: " + cfg_.bus.transport_mode);
  }

  bus_ = std::make_shared<ModbusRtuBus>(
    transport_, cfg_.bus.min_frame_gap_ms, cfg_.bus.timeout_ms, cfg_.bus.max_retries);

  quicklink_driver_ = std::make_unique<QuickLinkL2Driver>(bus_, cfg_.quicklink);
  suction_driver_ = std::make_unique<JodellEvs01Driver>(bus_, cfg_.suction);
  gripper_driver_ = std::make_unique<ChangingTekGripperDriver>(bus_, cfg_.gripper);

  std::string screwdriver_backend = cfg_.screwdriver.backend;
  if (screwdriver_backend == "auto") {
    screwdriver_backend =
      (cfg_.bus.transport_mode == "mock") ? "modbus_relay" : "esp32_serial";
  }
  if (screwdriver_backend == "esp32_serial") {
    screwdriver_driver_ = std::make_unique<Esp32ScrewdriverDriver>(cfg_.screwdriver);
  } else if (screwdriver_backend == "modbus_relay") {
    screwdriver_driver_ = std::make_unique<ScrewdriverRelayDriver>(bus_, cfg_.screwdriver);
  } else {
    throw std::runtime_error("Unsupported screwdriver backend: " + screwdriver_backend);
  }

  suction_driver_->mark_offline();
  gripper_driver_->mark_offline();
  screwdriver_driver_->mark_offline();

  const auto init_res = bus_->initialize();
  if (init_res.ok) {
    bus_initialized_ = true;
    const auto ql_res = quicklink_driver_->poll_status();
    state_valid_ = ql_res.ok;
  } else {
    bus_initialized_ = false;
    state_valid_ = false;
    RCLCPP_WARN(
      this->get_logger(),
      "Initial bus setup (%s) did not succeed yet (%s); will retry in heartbeat/service",
      transport_->backend_name().c_str(), init_res.detail.c_str());
  }

  pub_state_ = this->create_publisher<rm_screw_interfaces::msg::ToolSystemState>(
    "/tool_manager/state", rclcpp::QoS(10));

  srv_tool_control_ = this->create_service<rm_screw_interfaces::srv::ToolControl>(
    "/tool_manager/control",
    std::bind(
      &ToolManagerNode::handle_tool_control_service, this,
      std::placeholders::_1, std::placeholders::_2),
    rmw_qos_profile_services_default, service_cb_group_);

  if (cfg_.cross_module_sync.enable_recorder_sync) {
    recorder_client_ = this->create_client<rm_screw_interfaces::srv::SetToolProfile>(
      cfg_.cross_module_sync.recorder_service,
      rmw_qos_profile_services_default,
      sync_cb_group_);
  }
  if (cfg_.cross_module_sync.enable_orchestrator_sync) {
    orchestrator_param_client_ = std::make_shared<rclcpp::AsyncParametersClient>(
      this, cfg_.cross_module_sync.orchestrator_node,
      rmw_qos_profile_services_default,
      sync_cb_group_);
  }

  const double hb_hz = std::max(1.0, cfg_.bus.heartbeat_hz);
  const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::duration<double>(1.0 / hb_hz));
  heartbeat_timer_ = this->create_wall_timer(
    period, std::bind(&ToolManagerNode::on_heartbeat_timer, this), heartbeat_cb_group_);

  RCLCPP_INFO(
    this->get_logger(),
    "tool_manager_node started (service=/tool_manager/control, transport=%s, controller_type=%d, min_gap=%dms, heartbeat=%.1fHz)",
    transport_->backend_name().c_str(),
    cfg_.bus.controller_type,
    cfg_.bus.min_frame_gap_ms,
    hb_hz);
}

bool ToolManagerNode::is_mountable_tool(const std::string & tool_id)
{
  return tool_id == "suction_evs01" || tool_id == "gripper_90d" || tool_id == "screwdriver";
}

std::string ToolManagerNode::active_tool_id() const
{
  std::lock_guard<std::mutex> lock(manager_mutex_);
  return active_tool_id_;
}

bool ToolManagerNode::state_valid() const
{
  std::lock_guard<std::mutex> lock(manager_mutex_);
  return state_valid_;
}

void ToolManagerNode::handle_tool_control_service(
  const std::shared_ptr<rm_screw_interfaces::srv::ToolControl::Request> req,
  std::shared_ptr<rm_screw_interfaces::srv::ToolControl::Response> resp)
{
  std::string sync_profile_to_emit;

  {
    std::lock_guard<std::mutex> lock(manager_mutex_);

    if (!bus_initialized_) {
      const auto init_res = bus_->initialize();
      if (!init_res.ok) {
        state_valid_ = false;
        publish_state_locked();
        resp->success = false;
        resp->state_name = "OFFLINE";
        resp->error_code = -1;
        resp->state = build_state_msg_locked();
        resp->message = "Bus initialization failed: " + init_res.detail;
        return;
      }
      bus_initialized_ = true;
    }

    if (req->target == "quicklink") {
      sync_profile_to_emit = handle_quicklink_action_locked(*req, *resp);
    } else if (req->target == "suction") {
      handle_suction_action_locked(*req, *resp);
    } else if (req->target == "gripper") {
      handle_gripper_action_locked(*req, *resp);
    } else if (req->target == "screwdriver") {
      handle_screwdriver_action_locked(*req, *resp);
    } else {
      resp->success = false;
      resp->state_name = "INVALID_TARGET";
      resp->error_code = -1;
      resp->state = build_state_msg_locked();
      resp->message =
        "Unknown target '" + req->target +
        "'; expected quicklink | suction | gripper | screwdriver";
    }
  }  // release manager_mutex_ BEFORE firing async ROS cross-module sync clients

  if (!sync_profile_to_emit.empty()) {
    trigger_cross_module_sync(sync_profile_to_emit);
  }
}

std::string ToolManagerNode::handle_quicklink_action_locked(
  const rm_screw_interfaces::srv::ToolControl::Request & req,
  rm_screw_interfaces::srv::ToolControl::Response & resp)
{
  std::string sync_profile;
  const auto fill_ql = [&](bool ok, const std::string & msg) {
    const auto ql = quicklink_driver_->state();
    resp.success = ok;
    resp.state_name = !ql.online ? "OFFLINE" : (ql.locked ? "LOCKED" : "UNLOCKED");
    resp.error_code = ql.error_code;
    resp.state = build_state_msg_locked();
    resp.message = msg;
  };

  const std::string & act = req.action;

  if (act == "status") {
    const auto st = quicklink_driver_->poll_status();
    state_valid_ = st.ok;
    publish_state_locked();
    const auto ql = quicklink_driver_->state();
    const std::string detail_msg = st.ok
      ? ("QuickLink " + ql.firmware_version + " online | temp=" + std::to_string(ql.temperature_c) +
         "C | lock_detail=" + std::to_string(ql.lock_detail) + " | err=" +
         std::to_string(ql.error_code) + " | lock=" + (ql.locked ? "1" : "0") +
         " pwr=" + (ql.power_on ? "1" : "0"))
      : st.message;
    fill_ql(st.ok, detail_msg);
    return "";
  }

  if (act == "scan" || act == "detect") {
    const auto st = quicklink_driver_->poll_status();
    if (!st.ok) {
      state_valid_ = false;
      publish_state_locked();
      fill_ql(false, st.message);
      return "";
    }
    state_valid_ = true;
    const auto ql = quicklink_driver_->state();
    const bool ready = ql.locked && ql.power_on && (!ql.is_v1_1 || ql.lock_detail == 1);
    if (!ready) {
      suction_driver_->mark_offline();
      gripper_driver_->mark_offline();
      screwdriver_driver_->mark_offline();
      last_ql_ready_for_scan_ = false;
      if (active_tool_id_ != "empty_quicklink") {
        active_tool_id_ = "empty_quicklink";
        phase_ = ManagerPhase::IDLE_UNMOUNTED;
        sync_profile = "empty_quicklink";
      }
      publish_state_locked();
      fill_ql(
        true,
        "QuickLink not locked+powered (lock_detail=" + std::to_string(ql.lock_detail) +
          "); active_tool_id=empty_quicklink");
      return sync_profile;
    }

    phase_ = ManagerPhase::SWITCHING;
    std::string detected_tool;
    std::string detail_msg;
    const bool ok = scan_and_activate_mounted_tool_locked(true, detected_tool, detail_msg);
    last_ql_ready_for_scan_ = true;
    if (ok) {
      active_tool_id_ = detected_tool;
      phase_ = ManagerPhase::MOUNTED;
      consecutive_hb_failures_ = 0;
      state_valid_ = true;
      sync_profile = active_tool_id_;
      publish_state_locked();
      fill_ql(true, "Scan detected " + active_tool_id_ + " (" + detail_msg + ")");
      return sync_profile;
    }
    active_tool_id_ = "empty_quicklink";
    phase_ = ManagerPhase::IDLE_UNMOUNTED;
    publish_state_locked();
    fill_ql(false, "Scan failed: " + detail_msg);
    return "";
  }

  if (act == "mount") {
    const bool auto_detect = (req.tool_profile.empty() || req.tool_profile == "auto");
    if (!auto_detect && !is_mountable_tool(req.tool_profile)) {
      fill_ql(
        false,
        "Invalid tool_profile '" + req.tool_profile +
          "'; expected auto | suction_evs01 | gripper_90d | screwdriver");
      return "";
    }
    if (active_tool_id_ != "empty_quicklink") {
      fill_ql(
        false,
        "Already mounted with '" + active_tool_id_ + "'; call unmount before mounting another tool");
      return "";
    }

    // ESP32 由 USB 常供电，挂载前必须先确认继电器已断开，避免带着高电平接入新工具。
    if (!auto_detect && req.tool_profile == "screwdriver" && screwdriver_driver_->uses_external_link()) {
      const auto pre_stop = screwdriver_driver_->stop();
      if (!pre_stop.ok) {
        if (screwdriver_bench_mode_.load() || bench_bypass_interlocks_.load()) {
          // [TEMP_BENCH_BYPASS]
          RCLCPP_WARN(
            this->get_logger(),
            "[TEMP_BENCH_BYPASS] Bypassing screwdriver mount pre-STOP abort: %s",
            pre_stop.message.c_str());
        } else {
          fill_ql(
            false,
            "Mount aborted: screwdriver ESP32 STOP not confirmed before QuickLink lock (" +
            pre_stop.message + ")");
          return "";
        }
      }
    } else if (auto_detect && screwdriver_driver_->uses_external_link() &&
               screwdriver_driver_->poll_status().ok)
    {
      const auto pre_stop = screwdriver_driver_->stop();
      if (!pre_stop.ok && !screwdriver_bench_mode_.load() && !bench_bypass_interlocks_.load()) {
        fill_ql(
          false,
          "Auto-mount aborted: screwdriver ESP32 STOP not confirmed before QuickLink lock (" +
          pre_stop.message + ")");
        return "";
      }
    }

    const bool was_already_powered =
      quicklink_driver_->state().locked && quicklink_driver_->state().power_on;
    phase_ = ManagerPhase::SWITCHING;

    // 1. Lock and verify (including V1.1 0x0005 == 1 dual-sensor verification)
    const auto lock_res = quicklink_driver_->lock();
    if (!lock_res.ok) {
      phase_ = ManagerPhase::IDLE_UNMOUNTED;
      last_ql_ready_for_scan_ = false;
      publish_state_locked();
      fill_ql(false, lock_res.message);
      return "";
    }

    // 2. Ensure QuickLink tool-side 24V power is ON and verified
    if (!quicklink_driver_->state().power_on) {
      const auto pwr_res = quicklink_driver_->set_power(true);
      if (!pwr_res.ok) {
        phase_ = ManagerPhase::IDLE_UNMOUNTED;
        last_ql_ready_for_scan_ = false;
        publish_state_locked();
        fill_ql(false, pwr_res.message);
        return "";
      }
    }

    if (auto_detect) {
      std::string detected_tool;
      std::string detail_msg;
      const bool detected = scan_and_activate_mounted_tool_locked(
        was_already_powered, detected_tool, detail_msg);
      if (!detected) {
        (void)quicklink_driver_->set_power(false);
        suction_driver_->mark_offline();
        gripper_driver_->mark_offline();
        screwdriver_driver_->mark_offline();
        active_tool_id_ = "empty_quicklink";
        phase_ = ManagerPhase::IDLE_UNMOUNTED;
        last_ql_ready_for_scan_ = false;
        publish_state_locked();
        fill_ql(
          false,
          "Auto-mount scan failed: " + detail_msg + "; rolled back tool power OFF");
        return "";
      }

      active_tool_id_ = detected_tool;
      phase_ = ManagerPhase::MOUNTED;
      last_ql_ready_for_scan_ = true;
      consecutive_hb_failures_ = 0;
      state_valid_ = true;
      publish_state_locked();
      sync_profile = active_tool_id_;
      fill_ql(true, "Auto-mounted " + active_tool_id_ + " (" + detail_msg + ")");
      return sync_profile;
    }

    // 3. Record power-on timestamp & wait for downstream tool MCU boot
    tool_power_on_time_ = std::chrono::steady_clock::now();
    has_tool_power_on_time_ = true;
    if (cfg_.bus.power_on_boot_delay_ms > 0) {
      std::this_thread::sleep_for(std::chrono::milliseconds(cfg_.bus.power_on_boot_delay_ms));
    }

    // 4. Mandatory post-power-on tool initialization
    suction_driver_->mark_offline();
    gripper_driver_->mark_offline();
    screwdriver_driver_->mark_offline();

    DriverResult init_tool_res;
    if (req.tool_profile == "suction_evs01") {
      init_tool_res = suction_driver_->initialize_after_power_on();
    } else if (req.tool_profile == "gripper_90d") {
      init_tool_res = gripper_driver_->initialize_after_power_on();
    } else {
      init_tool_res = screwdriver_driver_->stop();
    }

    if (!init_tool_res.ok) {
      (void)quicklink_driver_->set_power(false);
      suction_driver_->mark_offline();
      gripper_driver_->mark_offline();
      screwdriver_driver_->mark_offline();
      active_tool_id_ = "empty_quicklink";
      phase_ = ManagerPhase::IDLE_UNMOUNTED;
      last_ql_ready_for_scan_ = false;
      publish_state_locked();
      fill_ql(
        false,
        "Mount failed during tool init (" + init_tool_res.message + "); rolled back tool power OFF");
      return "";
    }

    active_tool_id_ = req.tool_profile;
    phase_ = ManagerPhase::MOUNTED;
    last_ql_ready_for_scan_ = true;
    consecutive_hb_failures_ = 0;
    state_valid_ = true;
    publish_state_locked();
    sync_profile = active_tool_id_;
    fill_ql(true, "Mounted and initialized " + active_tool_id_);
    return sync_profile;
  }

  if (act == "unmount") {
    phase_ = ManagerPhase::SWITCHING;

    if (active_tool_id_ == "suction_evs01") {
      (void)suction_driver_->stop();
    } else if (active_tool_id_ == "gripper_90d") {
      (void)gripper_driver_->poll_status();
    } else if (active_tool_id_ == "screwdriver") {
      const auto s_res = screwdriver_driver_->stop();
      if (!s_res.ok) {
        if (screwdriver_driver_->uses_external_link() &&
            !screwdriver_bench_mode_.load() && !bench_bypass_interlocks_.load())
        {
          phase_ = ManagerPhase::MOUNTED;
          publish_state_locked();
          fill_ql(
            false,
            "ABORTED UNMOUNT: screwdriver ESP32 STOP not confirmed (" + s_res.message + ")");
          return "";
        }
        RCLCPP_WARN(
          this->get_logger(),
          "[TEMP_BENCH_BYPASS] Screwdriver stop before power-off bypassed/warned: %s",
          s_res.message.c_str());
      }
    }

    // Explicitly cut QuickLink tool-side 24V and verify 0x0001 == 0 before unlock
    const auto pwr_off_res = quicklink_driver_->set_power(false);
    if (!pwr_off_res.ok) {
      if (screwdriver_bench_mode_.load() || bench_bypass_interlocks_.load()) {
        // [TEMP_BENCH_BYPASS]
        RCLCPP_WARN(
          this->get_logger(),
          "[TEMP_BENCH_BYPASS] Bypassing unmount anti-hot-plug power_off check: %s",
          pwr_off_res.message.c_str());
      } else {
        phase_ =
          (active_tool_id_ == "empty_quicklink") ? ManagerPhase::IDLE_UNMOUNTED : ManagerPhase::MOUNTED;
        publish_state_locked();
        fill_ql(false, "ABORTED UNMOUNT (anti-hot-plug): " + pwr_off_res.message);
        return "";
      }
    }

    const auto unlock_res = quicklink_driver_->unlock();
    if (!unlock_res.ok) {
      phase_ =
        (active_tool_id_ == "empty_quicklink") ? ManagerPhase::IDLE_UNMOUNTED : ManagerPhase::MOUNTED;
      publish_state_locked();
      fill_ql(false, "Unmount failed at unlock: " + unlock_res.message);
      return "";
    }

    suction_driver_->mark_offline();
    gripper_driver_->mark_offline();
    screwdriver_driver_->mark_offline();
    active_tool_id_ = "empty_quicklink";
    phase_ = ManagerPhase::IDLE_UNMOUNTED;
    last_ql_ready_for_scan_ = false;
    consecutive_hb_failures_ = 0;
    state_valid_ = true;
    publish_state_locked();
    sync_profile = "empty_quicklink";
    fill_ql(true, "Safe unmount complete (power OFF verified + unlocked)");
    return sync_profile;
  }

  if (act == "lock") {
    const bool was_powered =
      quicklink_driver_->state().locked && quicklink_driver_->state().power_on;
    phase_ = ManagerPhase::SWITCHING;
    const auto res = quicklink_driver_->lock();
    const auto ql = quicklink_driver_->state();
    if (res.ok && ql.locked && ql.power_on && (!ql.is_v1_1 || ql.lock_detail == 1)) {
      std::string detected_tool;
      std::string detail_msg;
      const bool detected = scan_and_activate_mounted_tool_locked(
        was_powered, detected_tool, detail_msg);
      last_ql_ready_for_scan_ = true;
      if (detected) {
        active_tool_id_ = detected_tool;
        phase_ = ManagerPhase::MOUNTED;
        consecutive_hb_failures_ = 0;
        state_valid_ = true;
        sync_profile = active_tool_id_;
        publish_state_locked();
        fill_ql(true, "QuickLink locked; auto-detected " + active_tool_id_ + " (" + detail_msg + ")");
        return sync_profile;
      }
      phase_ = ManagerPhase::IDLE_UNMOUNTED;
      publish_state_locked();
      fill_ql(true, "QuickLink locked, no known tool detected (" + detail_msg + ")");
      return "";
    }
    phase_ = (active_tool_id_ == "empty_quicklink") ? ManagerPhase::IDLE_UNMOUNTED : ManagerPhase::MOUNTED;
    if (!ql.locked) {
      last_ql_ready_for_scan_ = false;
    }
    publish_state_locked();
    fill_ql(res.ok, res.message);
    return "";
  }

  if (act == "power_off") {
    if (active_tool_id_ == "screwdriver") {
      (void)screwdriver_driver_->stop();
    } else if (active_tool_id_ == "suction_evs01") {
      (void)suction_driver_->stop();
    }
    const auto res = quicklink_driver_->set_power(false);
    if (res.ok) {
      suction_driver_->mark_offline();
      gripper_driver_->mark_offline();
      screwdriver_driver_->mark_offline();
    }
    publish_state_locked();
    fill_ql(res.ok, res.message);
    return "";
  }

  if (act == "power_on") {
    const auto st = quicklink_driver_->poll_status();
    if (!st.ok) {
      fill_ql(false, st.message);
      return "";
    }
    if (!quicklink_driver_->state().locked) {
      fill_ql(false, "Refusing power_on: QuickLink is not locked");
      return "";
    }
    const auto res = quicklink_driver_->set_power(true);
    publish_state_locked();
    fill_ql(res.ok, res.message);
    return "";
  }

  if (act == "unlock") {
    const auto st = quicklink_driver_->poll_status();
    if (!screwdriver_bench_mode_.load() && !bench_bypass_interlocks_.load()) {
      if (!st.ok) {
        fill_ql(false, "Refusing unlock: cannot verify QuickLink power state (" + st.message + ")");
        return "";
      }
      if (quicklink_driver_->state().power_on) {
        fill_ql(
          false,
          "Anti-hot-plug violation: tool-side 24V power is ON; turn power OFF or use unmount first");
        return "";
      }
    } else {
      // [TEMP_BENCH_BYPASS]
      RCLCPP_WARN(this->get_logger(), "[TEMP_BENCH_BYPASS] Bypassing unlock power-state interlock");
    }
    const auto res = quicklink_driver_->unlock();
    if (res.ok) {
      suction_driver_->mark_offline();
      gripper_driver_->mark_offline();
      screwdriver_driver_->mark_offline();
      last_ql_ready_for_scan_ = false;
      if (active_tool_id_ != "empty_quicklink") {
        active_tool_id_ = "empty_quicklink";
        phase_ = ManagerPhase::IDLE_UNMOUNTED;
        sync_profile = "empty_quicklink";
      }
    }
    publish_state_locked();
    fill_ql(res.ok, res.message);
    return sync_profile;
  }

  fill_ql(false, "Unknown quicklink action: " + act);
  return "";
}

void ToolManagerNode::handle_suction_action_locked(
  const rm_screw_interfaces::srv::ToolControl::Request & req,
  rm_screw_interfaces::srv::ToolControl::Response & resp)
{
  const auto fill_resp = [&](bool ok, const std::string & msg) {
    const auto st = suction_driver_->state();
    resp.success = ok;
    resp.state_name = st.state_name;
    resp.error_code = st.fault_code;
    resp.state = build_state_msg_locked();
    resp.message = msg;
  };

  const bool bypass_suc = bench_bypass_interlocks_.load();  // [TEMP_BENCH_BYPASS]
  if (req.action == "status") {
    if (!bypass_suc && (active_tool_id_ != "suction_evs01" || !quicklink_driver_->state().power_on)) {
      fill_resp(false, "Suction is not currently mounted/powered");
      return;
    }
    const auto r = suction_driver_->poll_status();
    publish_state_locked();
    fill_resp(r.ok, r.message);
    return;
  }

  if (!bypass_suc) {
    if (phase_ != ManagerPhase::MOUNTED || active_tool_id_ != "suction_evs01") {
      fill_resp(
        false,
        "Cross-tool interlock: active_tool_id='" + active_tool_id_ + "' (requires suction_evs01)");
      return;
    }
    if (!quicklink_driver_->state().locked || !quicklink_driver_->state().power_on) {
      fill_resp(false, "Safety interlock: QuickLink must be locked and powered ON");
      return;
    }
  } else {
    RCLCPP_WARN(
      this->get_logger(), "[TEMP_BENCH_BYPASS] Bypassing suction interlock for action='%s'",
      req.action.c_str());
  }

  const int target_pct = static_cast<int>(std::llround(req.value));
  const int min_pct = static_cast<int>(std::llround(req.aux_value));
  const int timeout_100ms = static_cast<int>(std::llround(req.limit_value));

  DriverResult res;
  if (req.action == "suck") {
    res = suction_driver_->suck(target_pct, min_pct, timeout_100ms, req.wait_done);
  } else if (req.action == "release") {
    res = suction_driver_->release();
  } else if (req.action == "stop") {
    res = suction_driver_->stop();
  } else if (req.action == "enable") {
    res = suction_driver_->initialize_after_power_on();
  } else if (req.action == "clear_fault") {
    res = suction_driver_->clear_fault();
  } else {
    res = DriverResult::failure("Unknown suction action: " + req.action);
  }

  publish_state_locked();
  fill_resp(res.ok, res.message);
}

void ToolManagerNode::handle_gripper_action_locked(
  const rm_screw_interfaces::srv::ToolControl::Request & req,
  rm_screw_interfaces::srv::ToolControl::Response & resp)
{
  const auto fill_resp = [&](bool ok, const std::string & msg) {
    const auto st = gripper_driver_->state();
    resp.success = ok;
    resp.state_name = st.state_name;
    resp.error_code = st.alarm_code;
    resp.state = build_state_msg_locked();
    resp.message = msg;
  };

  const bool bypass_grp = bench_bypass_interlocks_.load();  // [TEMP_BENCH_BYPASS]
  if (req.action == "status") {
    if (!bypass_grp && (active_tool_id_ != "gripper_90d" || !quicklink_driver_->state().power_on)) {
      fill_resp(false, "Gripper is not currently mounted/powered");
      return;
    }
    const auto r = gripper_driver_->poll_status();
    publish_state_locked();
    fill_resp(r.ok, r.message);
    return;
  }

  if (!bypass_grp) {
    if (phase_ != ManagerPhase::MOUNTED || active_tool_id_ != "gripper_90d") {
      fill_resp(
        false,
        "Cross-tool interlock: active_tool_id='" + active_tool_id_ + "' (requires gripper_90d)");
      return;
    }
    if (!quicklink_driver_->state().locked || !quicklink_driver_->state().power_on) {
      fill_resp(false, "Safety interlock: QuickLink must be locked and powered ON");
      return;
    }
  } else {
    RCLCPP_WARN(
      this->get_logger(), "[TEMP_BENCH_BYPASS] Bypassing gripper interlock for action='%s'",
      req.action.c_str());
  }

  const int speed_pct = static_cast<int>(std::llround(req.aux_value));
  const int force_pct = static_cast<int>(std::llround(req.limit_value));

  DriverResult res;
  if (req.action == "grasp") {
    const int grasp_force_pct =
      static_cast<int>(std::llround(req.value > 0.0 ? req.value : req.limit_value));
    res = gripper_driver_->grasp_with_force(
      grasp_force_pct, speed_pct, -1.0, -1.0, req.wait_done);
  } else if (req.action == "move") {
    res = gripper_driver_->move_to(req.value, speed_pct, force_pct, req.wait_done);
  } else if (req.action == "open") {
    res = gripper_driver_->open(speed_pct, force_pct, req.wait_done);
  } else if (req.action == "close") {
    res = gripper_driver_->close(speed_pct, force_pct, req.wait_done);
  } else if (req.action == "enable") {
    res = gripper_driver_->enable(true);
  } else if (req.action == "disable") {
    res = gripper_driver_->enable(false);
  } else if (req.action == "clear_alarm") {
    res = gripper_driver_->clear_alarm();
  } else if (req.action == "init") {
    res = gripper_driver_->initialize_after_power_on();
  } else {
    res = DriverResult::failure("Unknown gripper action: " + req.action);
  }

  publish_state_locked();
  fill_resp(res.ok, res.message);
  if (gripper_driver_->state().empty_grasp && req.action == "grasp") {
    resp.state_name = "EMPTY_GRASP";
    resp.error_code = -10;
  }
}

void ToolManagerNode::handle_screwdriver_action_locked(
  const rm_screw_interfaces::srv::ToolControl::Request & req,
  rm_screw_interfaces::srv::ToolControl::Response & resp)
{
  const auto fill_resp = [&](bool ok, const std::string & msg) {
    const auto st = screwdriver_driver_->state();
    resp.success = ok;
    resp.state_name = st.state_name;
    resp.error_code = 0;
    resp.state = build_state_msg_locked();
    resp.message = msg;
  };

  const bool bypass_scr = bench_bypass_interlocks_.load() || screwdriver_bench_mode_.load();  // [TEMP_BENCH_BYPASS]
  if (req.action == "status") {
    if (!bypass_scr && (active_tool_id_ != "screwdriver" || !quicklink_driver_->state().power_on)) {
      fill_resp(false, "Screwdriver is not currently mounted/powered");
      return;
    }
    const auto r = screwdriver_driver_->poll_status();
    publish_state_locked();
    fill_resp(r.ok, r.message);
    return;
  }

  if (!bypass_scr) {
    if (phase_ != ManagerPhase::MOUNTED || active_tool_id_ != "screwdriver") {
      fill_resp(
        false,
        "Cross-tool interlock: active_tool_id='" + active_tool_id_ + "' (requires screwdriver)");
      return;
    }
    if (!quicklink_driver_->state().locked || !quicklink_driver_->state().power_on) {
      fill_resp(false, "Safety interlock: QuickLink must be locked and powered ON");
      return;
    }
  } else {
    RCLCPP_WARN(
      this->get_logger(), "[TEMP_BENCH_BYPASS] Bypassing screwdriver interlock for action='%s'",
      req.action.c_str());
  }

  // ESP32 backend: NEXT establishes the feed state, then the Jetson-controlled
  // delay separates feeding from the independent ROTATE flag.
  const auto feed_and_rotate = [&]() -> DriverResult {
    const auto next_res = screwdriver_driver_->next_cycle();
    if (!next_res.ok) {
      return next_res;
    }
    const double delay_s = std::max(0.0, cfg_.screwdriver.feed_to_rotate_delay_s);
    if (delay_s > 0.0) {
      std::this_thread::sleep_for(std::chrono::duration<double>(delay_s));
    }
    const auto rotate_res = screwdriver_driver_->rotate();
    if (!rotate_res.ok) {
      return rotate_res;
    }
    return DriverResult::success("NEXT + ROTATE completed");
  };

  DriverResult res;
  if (req.action == "next") {
    res = feed_and_rotate();
  } else if (req.action == "feed") {
    res = screwdriver_driver_->next_cycle();
  } else if (req.action == "rotate") {
    res = screwdriver_driver_->rotate();
  } else if (req.action == "start") {
    if (screwdriver_driver_->uses_external_link()) {
      res = feed_and_rotate();
    } else {
      res = screwdriver_driver_->start(req.value, false);
    }
  } else if (req.action == "reverse") {
    if (screwdriver_driver_->uses_external_link()) {
      res = DriverResult::failure("Reverse is not supported by the ESP32 screwdriver backend");
    } else {
      res = screwdriver_driver_->start(req.value, true);
    }
  } else if (req.action == "stop") {
    res = screwdriver_driver_->stop();
  } else {
    res = DriverResult::failure("Unknown screwdriver action: " + req.action);
  }

  publish_state_locked();
  fill_resp(res.ok, res.message);
}

bool ToolManagerNode::scan_and_activate_mounted_tool_locked(
  bool already_powered, std::string & detected_tool, std::string & detail_msg)
{
  detected_tool.clear();
  if (!already_powered) {
    tool_power_on_time_ = std::chrono::steady_clock::now();
    has_tool_power_on_time_ = true;
    if (cfg_.bus.power_on_boot_delay_ms > 0) {
      std::this_thread::sleep_for(std::chrono::milliseconds(cfg_.bus.power_on_boot_delay_ms));
    }
  }

  suction_driver_->mark_offline();
  gripper_driver_->mark_offline();
  screwdriver_driver_->mark_offline();

  // 1) Probe suction EVS01 (RS485 ID=9)
  if (suction_driver_->poll_status().ok) {
    const auto init_res = suction_driver_->initialize_after_power_on();
    if (init_res.ok) {
      detected_tool = "suction_evs01";
      detail_msg = "Detected suction_evs01 (RS485 ID=" + std::to_string(cfg_.suction.slave_id) + ")";
      return true;
    }
  }

  // 2) Probe gripper CTAG2F90-D (RS485 ID=1), allowing ~2s power-on self-calibration if newly powered
  bool grp_online = gripper_driver_->poll_status().ok;
  if (!grp_online && !already_powered && has_tool_power_on_time_ &&
      cfg_.gripper.power_on_calibration_ms > 0)
  {
    const auto deadline =
      tool_power_on_time_ + std::chrono::milliseconds(cfg_.gripper.power_on_calibration_ms);
    while (!grp_online && std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(std::chrono::milliseconds(250));
      grp_online = gripper_driver_->poll_status().ok;
    }
  }
  if (grp_online) {
    const auto init_res = gripper_driver_->initialize_after_power_on();
    if (init_res.ok) {
      detected_tool = "gripper_90d";
      detail_msg = "Detected gripper_90d (RS485 ID=" + std::to_string(cfg_.gripper.slave_id) + ")";
      return true;
    }
  }

  // 3) Probe screwdriver (ESP32 USB serial or mock Modbus relay) after RS485 tools are silent
  if (screwdriver_driver_->poll_status().ok) {
    const auto init_res = screwdriver_driver_->stop();
    if (init_res.ok) {
      detected_tool = "screwdriver";
      detail_msg = "Detected screwdriver (RS485 suction/gripper silent, screwdriver link online)";
      return true;
    }
  }

  detail_msg =
    "No known tool responded (probed suction ID=" + std::to_string(cfg_.suction.slave_id) +
    ", gripper ID=" + std::to_string(cfg_.gripper.slave_id) + ", screwdriver)";
  return false;
}

void ToolManagerNode::on_heartbeat_timer()
{
  std::string sync_profile_to_emit;
  {
    std::unique_lock<std::mutex> lock(manager_mutex_, std::try_to_lock);
    if (!lock.owns_lock() || phase_ == ManagerPhase::SWITCHING) {
      return;
    }

    if (!bus_initialized_) {
      const auto init_res = bus_->initialize();
      if (!init_res.ok) {
        ++consecutive_hb_failures_;
        if (consecutive_hb_failures_ >= cfg_.bus.heartbeat_fail_threshold) {
          state_valid_ = false;
        }
        publish_state_locked();
        return;
      }
      bus_initialized_ = true;
    }

    const auto ql_res = quicklink_driver_->poll_status();
    bool tick_ok = ql_res.ok;

    const bool scr_bench = screwdriver_bench_mode_.load();  // [TEMP_BENCH_BYPASS]
    if (!ql_res.ok) {
      quicklink_driver_->mark_offline();
      suction_driver_->mark_offline();
      gripper_driver_->mark_offline();
      if (!scr_bench) {
        screwdriver_driver_->mark_offline();
      }
    } else {
      const auto ql = quicklink_driver_->state();
      const bool ql_ready = ql.locked && ql.power_on && (!ql.is_v1_1 || ql.lock_detail == 1);
      if (!ql.locked) {
        last_ql_ready_for_scan_ = false;
        suction_driver_->mark_offline();
        gripper_driver_->mark_offline();
        if (!scr_bench) {
          screwdriver_driver_->mark_offline();
        }
        if (active_tool_id_ != "empty_quicklink") {
          active_tool_id_ = "empty_quicklink";
          phase_ = ManagerPhase::IDLE_UNMOUNTED;
          sync_profile_to_emit = "empty_quicklink";
        }
      } else if (ql_ready && !last_ql_ready_for_scan_ &&
                 phase_ == ManagerPhase::IDLE_UNMOUNTED &&
                 active_tool_id_ == "empty_quicklink")
      {
        last_ql_ready_for_scan_ = true;
        std::string detected_tool;
        std::string detail_msg;
        if (scan_and_activate_mounted_tool_locked(true, detected_tool, detail_msg)) {
          active_tool_id_ = detected_tool;
          phase_ = ManagerPhase::MOUNTED;
          consecutive_hb_failures_ = 0;
          state_valid_ = true;
          sync_profile_to_emit = active_tool_id_;
          RCLCPP_INFO(
            this->get_logger(),
            "Auto-detected mounted tool on lock/startup: %s (%s)",
            active_tool_id_.c_str(), detail_msg.c_str());
        } else {
          RCLCPP_WARN(
            this->get_logger(),
            "QuickLink locked+powered on startup/edge, but auto-scan found no tool: %s",
            detail_msg.c_str());
        }
      } else if (phase_ == ManagerPhase::MOUNTED && ql.locked && ql.power_on) {
        // Poll ONLY the currently mounted tool; NEVER poll unmounted tools.
        if (active_tool_id_ == "suction_evs01") {
          tick_ok = suction_driver_->poll_status().ok;
        } else if (active_tool_id_ == "gripper_90d") {
          const bool in_cal_grace = has_tool_power_on_time_ &&
            std::chrono::duration_cast<std::chrono::milliseconds>(
              std::chrono::steady_clock::now() - tool_power_on_time_).count() <
            cfg_.gripper.power_on_calibration_ms;
          tick_ok = gripper_driver_->poll_status().ok || in_cal_grace;
        } else if (active_tool_id_ == "screwdriver") {
          std::string wd_msg;
          if (screwdriver_driver_->check_watchdog(&wd_msg)) {
            RCLCPP_INFO(this->get_logger(), "%s", wd_msg.c_str());
          }
          tick_ok = screwdriver_driver_->poll_status().ok;
        }
      } else {
        suction_driver_->mark_offline();
        gripper_driver_->mark_offline();
        if (!scr_bench) {
          screwdriver_driver_->mark_offline();
        }
      }
    }
    if (scr_bench && !(phase_ == ManagerPhase::MOUNTED && active_tool_id_ == "screwdriver" && ql_res.ok)) {
      std::string wd_msg;
      if (screwdriver_driver_->check_watchdog(&wd_msg)) {
        RCLCPP_INFO(this->get_logger(), "%s", wd_msg.c_str());
      }
      (void)screwdriver_driver_->poll_status();
    }

    if (tick_ok) {
      consecutive_hb_failures_ = 0;
      state_valid_ = true;
    } else {
      ++consecutive_hb_failures_;
      if (consecutive_hb_failures_ >= cfg_.bus.heartbeat_fail_threshold) {
        state_valid_ = false;
        if (active_tool_id_ == "suction_evs01") {
          suction_driver_->mark_offline();
        } else if (active_tool_id_ == "gripper_90d") {
          gripper_driver_->mark_offline();
        } else if (active_tool_id_ == "screwdriver") {
          screwdriver_driver_->mark_offline();
        }
      }
    }

    publish_state_locked();
  }  // release manager_mutex_ BEFORE firing async cross-module sync

  if (!sync_profile_to_emit.empty()) {
    trigger_cross_module_sync(sync_profile_to_emit);
  }
}

rm_screw_interfaces::msg::ToolSystemState ToolManagerNode::build_state_msg_locked() const
{
  rm_screw_interfaces::msg::ToolSystemState msg;
  msg.header.stamp = this->now();
  msg.header.frame_id = "tool0";
  msg.active_tool_id = active_tool_id_;

  const auto ql = quicklink_driver_->state();
  msg.quicklink_locked = ql.locked;
  msg.quicklink_power_on = ql.power_on;

  const auto suc = suction_driver_->state();
  const auto grp = gripper_driver_->state();
  const auto scr = screwdriver_driver_->state();

  msg.suction_vacuum_kpa =
    (state_valid_ && active_tool_id_ == "suction_evs01" && suc.online) ? suc.vacuum_kpa : kNaN;
  msg.suction_attached =
    (state_valid_ && active_tool_id_ == "suction_evs01" && suc.online) ? suc.attached : false;

  msg.gripper_position =
    (state_valid_ && active_tool_id_ == "gripper_90d" && grp.online) ? grp.position_mm : kNaN;
  msg.gripper_grasped =
    (state_valid_ && active_tool_id_ == "gripper_90d" && grp.online) ? grp.grasped : false;

  // [TEMP_BENCH_BYPASS] Expose standalone ESP32 telemetry when bench bypass is enabled.
  const bool screwdriver_valid =
    (state_valid_ && active_tool_id_ == "screwdriver" && scr.online) ||
    ((screwdriver_bench_mode_.load() || bench_bypass_interlocks_.load()) && scr.online);
  msg.screwdriver_running = screwdriver_valid ? scr.running : false;
  msg.screwdriver_phase = screwdriver_valid ? scr.state_name : "OFFLINE";
  msg.screwdriver_torque = screwdriver_valid ? scr.torque_reached : false;
  msg.screwdriver_link_ok = screwdriver_valid ? scr.link_ok : false;

  msg.state_valid = state_valid_;
  return msg;
}

void ToolManagerNode::publish_state_locked()
{
  if (!pub_state_) {
    return;
  }
  pub_state_->publish(build_state_msg_locked());
  published_state_count_.fetch_add(1);
}

void ToolManagerNode::trigger_cross_module_sync(const std::string & tool_profile)
{
  if (recorder_client_ && cfg_.cross_module_sync.enable_recorder_sync) {
    if (recorder_client_->service_is_ready()) {
      auto req = std::make_shared<rm_screw_interfaces::srv::SetToolProfile::Request>();
      req->tool_profile = tool_profile;
      req->reload_yaml = false;
      recorder_client_->async_send_request(
        req,
        [this, tool_profile](
          rclcpp::Client<rm_screw_interfaces::srv::SetToolProfile>::SharedFuture fut) {
          try {
            const auto r = fut.get();
            if (!r->success) {
              RCLCPP_WARN(
                this->get_logger(), "Recorder SetToolProfile('%s') failed: %s",
                tool_profile.c_str(), r->message.c_str());
            } else {
              RCLCPP_INFO(
                this->get_logger(), "Synced recorder gravity profile -> '%s'",
                r->active_tool_profile.c_str());
            }
          } catch (const std::exception & ex) {
            RCLCPP_WARN(this->get_logger(), "Recorder sync exception: %s", ex.what());
          }
        });
    } else {
      RCLCPP_INFO(
        this->get_logger(), "Recorder service %s not ready; skipping gravity profile sync",
        cfg_.cross_module_sync.recorder_service.c_str());
    }
  }

  if (orchestrator_param_client_ && cfg_.cross_module_sync.enable_orchestrator_sync) {
    if (orchestrator_param_client_->service_is_ready()) {
      std::vector<rclcpp::Parameter> params;
      params.emplace_back("tool_profile", tool_profile);
      const auto it = cfg_.tcp_offsets_m.find(tool_profile);
      if (it != cfg_.tcp_offsets_m.end()) {
        params.emplace_back(
          "tcp_offset_xyz",
          std::vector<double>{it->second[0], it->second[1], it->second[2]});
      }
      orchestrator_param_client_->set_parameters(
        params,
        [this, tool_profile](std::shared_future<std::vector<rcl_interfaces::msg::SetParametersResult>> fut) {
          try {
            const auto results = fut.get();
            for (const auto & r : results) {
              if (!r.successful) {
                RCLCPP_WARN(
                  this->get_logger(), "Orchestrator param sync ('%s') rejected: %s",
                  tool_profile.c_str(), r.reason.c_str());
                return;
              }
            }
            RCLCPP_INFO(
              this->get_logger(), "Synced orchestrator tool_profile/tcp_offset_xyz -> '%s'",
              tool_profile.c_str());
          } catch (const std::exception & ex) {
            RCLCPP_WARN(this->get_logger(), "Orchestrator sync exception: %s", ex.what());
          }
        });
    } else {
      RCLCPP_INFO(
        this->get_logger(), "Orchestrator node %s not ready; skipping TCP sync",
        cfg_.cross_module_sync.orchestrator_node.c_str());
    }
  }
}

}  // namespace rm_tool_manager
