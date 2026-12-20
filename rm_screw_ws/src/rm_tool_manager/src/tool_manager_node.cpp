#include "rm_tool_manager/tool_manager_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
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

std::string format_kg(double mass_kg)
{
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%.3f", mass_kg);
  return std::string(buf);
}

class ScopedFlagReset
{
public:
  explicit ScopedFlagReset(std::atomic<bool> & flag) : flag_(flag) {}
  ~ScopedFlagReset() { flag_.store(false); }

private:
  std::atomic<bool> & flag_;
};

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
      if (!cfg_.weight_detection.fallback_explicitly_set) {
        cfg_.auto_scan_allow_screwdriver_fallback = (cfg_.bus.transport_mode == "mock");
      }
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
          if (p.get_name() == "bench_bypass_interlocks") {
            if (p.get_type() != rclcpp::ParameterType::PARAMETER_BOOL) {
              res.successful = false;
              res.reason = "bench_bypass_interlocks must be bool";
              return res;
            }
          } else if (p.get_name() == "screwdriver_bench_mode") {
            if (p.get_type() != rclcpp::ParameterType::PARAMETER_BOOL) {
              res.successful = false;
              res.reason = "screwdriver_bench_mode must be bool";
              return res;
            }
          } else {
            res.successful = false;
            res.reason =
              "Parameter '" + p.get_name() + "' is read-only after startup";
            return res;
          }
        }
        for (const auto & p : params) {
          if (p.get_name() == "bench_bypass_interlocks") {
            bench_bypass_interlocks_.store(p.as_bool());
            RCLCPP_WARN(
              this->get_logger(),
              "[TEMP_BENCH_BYPASS] bench_bypass_interlocks -> %s",
              p.as_bool() ? "TRUE (INTERLOCKS BYPASSED!)" : "false (normal)");
          } else if (p.get_name() == "screwdriver_bench_mode") {
            screwdriver_bench_mode_.store(p.as_bool());
            RCLCPP_WARN(
              this->get_logger(),
              "[TEMP_BENCH_BYPASS] screwdriver_bench_mode -> %s",
              p.as_bool() ? "TRUE (SCREWDRIVER INTERLOCKS BYPASSED!)" : "false (normal)");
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
    opts.min_frame_gap_ms = cfg_.bus.min_frame_gap_ms;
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

  // Defer rm_driver bus initialization out of the constructor until the executor spins,
  // because subscription result callbacks cannot run before executor.spin().
  if (injected_transport || cfg_.bus.transport_mode != "rm_driver") {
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
  } else {
    bus_initialized_ = false;
    state_valid_ = false;
    RCLCPP_INFO(
      this->get_logger(),
      "Deferring rm_driver bus initialization until first heartbeat/service tick");
  }

  pub_state_ = this->create_publisher<rm_screw_interfaces::msg::ToolSystemState>(
    "/tool_manager/state", rclcpp::QoS(10));

  if (cfg_.weight_detection.enabled && !cfg_.weight_detection.force_topic.empty()) {
    rclcpp::SubscriptionOptions force_opts;
    force_opts.callback_group = sync_cb_group_;
    sub_six_force_ = this->create_subscription<rm_ros_interfaces::msg::Sixforce>(
      cfg_.weight_detection.force_topic,
      rclcpp::SensorDataQoS(),
      std::bind(&ToolManagerNode::on_six_force, this, std::placeholders::_1),
      force_opts);
  }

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
  if (cfg_.cross_module_sync.enable_spacemouse_sync) {
    spacemouse_param_client_ = std::make_shared<rclcpp::AsyncParametersClient>(
      this, cfg_.cross_module_sync.spacemouse_node,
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
    "tool_manager_node started (service=/tool_manager/control, transport=%s, controller_type=%d, "
    "min_gap=%dms, heartbeat=%.1fHz, weight_det=%s)",
    transport_->backend_name().c_str(),
    cfg_.bus.controller_type,
    cfg_.bus.min_frame_gap_ms,
    hb_hz,
    cfg_.weight_detection.enabled ? "on" : "off");
}

bool ToolManagerNode::is_mountable_tool(const std::string & tool_id)
{
  return tool_id == "suction_evs01" || tool_id == "gripper_90d" || tool_id == "screwdriver";
}

bool ToolManagerNode::is_emergency_cancel_request(
  const rm_screw_interfaces::srv::ToolControl::Request & req)
{
  return (req.target == "screwdriver" && req.action == "stop") ||
         (req.target == "suction" && req.action == "stop") ||
         (req.target == "quicklink" && req.action == "power_off");
}

bool ToolManagerNode::is_long_op_request(
  const rm_screw_interfaces::srv::ToolControl::Request & req)
{
  if (req.target == "quicklink") {
    return req.action == "mount" || req.action == "lock" || req.action == "power_on" ||
           req.action == "scan" || req.action == "detect";
  }
  if (req.target == "suction") {
    return req.action == "suck" && req.wait_done;
  }
  if (req.target == "gripper") {
    return (req.action == "grasp" || req.action == "move" || req.action == "open" ||
            req.action == "close") &&
           req.wait_done;
  }
  if (req.target == "screwdriver") {
    return req.action == "next" || req.action == "start";
  }
  return false;
}

void ToolManagerNode::on_six_force(const rm_ros_interfaces::msg::Sixforce::SharedPtr msg)
{
  if (!msg) {
    return;
  }
  if (!std::isfinite(msg->force_fx) || !std::isfinite(msg->force_fy) ||
      !std::isfinite(msg->force_fz))
  {
    return;
  }
  const size_t max_window = static_cast<size_t>(std::max(1, cfg_.weight_detection.sample_window_size));
  std::lock_guard<std::mutex> lock(force_mutex_);
  force_samples_.push_back(ForceSample{
    std::chrono::steady_clock::now(),
    static_cast<double>(msg->force_fx),
    static_cast<double>(msg->force_fy),
    static_cast<double>(msg->force_fz),
  });
  while (force_samples_.size() > max_window) {
    force_samples_.pop_front();
  }
}

WeightEstimate ToolManagerNode::estimate_mounted_weight() const
{
  WeightEstimate est;
  if (!cfg_.weight_detection.enabled) {
    return est;
  }
  const double g = cfg_.weight_detection.gravity_mps2;
  if (!std::isfinite(g) || g <= 1e-6) {
    return est;
  }
  const auto max_age =
    std::chrono::milliseconds(std::max(1, cfg_.weight_detection.max_sample_age_ms));
  const auto now = std::chrono::steady_clock::now();

  double sum_fx = 0.0;
  double sum_fy = 0.0;
  double sum_fz = 0.0;
  size_t count = 0;
  double newest_age_ms = 0.0;

  {
    std::lock_guard<std::mutex> lock(force_mutex_);
    if (force_samples_.empty()) {
      return est;
    }
    const auto newest_age = now - force_samples_.back().stamp;
    if (newest_age > max_age) {
      return est;
    }
    newest_age_ms = std::chrono::duration<double, std::milli>(newest_age).count();
    for (const auto & s : force_samples_) {
      if (now - s.stamp <= max_age) {
        sum_fx += s.fx;
        sum_fy += s.fy;
        sum_fz += s.fz;
        ++count;
      }
    }
  }

  if (count == 0) {
    return est;
  }
  const double fx = sum_fx / static_cast<double>(count);
  const double fy = sum_fy / static_cast<double>(count);
  const double fz = sum_fz / static_cast<double>(count);
  const double dx = fx - cfg_.weight_detection.sensor_force_bias_n[0];
  const double dy = fy - cfg_.weight_detection.sensor_force_bias_n[1];
  const double dz = fz - cfg_.weight_detection.sensor_force_bias_n[2];
  const double mass_kg = std::sqrt(dx * dx + dy * dy + dz * dz) / g;

  est.available = true;
  est.mass_kg = mass_kg;
  est.age_ms = newest_age_ms;
  est.sample_count = count;
  est.band = "unknown";

  for (const auto & kv : cfg_.weight_detection.mass_bands_kg) {
    const double lo = kv.second[0];
    const double hi = kv.second[1];
    if (mass_kg >= lo && mass_kg <= hi) {
      est.band = kv.first;
      break;
    }
  }
  return est;
}

bool ToolManagerNode::effective_fallback_without_force() const
{
  if (cfg_.weight_detection.fallback_explicitly_set) {
    return cfg_.weight_detection.fallback_without_force_telemetry;
  }
  return cfg_.auto_scan_allow_screwdriver_fallback || (cfg_.bus.transport_mode == "mock");
}

bool ToolManagerNode::interruptible_sleep_ms(int total_ms) const
{
  if (total_ms <= 0) {
    return !op_cancel_requested_.load();
  }
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(total_ms);
  while (true) {
    if (op_cancel_requested_.load()) {
      return false;
    }
    const auto now = std::chrono::steady_clock::now();
    if (now >= deadline) {
      return true;
    }
    const auto rem_ms =
      std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count();
    const int slice_ms = static_cast<int>(std::min<int64_t>(20, std::max<int64_t>(1, rem_ms)));
    std::this_thread::sleep_for(std::chrono::milliseconds(slice_ms));
  }
}

bool ToolManagerNode::wait_bus_idle_interruptible_locked(
  std::unique_lock<std::mutex> & lock, int max_wait_ms) const
{
  if (!transport_ || transport_->backend_name() != "rm_driver") {
    return !op_cancel_requested_.load();
  }
  const auto deadline =
    std::chrono::steady_clock::now() + std::chrono::milliseconds(std::max(1, max_wait_ms));
  while (true) {
    if (op_cancel_requested_.load()) {
      return false;
    }
    const auto now = std::chrono::steady_clock::now();
    if (now >= deadline) {
      return true;
    }
    const auto rem_ms =
      std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count();
    const int slice_ms = static_cast<int>(std::min<int64_t>(50, std::max<int64_t>(1, rem_ms)));
    lock.unlock();
    const bool idle = bus_->wait_idle(slice_ms);
    lock.lock();
    if (op_cancel_requested_.load()) {
      return false;
    }
    if (idle) {
      return true;
    }
  }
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
  const bool is_cancel = is_emergency_cancel_request(*req);
  const bool is_long = is_long_op_request(*req);

  if (is_cancel) {
    op_cancel_requested_.store(true);
  }

  std::unique_ptr<ScopedFlagReset> long_op_guard;
  if (is_long) {
    bool expected = false;
    if (!long_op_in_progress_.compare_exchange_strong(expected, true)) {
      std::lock_guard<std::mutex> lock(manager_mutex_);
      resp->success = false;
      resp->state_name = "BUSY";
      resp->error_code = -2;
      resp->state = build_state_msg_locked();
      resp->message = "Busy: another tool operation is currently in progress";
      return;
    }
    op_cancel_requested_.store(false);
    long_op_guard = std::make_unique<ScopedFlagReset>(long_op_in_progress_);
  } else if (!is_cancel && req->action != "status" && long_op_in_progress_.load()) {
    std::lock_guard<std::mutex> lock(manager_mutex_);
    resp->success = false;
    resp->state_name = "BUSY";
    resp->error_code = -2;
    resp->state = build_state_msg_locked();
    resp->message = "Busy: another tool operation is currently in progress";
    return;
  }

  std::string sync_profile_to_emit;
  {
    std::unique_lock<std::mutex> lock(manager_mutex_);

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
      sync_profile_to_emit = handle_quicklink_action_locked(lock, *req, *resp);
    } else if (req->target == "suction") {
      handle_suction_action_locked(lock, *req, *resp);
    } else if (req->target == "gripper") {
      handle_gripper_action_locked(lock, *req, *resp);
    } else if (req->target == "screwdriver") {
      handle_screwdriver_action_locked(lock, *req, *resp);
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
    set_desired_sync_profile(sync_profile_to_emit);
    trigger_cross_module_sync(sync_profile_to_emit);
  }
}

std::string ToolManagerNode::handle_quicklink_action_locked(
  std::unique_lock<std::mutex> & lock,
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
  has_next_hb_probe_time_ = false;
  if (!state_valid_ && transport_ && transport_->backend_name() == "rm_driver") {
    const auto now = std::chrono::steady_clock::now();
    if (!has_last_bus_reset_time_ || (now - last_bus_reset_time_) >= std::chrono::seconds(3)) {
      RCLCPP_WARN(
        this->get_logger(),
        "QuickLink action '%s' requested while RS485 offline; attempting bus reset first",
        act.c_str());
      (void)bus_->reset_bus();
      last_bus_reset_time_ = std::chrono::steady_clock::now();
      has_last_bus_reset_time_ = true;
    }
  }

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
      clear_retry_scan_locked();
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

    clear_retry_scan_locked();
    phase_ = ManagerPhase::SWITCHING;
    std::string detected_tool;
    std::string detail_msg;
    const bool ok = scan_and_activate_mounted_tool_locked(lock, true, detected_tool, detail_msg);
    last_ql_ready_for_scan_ = true;
    if (ok) {
      clear_retry_scan_locked();
      active_tool_id_ = detected_tool;
      phase_ = ManagerPhase::MOUNTED;
      consecutive_hb_failures_ = 0;
      state_valid_ = true;
      sync_profile = active_tool_id_;
      publish_state_locked();
      fill_ql(true, "Scan detected " + active_tool_id_ + " (" + detail_msg + ")");
      return sync_profile;
    }
    if (active_tool_id_ != "empty_quicklink") {
      active_tool_id_ = "empty_quicklink";
      sync_profile = "empty_quicklink";
    }
    phase_ = ManagerPhase::IDLE_UNMOUNTED;
    std::string retry_note;
    if (!op_cancel_requested_.load() && cfg_.bus.auto_scan_retry_delay_ms > 0) {
      schedule_retry_scan_locked(/*rollback_power_on_fail=*/false);
      retry_note = "; keeping 24V power ON and retrying in " +
        std::to_string(cfg_.bus.auto_scan_retry_delay_ms) + " ms";
    }
    publish_state_locked();
    fill_ql(false, "Scan failed: " + detail_msg + retry_note);
    return sync_profile;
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

    // ESP32 is USB-powered continuously; confirm relay is stopped before locking QuickLink.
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

    clear_retry_scan_locked();
    const bool was_already_powered =
      quicklink_driver_->state().locked && quicklink_driver_->state().power_on;
    phase_ = ManagerPhase::SWITCHING;

    // 1. Lock and verify (including V1.1 0x0005 == 1 dual-sensor verification)
    const auto lock_res = quicklink_driver_->lock();
    if (!lock_res.ok) {
      phase_ = ManagerPhase::IDLE_UNMOUNTED;
      last_ql_ready_for_scan_ = false;
      clear_retry_scan_locked();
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
        clear_retry_scan_locked();
        publish_state_locked();
        fill_ql(false, pwr_res.message);
        return "";
      }
    }

    if (auto_detect) {
      clear_retry_scan_locked();
      std::string detected_tool;
      std::string detail_msg;
      const bool detected = scan_and_activate_mounted_tool_locked(
        lock, was_already_powered, detected_tool, detail_msg);
      if (!detected) {
        suction_driver_->mark_offline();
        gripper_driver_->mark_offline();
        screwdriver_driver_->mark_offline();
        active_tool_id_ = "empty_quicklink";
        phase_ = ManagerPhase::IDLE_UNMOUNTED;
        if (!op_cancel_requested_.load() && cfg_.bus.auto_scan_retry_delay_ms > 0) {
          // Keep 24V power ON so the 2nd scan 5s later can still reach the tool.
          last_ql_ready_for_scan_ = true;
          schedule_retry_scan_locked(/*rollback_power_on_fail=*/true, /*explicit_tool=*/"");
          publish_state_locked();
          fill_ql(
            false,
            "Auto-mount 1st scan failed (" + detail_msg +
              "); keeping 24V power ON and retrying in " +
              std::to_string(cfg_.bus.auto_scan_retry_delay_ms) + " ms");
          return "";
        }
        const auto rb_res = quicklink_driver_->set_power(false);
        std::string rb_note = rb_res.ok
          ? "; rolled back tool power OFF"
          : ("; WARNING rollback power OFF failed: " + rb_res.message);
        if (!rb_res.ok) {
          RCLCPP_ERROR(
            this->get_logger(), "Auto-mount rollback set_power(false) failed: %s",
            rb_res.message.c_str());
        }
        last_ql_ready_for_scan_ = false;
        clear_retry_scan_locked();
        publish_state_locked();
        fill_ql(false, "Auto-mount scan failed: " + detail_msg + rb_note);
        return "";
      }

      clear_retry_scan_locked();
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

    // 3. Record power-on timestamp & wait for downstream tool MCU boot (interruptible)
    tool_power_on_time_ = std::chrono::steady_clock::now();
    has_tool_power_on_time_ = true;
    if (cfg_.bus.power_on_boot_delay_ms > 0) {
      bool completed = true;
      lock.unlock();
      completed = interruptible_sleep_ms(cfg_.bus.power_on_boot_delay_ms);
      lock.lock();
      if (!completed) {
        const auto rb_res = quicklink_driver_->set_power(false);
        if (!rb_res.ok) {
          RCLCPP_ERROR(
            this->get_logger(), "Cancelled mount rollback set_power(false) failed: %s",
            rb_res.message.c_str());
        }
        phase_ = ManagerPhase::IDLE_UNMOUNTED;
        last_ql_ready_for_scan_ = false;
        clear_retry_scan_locked();
        publish_state_locked();
        fill_ql(false, "Mount cancelled during tool boot delay");
        return "";
      }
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
      suction_driver_->mark_offline();
      gripper_driver_->mark_offline();
      screwdriver_driver_->mark_offline();
      active_tool_id_ = "empty_quicklink";
      phase_ = ManagerPhase::IDLE_UNMOUNTED;
      if (!op_cancel_requested_.load() && cfg_.bus.auto_scan_retry_delay_ms > 0) {
        // Keep 24V power ON so the 2nd init attempt 5s later can still reach the tool.
        last_ql_ready_for_scan_ = true;
        schedule_retry_scan_locked(/*rollback_power_on_fail=*/true, /*explicit_tool=*/req.tool_profile);
        publish_state_locked();
        fill_ql(
          false,
          "Mount 1st init failed (" + init_tool_res.message +
            "); keeping 24V power ON and retrying in " +
            std::to_string(cfg_.bus.auto_scan_retry_delay_ms) + " ms");
        return "";
      }
      const auto rb_res = quicklink_driver_->set_power(false);
      std::string rb_note = rb_res.ok
        ? "; rolled back tool power OFF"
        : ("; WARNING rollback power OFF failed: " + rb_res.message);
      if (!rb_res.ok) {
        RCLCPP_ERROR(
          this->get_logger(), "Mount rollback set_power(false) failed: %s",
          rb_res.message.c_str());
      }
      last_ql_ready_for_scan_ = false;
      clear_retry_scan_locked();
      publish_state_locked();
      fill_ql(
        false,
        "Mount failed during tool init (" + init_tool_res.message + ")" + rb_note);
      return "";
    }

    clear_retry_scan_locked();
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
      const auto s_stop = suction_driver_->stop();
      if (!s_stop.ok) {
        RCLCPP_WARN(
          this->get_logger(), "Suction stop before unmount failed (proceeding to power_off): %s",
          s_stop.message.c_str());
      }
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

    // Explicitly cut QuickLink tool-side 24V and verify 0x0001 == 0 before unlock.
    // NOTE: screwdriver_bench_mode_ NEVER bypasses QuickLink anti-hot-plug!
    const auto pwr_off_res = quicklink_driver_->set_power(false);
    if (!pwr_off_res.ok) {
      if (bench_bypass_interlocks_.load()) {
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
    } else {
      last_ql_ready_for_scan_ = false;
      clear_retry_scan_locked();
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
    clear_retry_scan_locked();
    consecutive_hb_failures_ = 0;
    state_valid_ = true;
    publish_state_locked();
    sync_profile = "empty_quicklink";
    fill_ql(true, "Safe unmount complete (power OFF verified + unlocked)");
    return sync_profile;
  }

  if (act == "lock") {
    // Check ESP32 stop if screwdriver is active/online and not bypassed.
    if (screwdriver_driver_->uses_external_link() &&
        (active_tool_id_ == "screwdriver" || screwdriver_driver_->poll_status().ok))
    {
      const auto pre_stop = screwdriver_driver_->stop();
      if (!pre_stop.ok && !screwdriver_bench_mode_.load() && !bench_bypass_interlocks_.load()) {
        fill_ql(
          false,
          "Lock aborted: screwdriver ESP32 STOP not confirmed (" + pre_stop.message + ")");
        return "";
      }
    }

    const bool was_powered =
      quicklink_driver_->state().locked && quicklink_driver_->state().power_on;
    phase_ = ManagerPhase::SWITCHING;
    const auto res = quicklink_driver_->lock();
    const auto ql = quicklink_driver_->state();
    if (res.ok && ql.locked && ql.power_on && (!ql.is_v1_1 || ql.lock_detail == 1)) {
      clear_retry_scan_locked();
      std::string detected_tool;
      std::string detail_msg;
      const bool detected = scan_and_activate_mounted_tool_locked(
        lock, was_powered, detected_tool, detail_msg);
      last_ql_ready_for_scan_ = true;
      if (detected) {
        clear_retry_scan_locked();
        active_tool_id_ = detected_tool;
        phase_ = ManagerPhase::MOUNTED;
        consecutive_hb_failures_ = 0;
        state_valid_ = true;
        sync_profile = active_tool_id_;
        publish_state_locked();
        fill_ql(true, "QuickLink locked; auto-detected " + active_tool_id_ + " (" + detail_msg + ")");
        return sync_profile;
      }
      if (active_tool_id_ != "empty_quicklink") {
        active_tool_id_ = "empty_quicklink";
        sync_profile = "empty_quicklink";
      }
      phase_ = ManagerPhase::IDLE_UNMOUNTED;
      std::string retry_note;
      if (!op_cancel_requested_.load() && cfg_.bus.auto_scan_retry_delay_ms > 0) {
        schedule_retry_scan_locked(/*rollback_power_on_fail=*/false);
        retry_note = "; keeping 24V power ON and retrying in " +
          std::to_string(cfg_.bus.auto_scan_retry_delay_ms) + " ms";
      }
      publish_state_locked();
      fill_ql(true, "QuickLink locked, no known tool detected (" + detail_msg + ")" + retry_note);
      return sync_profile;
    }
    phase_ = (active_tool_id_ == "empty_quicklink") ? ManagerPhase::IDLE_UNMOUNTED : ManagerPhase::MOUNTED;
    if (!ql.locked) {
      last_ql_ready_for_scan_ = false;
      clear_retry_scan_locked();
    }
    publish_state_locked();
    fill_ql(res.ok, res.message);
    return "";
  }

  if (act == "power_off") {
    if (active_tool_id_ == "screwdriver" ||
        (screwdriver_driver_->uses_external_link() && screwdriver_driver_->poll_status().ok))
    {
      const auto s_res = screwdriver_driver_->stop();
      if (!s_res.ok) {
        if (screwdriver_driver_->uses_external_link() &&
            !screwdriver_bench_mode_.load() && !bench_bypass_interlocks_.load())
        {
          publish_state_locked();
          fill_ql(
            false,
            "ABORTED power_off: screwdriver ESP32 STOP not confirmed (" + s_res.message + ")");
          return "";
        }
        RCLCPP_WARN(
          this->get_logger(), "Screwdriver stop before power_off warned: %s",
          s_res.message.c_str());
      }
    } else if (active_tool_id_ == "suction_evs01") {
      const auto s_stop = suction_driver_->stop();
      if (!s_stop.ok) {
        RCLCPP_WARN(
          this->get_logger(), "Suction stop before power_off warned: %s",
          s_stop.message.c_str());
      }
    }
    const auto res = quicklink_driver_->set_power(false);
    if (res.ok) {
      last_ql_ready_for_scan_ = false;
      clear_retry_scan_locked();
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
    if (!res.ok) {
      publish_state_locked();
      fill_ql(false, res.message);
      return "";
    }
    tool_power_on_time_ = std::chrono::steady_clock::now();
    has_tool_power_on_time_ = true;

    if (is_mountable_tool(active_tool_id_)) {
      phase_ = ManagerPhase::SWITCHING;
      if (cfg_.bus.power_on_boot_delay_ms > 0) {
        lock.unlock();
        const bool ok_sleep = interruptible_sleep_ms(cfg_.bus.power_on_boot_delay_ms);
        lock.lock();
        if (!ok_sleep) {
          phase_ = ManagerPhase::MOUNTED;
          publish_state_locked();
          fill_ql(false, "power_on re-init cancelled during boot delay");
          return "";
        }
      }
      DriverResult reinit = DriverResult::success();
      if (active_tool_id_ == "suction_evs01") {
        reinit = suction_driver_->initialize_after_power_on();
      } else if (active_tool_id_ == "gripper_90d") {
        reinit = gripper_driver_->initialize_after_power_on();
      } else if (active_tool_id_ == "screwdriver") {
        reinit = screwdriver_driver_->stop();
      }
      phase_ = ManagerPhase::MOUNTED;
      last_ql_ready_for_scan_ = true;
      clear_retry_scan_locked();
      publish_state_locked();
      fill_ql(
        reinit.ok,
        reinit.ok
          ? ("QuickLink power ON verified; re-initialized " + active_tool_id_)
          : ("QuickLink power ON verified, but re-init failed: " + reinit.message));
      return "";
    }

    last_ql_ready_for_scan_ = false;
    clear_retry_scan_locked();
    publish_state_locked();
    fill_ql(true, res.message);
    return "";
  }

  if (act == "unlock") {
    const auto st = quicklink_driver_->poll_status();
    // NOTE: screwdriver_bench_mode_ NEVER bypasses QuickLink anti-hot-plug!
    if (!bench_bypass_interlocks_.load()) {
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
      clear_retry_scan_locked();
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
  std::unique_lock<std::mutex> & lock,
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
    if (!req.wait_done) {
      res = suction_driver_->suck(target_pct, min_pct, timeout_100ms, false);
    } else {
      res = suction_driver_->suck(target_pct, min_pct, timeout_100ms, false);
      if (res.ok) {
        const int eff_to_100ms = std::clamp(
          timeout_100ms > 0 ? timeout_100ms : cfg_.suction.default_timeout_100ms, 1, 255);
        const auto deadline = std::chrono::steady_clock::now() +
          std::chrono::milliseconds(eff_to_100ms * 100 + 1500);
        while (true) {
          const auto st = suction_driver_->state();
          if (st.attached) {
            res = DriverResult::success(
              "Suction attached (vacuum=" +
              std::to_string(static_cast<int>(std::llround(st.vacuum_kpa))) + " kPa)");
            break;
          }
          if (st.has_fatal_fault()) {
            res = DriverResult::failure(
              "Suction failed/timeout (fault_code=" + std::to_string(st.fault_code) + ")");
            break;
          }
          if (std::chrono::steady_clock::now() >= deadline) {
            res = DriverResult::failure("Suction wait_done timeout (no workpiece attached)");
            break;
          }
          lock.unlock();
          const bool ok_sleep = interruptible_sleep_ms(80);
          lock.lock();
          if (!ok_sleep) {
            res = DriverResult::failure("Suction wait_done cancelled by stop/power_off");
            break;
          }
          const auto p = suction_driver_->poll_status();
          if (!p.ok) {
            res = p;
            break;
          }
        }
      }
    }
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
  std::unique_lock<std::mutex> & lock,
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

  const auto wait_gripper_unlocked = [&](bool is_grasp_mode) -> DriverResult {
    const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::milliseconds(cfg_.gripper.move_timeout_ms);
    if (gripper_driver_->is_ctag2f90d_0400()) {
      lock.unlock();
      const bool ok_init = interruptible_sleep_ms(120);
      lock.lock();
      if (!ok_init) {
        return DriverResult::failure("Gripper wait cancelled by stop/power_off");
      }
    }
    double stable_ref_mm = kNaN;
    auto stable_since = std::chrono::steady_clock::now();
    bool saw_motion = false;
    const int poll_ms = gripper_driver_->is_ctag2f90d_0400() ? 50 : 30;

    while (true) {
      const auto st = gripper_driver_->poll_status();
      if (!st.ok) {
        return st;
      }
      if (gripper_driver_->state().alarm_code != 0) {
        return DriverResult::failure(
          "Gripper alarm bitmask=0x" + std::to_string(gripper_driver_->state().alarm_code));
      }
      if (gripper_driver_->is_motion_settled(
            is_grasp_mode, saw_motion, stable_ref_mm, stable_since))
      {
        return DriverResult::success("Gripper motion settled");
      }
      if (std::chrono::steady_clock::now() >= deadline) {
        return DriverResult::failure("Gripper move timed out waiting for completion");
      }
      lock.unlock();
      const bool ok_sleep = interruptible_sleep_ms(poll_ms);
      lock.lock();
      if (!ok_sleep) {
        return DriverResult::failure("Gripper wait cancelled by stop/power_off");
      }
    }
  };

  DriverResult res;
  if (req.action == "grasp") {
    const int grasp_force_pct =
      static_cast<int>(std::llround(req.value > 0.0 ? req.value : req.limit_value));
    res = gripper_driver_->grasp_with_force(grasp_force_pct, speed_pct, -1.0, -1.0, false);
    if (res.ok && req.wait_done) {
      const auto wait_res = wait_gripper_unlocked(true);
      if (!wait_res.ok) {
        res = wait_res;
      } else {
        res = gripper_driver_->evaluate_grasp_result(grasp_force_pct, -1.0, -1.0);
      }
    }
  } else if (req.action == "move" || req.action == "open" || req.action == "close") {
    if (req.action == "move") {
      res = gripper_driver_->move_to(req.value, speed_pct, force_pct, false);
    } else if (req.action == "open") {
      res = gripper_driver_->open(speed_pct, force_pct, false);
    } else {
      res = gripper_driver_->close(speed_pct, force_pct, false);
    }
    if (res.ok && req.wait_done) {
      const auto wait_res = wait_gripper_unlocked(false);
      if (!wait_res.ok) {
        res = wait_res;
      } else {
        res = DriverResult::success(
          gripper_driver_->state().grasped
            ? "Gripper grasped object (torque reached)"
            : "Gripper reached target position");
      }
    }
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
  std::unique_lock<std::mutex> & lock,
  const rm_screw_interfaces::srv::ToolControl::Request & req,
  rm_screw_interfaces::srv::ToolControl::Response & resp)
{
  const auto fill_resp = [&](bool ok, const std::string & msg) {
    const auto st = screwdriver_driver_->state();
    resp.success = ok;
    resp.state_name = st.state_name;
    resp.error_code = st.fault_code;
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
  // Release manager_mutex_ during the delay so heartbeat keeps publishing and STOP can abort.
  const auto feed_and_rotate = [&]() -> DriverResult {
    const auto next_res = screwdriver_driver_->next_cycle();
    if (!next_res.ok) {
      return next_res;
    }
    const double delay_s = std::max(0.0, cfg_.screwdriver.feed_to_rotate_delay_s);
    const int delay_ms = static_cast<int>(std::llround(delay_s * 1000.0));
    if (delay_ms > 0) {
      lock.unlock();
      const bool completed = interruptible_sleep_ms(delay_ms);
      lock.lock();
      if (!completed) {
        return DriverResult::failure("Screwdriver NEXT+ROTATE cancelled by stop/power_off");
      }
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

void ToolManagerNode::clear_retry_scan_locked()
{
  pending_retry_scan_ = false;
  retry_scan_rollback_power_on_fail_ = false;
  retry_scan_explicit_tool_.clear();
}

void ToolManagerNode::schedule_retry_scan_locked(
  bool rollback_power_on_fail,
  const std::string & explicit_tool)
{
  if (cfg_.bus.auto_scan_retry_delay_ms <= 0) {
    clear_retry_scan_locked();
    return;
  }
  pending_retry_scan_ = true;
  retry_scan_due_time_ =
    std::chrono::steady_clock::now() +
    std::chrono::milliseconds(cfg_.bus.auto_scan_retry_delay_ms);
  retry_scan_rollback_power_on_fail_ = rollback_power_on_fail;
  retry_scan_explicit_tool_ = explicit_tool;
  RCLCPP_INFO(
    this->get_logger(),
    "Keeping 24V tool power ON; scheduled 2nd scan in %d ms (rollback_if_2nd_fails=%s, tool=%s)",
    cfg_.bus.auto_scan_retry_delay_ms,
    rollback_power_on_fail ? "true" : "false",
    explicit_tool.empty() ? "auto" : explicit_tool.c_str());
}

bool ToolManagerNode::scan_and_activate_mounted_tool_locked(
  std::unique_lock<std::mutex> & lock,
  bool already_powered,
  std::string & detected_tool,
  std::string & detail_msg)
{
  detected_tool.clear();
  if (!already_powered) {
    tool_power_on_time_ = std::chrono::steady_clock::now();
    has_tool_power_on_time_ = true;
    if (cfg_.bus.power_on_boot_delay_ms > 0) {
      lock.unlock();
      const bool ok_sleep = interruptible_sleep_ms(cfg_.bus.power_on_boot_delay_ms);
      lock.lock();
      if (!ok_sleep) {
        detail_msg = "Auto-scan cancelled during power-on boot delay";
        return false;
      }
    }
  }

  const WeightEstimate weight = estimate_mounted_weight();
  if (weight.available) {
    RCLCPP_INFO(
      this->get_logger(),
      "Hybrid auto-scan weight estimate: m_est=%.3f kg (band=%s, samples=%zu, age=%.0fms)",
      weight.mass_kg, weight.band.c_str(), weight.sample_count, weight.age_ms);
  }

  // Step 1) Probe RS485 Suction (ID=9).
  // Init ONLY if not already active/enabled so `scan` on active suction does NOT kill vacuum pump!
  // NEVER fall through to gripper/screwdriver if RS485 suction answered!
  if (suction_driver_->poll_status().ok) {
    const bool already_active = suction_driver_->state().activated;
    DriverResult init_res = DriverResult::success("already enabled");
    if (!already_active) {
      init_res = suction_driver_->initialize_after_power_on();
    }
    if (init_res.ok) {
      gripper_driver_->mark_offline();
      screwdriver_driver_->mark_offline();
      detected_tool = "suction_evs01";
      detail_msg =
        "Detected suction_evs01 (RS485 ID=" + std::to_string(cfg_.suction.slave_id) +
        (already_active ? ", preserved active state" : ", initialized") + ")";
      if (weight.available && weight.band != "suction_evs01") {
        RCLCPP_WARN(
          this->get_logger(),
          "Weight mismatch: RS485 suction_evs01 online, but m_est=%.3f kg (band=%s)",
          weight.mass_kg, weight.band.c_str());
      }
      return true;
    }
    detail_msg =
      "RS485 suction_evs01 (ID=" + std::to_string(cfg_.suction.slave_id) +
      ") responded but init failed: " + init_res.message;
    return false;
  }

  // Ensure rm_driver drains any timed-out suction read before probing Gripper (ID=1).
  if (!wait_bus_idle_interruptible_locked(lock, 3600)) {
    detail_msg = "Auto-scan cancelled while draining RS485 bus";
    return false;
  }

  // Step 2) Probe RS485 Gripper (ID=1).
  // Wait/retry up to power_on_calibration_ms if newly powered OR weight matches gripper_90d.
  bool grp_online = gripper_driver_->poll_status().ok;
  const bool should_wait_grp_cal =
    !grp_online && cfg_.gripper.power_on_calibration_ms > 0 &&
    (!already_powered || (weight.available && weight.band == "gripper_90d"));
  if (should_wait_grp_cal) {
    const auto base = (!already_powered && has_tool_power_on_time_)
      ? tool_power_on_time_
      : std::chrono::steady_clock::now();
    const auto deadline =
      base + std::chrono::milliseconds(cfg_.gripper.power_on_calibration_ms);
    while (!grp_online && std::chrono::steady_clock::now() < deadline) {
      lock.unlock();
      const bool ok_sleep = interruptible_sleep_ms(250);
      lock.lock();
      if (!ok_sleep) {
        detail_msg = "Auto-scan cancelled during gripper calibration wait";
        return false;
      }
      grp_online = gripper_driver_->poll_status().ok;
    }
  }
  if (grp_online) {
    const bool already_enabled = gripper_driver_->state().enabled;
    DriverResult init_res = DriverResult::success("already enabled");
    if (!already_enabled) {
      init_res = gripper_driver_->initialize_after_power_on();
    }
    if (init_res.ok) {
      suction_driver_->mark_offline();
      screwdriver_driver_->mark_offline();
      detected_tool = "gripper_90d";
      detail_msg =
        "Detected gripper_90d (RS485 ID=" + std::to_string(cfg_.gripper.slave_id) +
        (already_enabled ? ", preserved enabled state" : ", initialized") + ")";
      if (weight.available && weight.band != "gripper_90d") {
        RCLCPP_WARN(
          this->get_logger(),
          "Weight mismatch: RS485 gripper_90d online, but m_est=%.3f kg (band=%s)",
          weight.mass_kg, weight.band.c_str());
      }
      return true;
    }
    // NEVER fall through to screwdriver if RS485 gripper answered!
    detail_msg =
      "RS485 gripper_90d (ID=" + std::to_string(cfg_.gripper.slave_id) +
      ") responded but init failed: " + init_res.message;
    return false;
  }

  // Step 3) Screwdriver check (only when RS485 suction & gripper silent).
  suction_driver_->mark_offline();
  gripper_driver_->mark_offline();

  if (cfg_.weight_detection.enabled && weight.available) {
    if (weight.band == "empty_quicklink") {
      detail_msg =
        "Empty quicklink detected by weight (m_est=" + format_kg(weight.mass_kg) +
        " kg, RS485 tools silent)";
      return false;
    }
    if (weight.band != "screwdriver") {
      detail_msg =
        "No RS485 tool responded and weight m_est=" + format_kg(weight.mass_kg) +
        " kg (band=" + weight.band + ") is outside screwdriver mass band";
      return false;
    }
    if (!screwdriver_driver_->poll_status().ok) {
      detail_msg =
        "Weight matches screwdriver (m_est=" + format_kg(weight.mass_kg) +
        " kg), but screwdriver link is offline";
      return false;
    }
    const auto init_res = screwdriver_driver_->stop();
    if (!init_res.ok) {
      detail_msg =
        "Screwdriver weight+link matched (m_est=" + format_kg(weight.mass_kg) +
        " kg), but STOP failed: " + init_res.message;
      return false;
    }
    detected_tool = "screwdriver";
    detail_msg =
      "Detected screwdriver (RS485 silent, m_est=" + format_kg(weight.mass_kg) +
      " kg, screwdriver link online)";
    return true;
  }

  if (cfg_.weight_detection.enabled && !effective_fallback_without_force()) {
    detail_msg =
      "No RS485 tool responded and no fresh 6D force telemetry on " +
      cfg_.weight_detection.force_topic +
      " to verify screwdriver (fallback_without_force_telemetry=false)";
    return false;
  }

  if (screwdriver_driver_->poll_status().ok) {
    const auto init_res = screwdriver_driver_->stop();
    if (init_res.ok) {
      detected_tool = "screwdriver";
      detail_msg =
        "Detected screwdriver (RS485 suction/gripper silent, screwdriver link online, fallback mode)";
      return true;
    }
    detail_msg = "Screwdriver link online but STOP failed: " + init_res.message;
    return false;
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
    if (!lock.owns_lock()) {
      return;
    }

    if (long_op_in_progress_.load() || phase_ == ManagerPhase::SWITCHING) {
      // Keep /tool_manager/state alive during long waits without colliding on bus polling.
      publish_state_locked();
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

    const bool is_rm_driver = (transport_ && transport_->backend_name() == "rm_driver");
    const bool scr_bench = screwdriver_bench_mode_.load();  // [TEMP_BENCH_BYPASS]
    if (is_rm_driver && consecutive_hb_failures_ >= cfg_.bus.heartbeat_fail_threshold) {
      const auto now = std::chrono::steady_clock::now();
      if (has_next_hb_probe_time_ && now < next_hb_probe_time_) {
        if (scr_bench) {
          std::string wd_msg;
          if (screwdriver_driver_->check_watchdog(&wd_msg)) {
            RCLCPP_INFO(this->get_logger(), "%s", wd_msg.c_str());
          }
          (void)screwdriver_driver_->poll_status();
        }
        publish_state_locked();
        return;
      }
      if (!has_last_bus_reset_time_ || (now - last_bus_reset_time_) >= std::chrono::seconds(10)) {
        RCLCPP_WARN(
          this->get_logger(),
          "RS485 offline (%d consecutive heartbeat failures); attempting controller RS485 bus reset",
          consecutive_hb_failures_);
        const auto rst = bus_->reset_bus();
        last_bus_reset_time_ = std::chrono::steady_clock::now();
        has_last_bus_reset_time_ = true;
        if (!rst.ok) {
          RCLCPP_WARN(this->get_logger(), "RS485 bus reset failed: %s", rst.detail.c_str());
          next_hb_probe_time_ = std::chrono::steady_clock::now() + std::chrono::milliseconds(2500);
          has_next_hb_probe_time_ = true;
          if (scr_bench) {
            std::string wd_msg;
            if (screwdriver_driver_->check_watchdog(&wd_msg)) {
              RCLCPP_INFO(this->get_logger(), "%s", wd_msg.c_str());
            }
            (void)screwdriver_driver_->poll_status();
          }
          publish_state_locked();
          return;
        }
      }
    }

    const auto ql_res = quicklink_driver_->poll_status();
    bool tick_ok = ql_res.ok;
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
        clear_retry_scan_locked();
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
        clear_retry_scan_locked();
        std::string detected_tool;
        std::string detail_msg;
        if (scan_and_activate_mounted_tool_locked(lock, true, detected_tool, detail_msg)) {
          const auto ql_now = quicklink_driver_->state();
          if (ql_now.locked && ql_now.power_on) {
            clear_retry_scan_locked();
            active_tool_id_ = detected_tool;
            phase_ = ManagerPhase::MOUNTED;
            consecutive_hb_failures_ = 0;
            state_valid_ = true;
            sync_profile_to_emit = active_tool_id_;
            RCLCPP_INFO(
              this->get_logger(),
              "Auto-detected mounted tool on lock/startup: %s (%s)",
              active_tool_id_.c_str(), detail_msg.c_str());
          }
        } else {
          RCLCPP_WARN(
            this->get_logger(),
            "QuickLink locked+powered on startup/edge, 1st auto-scan found no tool: %s",
            detail_msg.c_str());
          if (!op_cancel_requested_.load()) {
            schedule_retry_scan_locked(/*rollback_power_on_fail=*/false);
          }
        }
      } else if (pending_retry_scan_ && ql_ready &&
                 phase_ == ManagerPhase::IDLE_UNMOUNTED &&
                 active_tool_id_ == "empty_quicklink" &&
                 std::chrono::steady_clock::now() >= retry_scan_due_time_)
      {
        const bool rollback_on_fail = retry_scan_rollback_power_on_fail_;
        const std::string explicit_tool = retry_scan_explicit_tool_;
        // Guaranteed at most one retry scan (never loops).
        clear_retry_scan_locked();
        phase_ = ManagerPhase::SWITCHING;
        op_cancel_requested_.store(false);
        RCLCPP_INFO(
          this->get_logger(),
          "Running 2nd auto-scan (retry after %d ms, rollback_on_fail=%s, tool=%s)",
          cfg_.bus.auto_scan_retry_delay_ms,
          rollback_on_fail ? "true" : "false",
          explicit_tool.empty() ? "auto" : explicit_tool.c_str());

        std::string detected_tool;
        std::string detail_msg;
        bool ok2 = wait_bus_idle_interruptible_locked(lock, 3600);
        if (!ok2) {
          detail_msg = "2nd auto-scan cancelled while draining RS485 bus";
        } else if (explicit_tool.empty()) {
          ok2 = scan_and_activate_mounted_tool_locked(lock, true, detected_tool, detail_msg);
        } else {
          suction_driver_->mark_offline();
          gripper_driver_->mark_offline();
          screwdriver_driver_->mark_offline();
          DriverResult init_res;
          if (explicit_tool == "suction_evs01") {
            init_res = suction_driver_->initialize_after_power_on();
          } else if (explicit_tool == "gripper_90d") {
            init_res = gripper_driver_->initialize_after_power_on();
          } else {
            init_res = screwdriver_driver_->stop();
          }
          ok2 = init_res.ok;
          detail_msg = init_res.message;
          if (ok2) {
            detected_tool = explicit_tool;
          }
        }

        const auto ql_now = quicklink_driver_->state();
        if (ok2 && ql_now.locked && ql_now.power_on) {
          active_tool_id_ = detected_tool;
          phase_ = ManagerPhase::MOUNTED;
          consecutive_hb_failures_ = 0;
          state_valid_ = true;
          sync_profile_to_emit = active_tool_id_;
          RCLCPP_INFO(
            this->get_logger(),
            "2nd auto-scan succeeded: %s (%s)",
            active_tool_id_.c_str(), detail_msg.c_str());
        } else {
          suction_driver_->mark_offline();
          gripper_driver_->mark_offline();
          if (!scr_bench) {
            screwdriver_driver_->mark_offline();
          }
          active_tool_id_ = "empty_quicklink";
          phase_ = ManagerPhase::IDLE_UNMOUNTED;
          RCLCPP_WARN(
            this->get_logger(),
            "2nd auto-scan failed: %s",
            detail_msg.c_str());
          if (rollback_on_fail && ql_now.power_on) {
            const auto rb_res = quicklink_driver_->set_power(false);
            last_ql_ready_for_scan_ = false;
            if (rb_res.ok) {
              RCLCPP_WARN(
                this->get_logger(),
                "2nd auto-scan failed after mount; rolled back tool power OFF");
            } else {
              RCLCPP_ERROR(
                this->get_logger(),
                "2nd auto-scan rollback set_power(false) failed: %s",
                rb_res.message.c_str());
            }
          }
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
        if (!ql_ready) {
          clear_retry_scan_locked();
        }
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
      has_next_hb_probe_time_ = false;
      has_last_bus_reset_time_ = false;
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
        if (is_rm_driver) {
          next_hb_probe_time_ = std::chrono::steady_clock::now() + std::chrono::milliseconds(2000);
          has_next_hb_probe_time_ = true;
        }
      }
    }

    publish_state_locked();
  }  // release manager_mutex_ BEFORE firing async cross-module sync

  if (!sync_profile_to_emit.empty()) {
    set_desired_sync_profile(sync_profile_to_emit);
    trigger_cross_module_sync(sync_profile_to_emit);
  } else {
    retry_pending_cross_module_syncs();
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

void ToolManagerNode::set_desired_sync_profile(const std::string & tool_profile)
{
  std::lock_guard<std::mutex> lock(sync_state_mutex_);
  desired_sync_profile_ = tool_profile;
}

void ToolManagerNode::retry_pending_cross_module_syncs()
{
  std::string desired;
  bool need_rec = false;
  bool need_orch = false;
  bool need_sm = false;
  {
    std::lock_guard<std::mutex> lock(sync_state_mutex_);
    desired = desired_sync_profile_;
    need_rec = (synced_recorder_profile_ != desired);
    need_orch = (synced_orchestrator_profile_ != desired);
    need_sm = (synced_spacemouse_profile_ != desired);
  }
  if (need_rec || need_orch || need_sm) {
    trigger_cross_module_sync(desired);
  }
}

void ToolManagerNode::trigger_cross_module_sync(const std::string & tool_profile)
{
  bool need_rec = false;
  bool need_orch = false;
  bool need_sm = false;
  {
    std::lock_guard<std::mutex> lock(sync_state_mutex_);
    need_rec = (synced_recorder_profile_ != tool_profile);
    need_orch = (synced_orchestrator_profile_ != tool_profile);
    need_sm = (synced_spacemouse_profile_ != tool_profile);
  }

  if (need_rec && recorder_client_ && cfg_.cross_module_sync.enable_recorder_sync) {
    if (recorder_client_->service_is_ready()) {
      bool expected = false;
      if (recorder_sync_in_flight_.compare_exchange_strong(expected, true)) {
        auto req = std::make_shared<rm_screw_interfaces::srv::SetToolProfile::Request>();
        req->tool_profile = tool_profile;
        req->reload_yaml = false;
        recorder_client_->async_send_request(
          req,
          [this, tool_profile](
            rclcpp::Client<rm_screw_interfaces::srv::SetToolProfile>::SharedFuture fut) {
            recorder_sync_in_flight_.store(false);
            try {
              const auto r = fut.get();
              if (!r->success) {
                RCLCPP_WARN(
                  this->get_logger(), "Recorder SetToolProfile('%s') failed: %s",
                  tool_profile.c_str(), r->message.c_str());
              } else {
                {
                  std::lock_guard<std::mutex> lock(sync_state_mutex_);
                  synced_recorder_profile_ = tool_profile;
                }
                RCLCPP_INFO(
                  this->get_logger(), "Synced recorder gravity profile -> '%s'",
                  r->active_tool_profile.c_str());
              }
            } catch (const std::exception & ex) {
              RCLCPP_WARN(this->get_logger(), "Recorder sync exception: %s", ex.what());
            }
          });
      }
    }
  }

  if (need_orch && orchestrator_param_client_ && cfg_.cross_module_sync.enable_orchestrator_sync) {
    if (orchestrator_param_client_->service_is_ready()) {
      bool expected = false;
      if (orchestrator_sync_in_flight_.compare_exchange_strong(expected, true)) {
        std::vector<rclcpp::Parameter> params;
        params.emplace_back("tool_profile", tool_profile);
        const auto it = cfg_.tcp_offsets_m.find(tool_profile);
        if (it != cfg_.tcp_offsets_m.end()) {
          params.emplace_back(
            "tcp_offset_xyz",
            std::vector<double>{it->second[0], it->second[1], it->second[2]});
        }
        orchestrator_param_client_->set_parameters_atomically(
          params,
          [this, tool_profile](std::shared_future<rcl_interfaces::msg::SetParametersResult> fut) {
            orchestrator_sync_in_flight_.store(false);
            try {
              const auto r = fut.get();
              if (!r.successful) {
                RCLCPP_WARN(
                  this->get_logger(), "Orchestrator atomic param sync ('%s') rejected: %s",
                  tool_profile.c_str(), r.reason.c_str());
                return;
              }
              {
                std::lock_guard<std::mutex> lock(sync_state_mutex_);
                synced_orchestrator_profile_ = tool_profile;
              }
              RCLCPP_INFO(
                this->get_logger(), "Synced orchestrator tool_profile/tcp_offset_xyz -> '%s'",
                tool_profile.c_str());
            } catch (const std::exception & ex) {
              RCLCPP_WARN(this->get_logger(), "Orchestrator sync exception: %s", ex.what());
            }
          });
      }
    }
  }

  if (need_sm && spacemouse_param_client_ && cfg_.cross_module_sync.enable_spacemouse_sync) {
    if (spacemouse_param_client_->service_is_ready()) {
      const auto it = cfg_.tcp_offsets_m.find(tool_profile);
      if (it != cfg_.tcp_offsets_m.end()) {
        bool expected = false;
        if (spacemouse_sync_in_flight_.compare_exchange_strong(expected, true)) {
          std::vector<rclcpp::Parameter> params;
          params.emplace_back(
            "tcp_offset_xyz",
            std::vector<double>{it->second[0], it->second[1], it->second[2]});
          spacemouse_param_client_->set_parameters_atomically(
            params,
            [this, tool_profile](std::shared_future<rcl_interfaces::msg::SetParametersResult> fut) {
              spacemouse_sync_in_flight_.store(false);
              try {
                const auto r = fut.get();
                if (!r.successful) {
                  RCLCPP_WARN(
                    this->get_logger(), "SpaceMouse atomic tcp_offset_xyz sync ('%s') rejected: %s",
                    tool_profile.c_str(), r.reason.c_str());
                  return;
                }
                {
                  std::lock_guard<std::mutex> lock(sync_state_mutex_);
                  synced_spacemouse_profile_ = tool_profile;
                }
                RCLCPP_INFO(
                  this->get_logger(), "Synced SpaceMouse tcp_offset_xyz -> '%s'",
                  tool_profile.c_str());
              } catch (const std::exception & ex) {
                RCLCPP_WARN(this->get_logger(), "SpaceMouse sync exception: %s", ex.what());
              }
            });
        }
      }
    }
  }
}

}  // namespace rm_tool_manager
