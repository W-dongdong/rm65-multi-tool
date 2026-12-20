#include "rm_tool_manager/tool_config.hpp"

#include <stdexcept>
#include <vector>

#include <yaml-cpp/yaml.h>

namespace rm_tool_manager
{

namespace
{

template <typename T>
T read_or(const YAML::Node & node, const char * key, const T & fallback)
{
  if (!node || !node.IsMap() || !node[key]) {
    return fallback;
  }
  return node[key].as<T>();
}

uint8_t read_u8(const YAML::Node & node, const char * key, uint8_t fallback)
{
  int val = read_or<int>(node, key, static_cast<int>(fallback));
  if (val < 1 || val > 247) {
    throw std::runtime_error(std::string("Invalid Modbus slave_id for key ") + key);
  }
  return static_cast<uint8_t>(val);
}

uint16_t read_u16(const YAML::Node & node, const char * key, uint16_t fallback)
{
  int val = read_or<int>(node, key, static_cast<int>(fallback));
  if (val < 0 || val > 0xFFFF) {
    throw std::runtime_error(std::string("Invalid uint16 register/coil address for key ") + key);
  }
  return static_cast<uint16_t>(val);
}

}  // namespace

ToolSystemConfig ToolSystemConfig::defaults()
{
  ToolSystemConfig cfg;
  cfg.bus.controller_type = 3;
  cfg.quicklink.slave_id = 83;
  cfg.gripper.slave_id = 1;
  cfg.gripper.feedback_mode = "ctag2f90d_0400";
  cfg.gripper.open_position_mm = 0.0;
  cfg.gripper.close_position_mm = 90.0;

  cfg.tcp_offsets_m["empty_quicklink"] = {0.0, 0.0, 0.073};
  cfg.tcp_offsets_m["suction_evs01"] = {0.0, 0.0, 0.258};
  cfg.tcp_offsets_m["gripper_90d"] = {0.0, 0.0, 0.318};
  cfg.tcp_offsets_m["screwdriver"] = {0.0, 0.0, 0.253};

  cfg.weight_detection.mass_bands_kg["empty_quicklink"] = {0.30, 0.85};
  cfg.weight_detection.mass_bands_kg["suction_evs01"] = {0.85, 1.38};
  cfg.weight_detection.mass_bands_kg["gripper_90d"] = {1.38, 1.84};
  cfg.weight_detection.mass_bands_kg["screwdriver"] = {1.84, 2.45};
  cfg.auto_scan_allow_screwdriver_fallback = false;
  return cfg;
}

ToolSystemConfig ToolSystemConfig::load_from_yaml(const std::string & yaml_path)
{
  ToolSystemConfig cfg = defaults();
  YAML::Node root = YAML::LoadFile(yaml_path);
  if (!root || !root.IsMap()) {
    throw std::runtime_error("Invalid YAML config file: " + yaml_path);
  }

  if (const auto b = root["bus"]) {
    cfg.bus.transport_mode = read_or<std::string>(b, "transport_mode", cfg.bus.transport_mode);
    cfg.bus.controller_type = read_or<int>(b, "controller_type", cfg.bus.controller_type);
    cfg.bus.rm_driver_port_type =
      read_or<int>(b, "rm_driver_port_type", cfg.bus.rm_driver_port_type);
    cfg.bus.rm_driver_coil_on_value =
      read_or<int>(b, "rm_driver_coil_on_value", cfg.bus.rm_driver_coil_on_value);
    cfg.bus.init_tool_voltage = read_or<bool>(b, "init_tool_voltage", cfg.bus.init_tool_voltage);
    cfg.bus.init_rs485_mode = read_or<bool>(b, "init_rs485_mode", cfg.bus.init_rs485_mode);
    cfg.bus.serial_port = read_or<std::string>(b, "serial_port", cfg.bus.serial_port);
    cfg.bus.baudrate = read_or<int>(b, "baudrate", cfg.bus.baudrate);
    cfg.bus.min_frame_gap_ms = read_or<int>(b, "min_frame_gap_ms", cfg.bus.min_frame_gap_ms);
    cfg.bus.timeout_ms = read_or<int>(b, "timeout_ms", cfg.bus.timeout_ms);
    cfg.bus.max_retries = read_or<int>(b, "max_retries", cfg.bus.max_retries);
    cfg.bus.power_on_boot_delay_ms =
      read_or<int>(b, "power_on_boot_delay_ms", cfg.bus.power_on_boot_delay_ms);
    cfg.bus.auto_scan_retry_delay_ms =
      read_or<int>(b, "auto_scan_retry_delay_ms", cfg.bus.auto_scan_retry_delay_ms);
    cfg.bus.heartbeat_hz = read_or<double>(b, "heartbeat_hz", cfg.bus.heartbeat_hz);
    cfg.bus.heartbeat_fail_threshold =
      read_or<int>(b, "heartbeat_fail_threshold", cfg.bus.heartbeat_fail_threshold);
  }

  if (const auto s = root["cross_module_sync"]) {
    cfg.cross_module_sync.enable_recorder_sync =
      read_or<bool>(s, "enable_recorder_sync", cfg.cross_module_sync.enable_recorder_sync);
    cfg.cross_module_sync.recorder_service =
      read_or<std::string>(s, "recorder_service", cfg.cross_module_sync.recorder_service);
    cfg.cross_module_sync.enable_orchestrator_sync =
      read_or<bool>(s, "enable_orchestrator_sync", cfg.cross_module_sync.enable_orchestrator_sync);
    cfg.cross_module_sync.orchestrator_node =
      read_or<std::string>(s, "orchestrator_node", cfg.cross_module_sync.orchestrator_node);
    cfg.cross_module_sync.enable_spacemouse_sync =
      read_or<bool>(s, "enable_spacemouse_sync", cfg.cross_module_sync.enable_spacemouse_sync);
    cfg.cross_module_sync.spacemouse_node =
      read_or<std::string>(s, "spacemouse_node", cfg.cross_module_sync.spacemouse_node);
  }

  if (const auto w = root["weight_detection"]; w && w.IsMap()) {
    cfg.weight_detection.enabled = read_or<bool>(w, "enabled", cfg.weight_detection.enabled);
    cfg.weight_detection.force_topic =
      read_or<std::string>(w, "force_topic", cfg.weight_detection.force_topic);
    cfg.weight_detection.gravity_mps2 =
      read_or<double>(w, "gravity_mps2", cfg.weight_detection.gravity_mps2);
    if (w["sensor_force_bias_n"]) {
      const auto bias = w["sensor_force_bias_n"].as<std::vector<double>>();
      if (bias.size() != 3) {
        throw std::runtime_error("weight_detection.sensor_force_bias_n must have 3 values");
      }
      cfg.weight_detection.sensor_force_bias_n = {bias[0], bias[1], bias[2]};
    }
    cfg.weight_detection.sample_window_size =
      read_or<int>(w, "sample_window_size", cfg.weight_detection.sample_window_size);
    cfg.weight_detection.max_sample_age_ms =
      read_or<int>(w, "max_sample_age_ms", cfg.weight_detection.max_sample_age_ms);
    if (w["fallback_without_force_telemetry"]) {
      cfg.weight_detection.fallback_without_force_telemetry =
        w["fallback_without_force_telemetry"].as<bool>();
      cfg.weight_detection.fallback_explicitly_set = true;
    }
    if (const auto mb = w["mass_bands_kg"]; mb && mb.IsMap()) {
      for (const auto & kv : mb) {
        const std::string key = kv.first.as<std::string>();
        const auto arr = kv.second.as<std::vector<double>>();
        if (arr.size() != 2 || arr[0] > arr[1]) {
          throw std::runtime_error(
            "weight_detection.mass_bands_kg entry must be [min, max]: " + key);
        }
        cfg.weight_detection.mass_bands_kg[key] = {arr[0], arr[1]};
      }
    }
  }
  cfg.auto_scan_allow_screwdriver_fallback =
    cfg.weight_detection.fallback_explicitly_set
      ? cfg.weight_detection.fallback_without_force_telemetry
      : (cfg.bus.transport_mode == "mock");

  if (const auto t = root["tcp_offsets_m"]; t && t.IsMap()) {
    for (const auto & kv : t) {
      const std::string key = kv.first.as<std::string>();
      const auto arr = kv.second.as<std::vector<double>>();
      if (arr.size() != 3) {
        throw std::runtime_error("tcp_offsets_m entry must have 3 values: " + key);
      }
      cfg.tcp_offsets_m[key] = {arr[0], arr[1], arr[2]};
    }
  }

  if (const auto q = root["quicklink_l2"]) {
    cfg.quicklink.slave_id = read_u8(q, "slave_id", cfg.quicklink.slave_id);
    cfg.quicklink.coil_lock = read_u16(q, "coil_lock", cfg.quicklink.coil_lock);
    cfg.quicklink.coil_power = read_u16(q, "coil_power", cfg.quicklink.coil_power);
    cfg.quicklink.reg_temp = read_u16(q, "reg_temp", cfg.quicklink.reg_temp);
    cfg.quicklink.reg_firmware = read_u16(q, "reg_firmware", cfg.quicklink.reg_firmware);
    cfg.quicklink.reg_error_v1_1 = read_u16(q, "reg_error_v1_1", cfg.quicklink.reg_error_v1_1);
    cfg.quicklink.reg_lock_detail_v1_1 =
      read_u16(q, "reg_lock_detail_v1_1", cfg.quicklink.reg_lock_detail_v1_1);
    cfg.quicklink.lock_verify_timeout_ms =
      read_or<int>(q, "lock_verify_timeout_ms", cfg.quicklink.lock_verify_timeout_ms);
    cfg.quicklink.power_verify_timeout_ms =
      read_or<int>(q, "power_verify_timeout_ms", cfg.quicklink.power_verify_timeout_ms);
  }

  if (const auto e = root["suction_evs01"]) {
    cfg.suction.slave_id = read_u8(e, "slave_id", cfg.suction.slave_id);
    cfg.suction.reg_ctrl = read_u16(e, "reg_ctrl", cfg.suction.reg_ctrl);
    cfg.suction.reg_adv_param = read_u16(e, "reg_adv_param", cfg.suction.reg_adv_param);
    cfg.suction.reg_mode = read_u16(e, "reg_mode", cfg.suction.reg_mode);
    cfg.suction.reg_status = read_u16(e, "reg_status", cfg.suction.reg_status);
    cfg.suction.reg_fault = read_u16(e, "reg_fault", cfg.suction.reg_fault);
    cfg.suction.reg_vacuum = read_u16(e, "reg_vacuum", cfg.suction.reg_vacuum);
    cfg.suction.reg_temp_volt = read_u16(e, "reg_temp_volt", cfg.suction.reg_temp_volt);
    cfg.suction.default_target_vacuum_pct =
      read_or<int>(e, "default_target_vacuum_pct", cfg.suction.default_target_vacuum_pct);
    cfg.suction.default_min_vacuum_pct =
      read_or<int>(e, "default_min_vacuum_pct", cfg.suction.default_min_vacuum_pct);
    cfg.suction.default_timeout_100ms =
      read_or<int>(e, "default_timeout_100ms", cfg.suction.default_timeout_100ms);
    cfg.suction.max_vacuum_pct = read_or<int>(e, "max_vacuum_pct", cfg.suction.max_vacuum_pct);
  }

  if (const auto g = root["gripper_90d"]) {
    cfg.gripper.slave_id = read_u8(g, "slave_id", cfg.gripper.slave_id);
    cfg.gripper.feedback_mode =
      read_or<std::string>(g, "feedback_mode", cfg.gripper.feedback_mode);
    cfg.gripper.reg_enable = read_u16(g, "reg_enable", cfg.gripper.reg_enable);
    cfg.gripper.reg_target_pos = read_u16(g, "reg_target_pos", cfg.gripper.reg_target_pos);
    cfg.gripper.reg_speed = read_u16(g, "reg_speed", cfg.gripper.reg_speed);
    cfg.gripper.reg_force = read_u16(g, "reg_force", cfg.gripper.reg_force);
    cfg.gripper.reg_acc = read_u16(g, "reg_acc", cfg.gripper.reg_acc);
    cfg.gripper.reg_dec = read_u16(g, "reg_dec", cfg.gripper.reg_dec);
    cfg.gripper.reg_trigger = read_u16(g, "reg_trigger", cfg.gripper.reg_trigger);
    cfg.gripper.reg_alarm_reset = read_u16(g, "reg_alarm_reset", cfg.gripper.reg_alarm_reset);
    cfg.gripper.reg_status_word = read_u16(g, "reg_status_word", cfg.gripper.reg_status_word);
    cfg.gripper.reg_flag_word = read_u16(g, "reg_flag_word", cfg.gripper.reg_flag_word);
    cfg.gripper.reg_real_pos_0400 =
      read_u16(g, "reg_real_pos_0400", cfg.gripper.reg_real_pos_0400);
    cfg.gripper.reg_current_0400 = read_u16(g, "reg_current_0400", cfg.gripper.reg_current_0400);
    cfg.gripper.reg_torque_reached =
      read_u16(g, "reg_torque_reached", cfg.gripper.reg_torque_reached);
    cfg.gripper.reg_pos_reached = read_u16(g, "reg_pos_reached", cfg.gripper.reg_pos_reached);
    cfg.gripper.reg_ready = read_u16(g, "reg_ready", cfg.gripper.reg_ready);
    cfg.gripper.reg_real_pos = read_u16(g, "reg_real_pos", cfg.gripper.reg_real_pos);
    cfg.gripper.reg_current = read_u16(g, "reg_current", cfg.gripper.reg_current);
    cfg.gripper.reg_alarm = read_u16(g, "reg_alarm", cfg.gripper.reg_alarm);
    cfg.gripper.pos_units_per_mm =
      read_or<double>(g, "pos_units_per_mm", cfg.gripper.pos_units_per_mm);
    cfg.gripper.max_stroke_mm = read_or<double>(g, "max_stroke_mm", cfg.gripper.max_stroke_mm);
    cfg.gripper.open_position_mm =
      read_or<double>(g, "open_position_mm", cfg.gripper.open_position_mm);
    cfg.gripper.close_position_mm =
      read_or<double>(g, "close_position_mm", cfg.gripper.close_position_mm);
    cfg.gripper.empty_close_margin_mm =
      read_or<double>(g, "empty_close_margin_mm", cfg.gripper.empty_close_margin_mm);
    cfg.gripper.default_speed_pct =
      read_or<int>(g, "default_speed_pct", cfg.gripper.default_speed_pct);
    cfg.gripper.default_force_pct =
      read_or<int>(g, "default_force_pct", cfg.gripper.default_force_pct);
    cfg.gripper.move_timeout_ms = read_or<int>(g, "move_timeout_ms", cfg.gripper.move_timeout_ms);
    cfg.gripper.power_on_calibration_ms =
      read_or<int>(g, "power_on_calibration_ms", cfg.gripper.power_on_calibration_ms);
    cfg.gripper.settle_window_ms =
      read_or<int>(g, "settle_window_ms", cfg.gripper.settle_window_ms);
    cfg.gripper.settle_pos_tol_mm =
      read_or<double>(g, "settle_pos_tol_mm", cfg.gripper.settle_pos_tol_mm);
  }

  if (const auto d = root["screwdriver"]) {
    cfg.screwdriver.backend = read_or<std::string>(d, "backend", cfg.screwdriver.backend);
    cfg.screwdriver.serial_port = read_or<std::string>(d, "serial_port", cfg.screwdriver.serial_port);
    cfg.screwdriver.baudrate = read_or<int>(d, "baudrate", cfg.screwdriver.baudrate);
    cfg.screwdriver.feed_to_rotate_delay_s =
      read_or<double>(d, "feed_to_rotate_delay_s", cfg.screwdriver.feed_to_rotate_delay_s);
    cfg.screwdriver.pulse_on_ms = read_or<int>(d, "pulse_on_ms", cfg.screwdriver.pulse_on_ms);
    cfg.screwdriver.pulse_gap_ms = read_or<int>(d, "pulse_gap_ms", cfg.screwdriver.pulse_gap_ms);
    cfg.screwdriver.command_timeout_ms =
      read_or<int>(d, "command_timeout_ms", cfg.screwdriver.command_timeout_ms);
    cfg.screwdriver.command_retries =
      read_or<int>(d, "command_retries", cfg.screwdriver.command_retries);
    cfg.screwdriver.link_timeout_ms =
      read_or<int>(d, "link_timeout_ms", cfg.screwdriver.link_timeout_ms);
    cfg.screwdriver.heartbeat_hz = read_or<double>(d, "heartbeat_hz", cfg.screwdriver.heartbeat_hz);

    cfg.screwdriver.slave_id = read_u8(d, "slave_id", cfg.screwdriver.slave_id);
    cfg.screwdriver.coil_forward = read_u16(d, "coil_forward", cfg.screwdriver.coil_forward);
    cfg.screwdriver.coil_reverse = read_u16(d, "coil_reverse", cfg.screwdriver.coil_reverse);
    cfg.screwdriver.supports_reverse =
      read_or<bool>(d, "supports_reverse", cfg.screwdriver.supports_reverse);
    cfg.screwdriver.coil_on_value = read_or<int>(d, "coil_on_value", cfg.screwdriver.coil_on_value);
    cfg.screwdriver.max_run_duration_s =
      read_or<double>(d, "max_run_duration_s", cfg.screwdriver.max_run_duration_s);
    cfg.screwdriver.default_run_duration_s =
      read_or<double>(d, "default_run_duration_s", cfg.screwdriver.default_run_duration_s);
  }

  return cfg;
}

}  // namespace rm_tool_manager
