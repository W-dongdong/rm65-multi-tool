#pragma once

#include <array>
#include <cstdint>
#include <map>
#include <string>

namespace rm_tool_manager
{

struct BusConfig
{
  std::string transport_mode{"mock"};
  int controller_type{3};
  int rm_driver_port_type{1};
  int rm_driver_coil_on_value{1};
  bool init_tool_voltage{true};
  bool init_rs485_mode{true};
  std::string serial_port{"/dev/ttyUSB0"};
  int baudrate{115200};
  int min_frame_gap_ms{25};
  int timeout_ms{300};
  int max_retries{2};
  int power_on_boot_delay_ms{1000};
  int auto_scan_retry_delay_ms{5000};
  double heartbeat_hz{8.0};
  int heartbeat_fail_threshold{3};
};

struct CrossModuleSyncConfig
{
  bool enable_recorder_sync{true};
  std::string recorder_service{"/robot_state_aggregator/set_tool_profile"};
  bool enable_orchestrator_sync{true};
  std::string orchestrator_node{"/trajectory_recorder_replayer_node"};
  bool enable_spacemouse_sync{true};
  std::string spacemouse_node{"/spacemouse_teleop_node"};
};

struct WeightDetectionConfig
{
  bool enabled{true};
  std::string force_topic{"/rm_driver/udp_six_force"};
  double gravity_mps2{9.80665};
  std::array<double, 3> sensor_force_bias_n{3.51, -6.09, 1.50};
  int sample_window_size{10};
  int max_sample_age_ms{1000};
  bool fallback_without_force_telemetry{false};
  bool fallback_explicitly_set{false};
  std::map<std::string, std::array<double, 2>> mass_bands_kg;
};

struct QuickLinkConfig
{
  uint8_t slave_id{83};
  uint16_t coil_lock{0x0000};
  uint16_t coil_power{0x0001};
  uint16_t reg_temp{0x0000};
  uint16_t reg_firmware{0x0001};
  uint16_t reg_error_v1_1{0x0004};
  uint16_t reg_lock_detail_v1_1{0x0005};
  int lock_verify_timeout_ms{1500};
  int power_verify_timeout_ms{1000};
};

struct SuctionConfig
{
  uint8_t slave_id{9};
  uint16_t reg_ctrl{0x03E8};
  uint16_t reg_adv_param{0x03E9};
  uint16_t reg_mode{0x03ED};
  uint16_t reg_status{0x07D0};
  uint16_t reg_fault{0x07D1};
  uint16_t reg_vacuum{0x07D2};
  uint16_t reg_temp_volt{0x07D6};
  int default_target_vacuum_pct{60};
  int default_min_vacuum_pct{30};
  int default_timeout_100ms{30};
  int max_vacuum_pct{70};
};

struct GripperConfig
{
  uint8_t slave_id{1};
  // "v1_0600": V1.1.1 closed-loop stepper feedback map (0x0601..0x0612).
  // "ctag2f90d_0400": verified CTAG2F90-D servo telemetry map (0x0400..0x041F).
  std::string feedback_mode{"ctag2f90d_0400"};
  uint16_t reg_enable{0x0100};
  uint16_t reg_target_pos{0x0102};
  uint16_t reg_speed{0x0104};
  uint16_t reg_force{0x0105};
  uint16_t reg_acc{0x0106};
  uint16_t reg_dec{0x0107};
  uint16_t reg_trigger{0x0108};
  uint16_t reg_alarm_reset{0x0110};
  uint16_t reg_status_word{0x0401};
  uint16_t reg_flag_word{0x0403};
  uint16_t reg_real_pos_0400{0x0418};
  uint16_t reg_current_0400{0x041A};
  uint16_t reg_torque_reached{0x0601};
  uint16_t reg_pos_reached{0x0602};
  uint16_t reg_ready{0x0604};
  uint16_t reg_real_pos{0x0609};
  uint16_t reg_current{0x060C};
  uint16_t reg_alarm{0x0612};
  double pos_units_per_mm{100.0};
  double max_stroke_mm{90.0};
  double open_position_mm{0.0};
  double close_position_mm{90.0};
  double empty_close_margin_mm{2.0};
  int default_speed_pct{40};
  int default_force_pct{40};
  int move_timeout_ms{4000};
  int power_on_calibration_ms{2500};
  int settle_window_ms{250};
  double settle_pos_tol_mm{0.35};
};

struct ScrewdriverConfig
{
  // "auto": mock 总线使用旧 Modbus 模拟继电器；真实总线使用 ESP32 串口。
  std::string backend{"auto"};
  std::string serial_port{"/dev/ttyUSB0"};
  int baudrate{115200};
  double feed_to_rotate_delay_s{1.0};
  int pulse_on_ms{35};
  int pulse_gap_ms{100};
  int command_timeout_ms{300};
  int command_retries{2};
  int link_timeout_ms{500};
  double heartbeat_hz{8.0};

  // 旧 Modbus 继电器后端（仅 backend == "modbus_relay" 或 mock 使用）。
  uint8_t slave_id{4};
  uint16_t coil_forward{0x0000};
  uint16_t coil_reverse{0x0001};
  bool supports_reverse{true};
  int coil_on_value{1};
  double max_run_duration_s{6.0};
  double default_run_duration_s{2.5};
};

struct ToolSystemConfig
{
  BusConfig bus;
  CrossModuleSyncConfig cross_module_sync;
  WeightDetectionConfig weight_detection;
  bool auto_scan_allow_screwdriver_fallback{false};
  std::map<std::string, std::array<double, 3>> tcp_offsets_m;
  QuickLinkConfig quicklink;
  SuctionConfig suction;
  GripperConfig gripper;
  ScrewdriverConfig screwdriver;

  static ToolSystemConfig load_from_yaml(const std::string & yaml_path);
  static ToolSystemConfig defaults();
};

}  // namespace rm_tool_manager
