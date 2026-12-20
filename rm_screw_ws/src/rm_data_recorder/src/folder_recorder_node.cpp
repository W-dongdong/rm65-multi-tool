#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <deque>
#include <filesystem>
#include <iomanip>
#include <limits>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

#include <unistd.h>
#include <yaml-cpp/yaml.h>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rm_ros_interfaces/msg/armcurrentstatus.hpp"
#include "rm_ros_interfaces/msg/jointcurrent.hpp"
#include "rm_ros_interfaces/msg/jointenflag.hpp"
#include "rm_ros_interfaces/msg/jointerrorcode.hpp"
#include "rm_ros_interfaces/msg/jointspeed.hpp"
#include "rm_ros_interfaces/msg/jointtemperature.hpp"
#include "rm_ros_interfaces/msg/jointvoltage.hpp"
#include "rm_ros_interfaces/msg/sixforce.hpp"
#include "rm_screw_interfaces/msg/recorder_status.hpp"
#include "rm_screw_interfaces/msg/synced_robot_state.hpp"
#include "rm_screw_interfaces/msg/tool_system_state.hpp"
#include "rm_screw_interfaces/srv/record_control.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "std_msgs/msg/u_int16.hpp"

#include "rm_data_recorder/folder_session_writer.hpp"

namespace fs = std::filesystem;

namespace rm_data_recorder
{

namespace
{

inline int64_t wall_now_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();
}

inline int64_t mono_now_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

inline int64_t stamp_to_ns(const builtin_interfaces::msg::Time & stamp)
{
  return static_cast<int64_t>(stamp.sec) * 1000000000LL + static_cast<int64_t>(stamp.nanosec);
}

std::string normalize_tool_profile(const std::string & profile)
{
  if (profile.empty() || profile == "none" || profile == "uncalibrated") {
    return "uncalibrated";
  }
  return profile;
}

std::string resolve_default_repo_root()
{
  const char * env_root = std::getenv("RM_REPO_ROOT");
  if (env_root != nullptr && env_root[0] != '\0') {
    std::error_code ec;
    const fs::path p = expand_user_path(env_root);
    if (fs::exists(p, ec)) {
      return p.string();
    }
  }

  try {
    const fs::path share_dir(ament_index_cpp::get_package_share_directory("rm_data_recorder"));
    fs::path cur = share_dir;
    for (int i = 0; i < 6 && cur.has_parent_path(); ++i) {
      cur = cur.parent_path();
      std::error_code ec;
      if (fs::is_directory(cur / "rm_screw_ws", ec)) {
        return cur.string();
      }
    }
  } catch (const std::exception &) {
  }

  std::error_code ec;
  const fs::path dev_root = expand_user_path("~/Desktop/robot_arm_dev");
  if (fs::exists(dev_root, ec)) {
    return dev_root.string();
  }
  return expand_user_path("~/Desktop/robot_arm");
}

std::string resolve_default_output_root_dir()
{
  return (fs::path(resolve_default_repo_root()) / "data_recording").string();
}

std::string csv_escape(const std::string & val)
{
  if (val.find_first_of(",\"\n\r") == std::string::npos) {
    return val;
  }
  std::string out = "\"";
  for (char c : val) {
    if (c == '"') {
      out += "\"\"";
    } else {
      out += c;
    }
  }
  out += "\"";
  return out;
}

template<typename VecT>
void append_fixed_6(std::ostringstream & oss, const VecT & vec)
{
  for (std::size_t i = 0; i < 6; ++i) {
    oss << ',';
    if (i < vec.size() && std::isfinite(static_cast<double>(vec[i]))) {
      oss << static_cast<double>(vec[i]);
    } else {
      oss << "nan";
    }
  }
}

std::string serialize_camera_info_yaml(const sensor_msgs::msg::CameraInfo & msg)
{
  YAML::Emitter out;
  out << YAML::BeginMap;
  out << YAML::Key << "frame_id" << YAML::Value << msg.header.frame_id;
  out << YAML::Key << "width" << YAML::Value << msg.width;
  out << YAML::Key << "height" << YAML::Value << msg.height;
  out << YAML::Key << "distortion_model" << YAML::Value << msg.distortion_model;
  out << YAML::Key << "d" << YAML::Value << YAML::Flow << msg.d;
  out << YAML::Key << "k" << YAML::Value << YAML::Flow << std::vector<double>(msg.k.begin(), msg.k.end());
  out << YAML::Key << "r" << YAML::Value << YAML::Flow << std::vector<double>(msg.r.begin(), msg.r.end());
  out << YAML::Key << "p" << YAML::Value << YAML::Flow << std::vector<double>(msg.p.begin(), msg.p.end());
  out << YAML::Key << "binning_x" << YAML::Value << msg.binning_x;
  out << YAML::Key << "binning_y" << YAML::Value << msg.binning_y;
  out << YAML::Key << "roi" << YAML::Value << YAML::BeginMap;
  out << YAML::Key << "x_offset" << YAML::Value << msg.roi.x_offset;
  out << YAML::Key << "y_offset" << YAML::Value << msg.roi.y_offset;
  out << YAML::Key << "height" << YAML::Value << msg.roi.height;
  out << YAML::Key << "width" << YAML::Value << msg.roi.width;
  out << YAML::Key << "do_rectify" << YAML::Value << msg.roi.do_rectify;
  out << YAML::EndMap;
  out << YAML::EndMap;
  return std::string(out.c_str()) + "\n";
}

bool read_finite_vec3(const YAML::Node & node, const char * key, std::vector<double> & out)
{
  if (!node[key] || !node[key].IsSequence() || node[key].size() != 3) {
    return false;
  }
  out.clear();
  out.reserve(3);
  for (std::size_t i = 0; i < 3; ++i) {
    const double v = node[key][i].as<double>();
    if (!std::isfinite(v)) {
      out.clear();
      return false;
    }
    out.push_back(v);
  }
  return true;
}

GravitySnapshot load_gravity_snapshot(
  const std::string & yaml_path,
  const std::string & raw_tool_profile)
{
  const std::string tool_profile = normalize_tool_profile(raw_tool_profile);
  GravitySnapshot snap;
  snap.tool_profile = tool_profile;
  if (yaml_path.empty() || tool_profile == "uncalibrated") {
    return snap;
  }
  try {
    YAML::Node root = YAML::LoadFile(expand_user_path(yaml_path));
    if (!root["profiles"] || !root["profiles"][tool_profile]) {
      return snap;
    }
    YAML::Node node = root["profiles"][tool_profile];
    const bool calibrated = node["calibrated"] && node["calibrated"].as<bool>(false);
    if (!calibrated) {
      return snap;
    }
    if (!read_finite_vec3(node, "force_bias", snap.force_bias) ||
        !read_finite_vec3(node, "gravity_base", snap.gravity_base) ||
        !read_finite_vec3(node, "com_sensor", snap.com_sensor) ||
        !read_finite_vec3(node, "torque_bias", snap.torque_bias))
    {
      snap.force_bias.clear();
      snap.gravity_base.clear();
      snap.com_sensor.clear();
      snap.torque_bias.clear();
      snap.valid = false;
      return snap;
    }
    const double rf = node["residual_force_rms"] ? node["residual_force_rms"].as<double>() : 0.0;
    const double rt = node["residual_torque_rms"] ? node["residual_torque_rms"].as<double>() : 0.0;
    if (!std::isfinite(rf) || !std::isfinite(rt)) {
      snap.valid = false;
      return snap;
    }
    snap.residual_force_rms = rf;
    snap.residual_torque_rms = rt;
    snap.calibrated_at = node["calibrated_at"] ? node["calibrated_at"].as<std::string>("") : "";
    snap.valid = true;
  } catch (const std::exception &) {
    snap.force_bias.clear();
    snap.gravity_base.clear();
    snap.com_sensor.clear();
    snap.torque_bias.clear();
    snap.valid = false;
  }
  return snap;
}

std::string get_hostname_str()
{
  char buf[256] = {0};
  if (gethostname(buf, sizeof(buf) - 1) == 0) {
    return std::string(buf);
  }
  return "unknown";
}

}  // namespace

class FolderRecorderNode : public rclcpp::Node
{
public:
  FolderRecorderNode()
  : Node("folder_recorder_node")
  {
    this->declare_parameter<std::string>("output_root_dir", "");
    this->declare_parameter<double>("min_free_disk_gb", 10.0);
    this->declare_parameter<bool>("enable_depth", false);
    this->declare_parameter<bool>("auto_start", false);
    this->declare_parameter<std::string>("auto_session_name", "");
    this->declare_parameter<int>("jpeg_quality", 95);
    this->declare_parameter<int>("png_compression", 1);
    this->declare_parameter<int>("max_csv_queue_size", 100000);
    this->declare_parameter<int>("max_image_queue_size", 120);
    this->declare_parameter<int>("flush_interval_ms", 500);
    this->declare_parameter<std::string>("tool_profile", "uncalibrated");
    this->declare_parameter<std::string>("gravity_params_file", "");
    this->declare_parameter<std::vector<std::string>>(
      "camera_names", {"cam_wrist", "cam_overhead"});
    this->declare_parameter<std::vector<bool>>("camera_enabled", {true, true});
    this->declare_parameter<std::vector<std::string>>("camera_serials", {"", ""});
    this->declare_parameter<double>("robot_state_stale_sec", 0.5);
    this->declare_parameter<double>("camera_stale_sec", 1.0);
    this->declare_parameter<double>("max_clock_skew_sec", 0.5);

    FolderWriterConfig cfg;
    const std::string param_root = this->get_parameter("output_root_dir").as_string();
    cfg.output_root_dir = param_root.empty() ? resolve_default_output_root_dir() : param_root;
    cfg.min_free_disk_gb = this->get_parameter("min_free_disk_gb").as_double();
    cfg.jpeg_quality = static_cast<int>(this->get_parameter("jpeg_quality").as_int());
    cfg.png_compression = static_cast<int>(this->get_parameter("png_compression").as_int());
    cfg.max_csv_queue_size =
      static_cast<std::size_t>(std::max<int64_t>(1000, this->get_parameter("max_csv_queue_size").as_int()));
    cfg.max_image_queue_size =
      static_cast<std::size_t>(std::max<int64_t>(10, this->get_parameter("max_image_queue_size").as_int()));
    cfg.flush_interval_ms = static_cast<int>(this->get_parameter("flush_interval_ms").as_int());

    default_enable_depth_ = this->get_parameter("enable_depth").as_bool();
    auto_start_ = this->get_parameter("auto_start").as_bool();
    auto_session_name_ = this->get_parameter("auto_session_name").as_string();
    tool_profile_param_ = normalize_tool_profile(this->get_parameter("tool_profile").as_string());
    gravity_params_file_ = this->get_parameter("gravity_params_file").as_string();
    robot_stale_sec_ = this->get_parameter("robot_state_stale_sec").as_double();
    camera_stale_sec_ = this->get_parameter("camera_stale_sec").as_double();
    max_clock_skew_sec_ = this->get_parameter("max_clock_skew_sec").as_double();

    const auto cam_names = this->get_parameter("camera_names").as_string_array();
    const auto cam_enabled = this->get_parameter("camera_enabled").as_bool_array();
    const auto cam_serials = this->get_parameter("camera_serials").as_string_array();
    for (std::size_t i = 0; i < cam_names.size(); ++i) {
      const bool enabled = i < cam_enabled.size() ? cam_enabled[i] : true;
      const std::string serial = i < cam_serials.size() ? cam_serials[i] : "";
      if (enabled && !cam_names[i].empty()) {
        cameras_.push_back(CameraConfigEntry{cam_names[i], serial});
      }
    }

    writer_ = std::make_unique<FolderSessionWriter>(cfg);

    status_pub_ = this->create_publisher<rm_screw_interfaces::msg::RecorderStatus>(
      "/data_recorder/status", 10);
    control_srv_ = this->create_service<rm_screw_interfaces::srv::RecordControl>(
      "/data_recorder/control",
      std::bind(&FolderRecorderNode::handle_control, this, std::placeholders::_1, std::placeholders::_2));

    auto robot_qos = rclcpp::QoS(rclcpp::KeepLast(200));
    auto arm_status_qos = rclcpp::SensorDataQoS().keep_last(200);
    auto opt_qos = rclcpp::QoS(rclcpp::KeepLast(50));
    auto cam_qos = rclcpp::SensorDataQoS();

    // 1. /joint_states
    sub_joint_states_ = this->create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", robot_qos,
      [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
        const int64_t wall_ns = wall_now_ns();
        const int64_t mono_ns = mono_now_ns();
        mark_robot_rx(mono_ns, true);
        if (!writer_->is_recording()) {
          return;
        }
        const uint64_t seq = ++seq_joint_states_;
        std::ostringstream oss;
        oss << std::setprecision(9)
            << seq << ',' << wall_ns << ',' << mono_ns << ',' << stamp_to_ns(msg->header.stamp);
        append_fixed_6(oss, msg->position);
        writer_->enqueue_csv(
          "joint_states", "/joint_states",
          "seq,recv_wall_ns,recv_mono_ns,header_stamp_ns,j1_rad,j2_rad,j3_rad,j4_rad,j5_rad,j6_rad",
          oss.str(), wall_ns, mono_ns);
      });

    // 2. /rm_driver/udp_joint_speed
    sub_joint_speed_ = this->create_subscription<rm_ros_interfaces::msg::Jointspeed>(
      "/rm_driver/udp_joint_speed", robot_qos,
      [this](const rm_ros_interfaces::msg::Jointspeed::SharedPtr msg) {
        const int64_t wall_ns = wall_now_ns();
        const int64_t mono_ns = mono_now_ns();
        mark_robot_rx(mono_ns, false);
        if (!writer_->is_recording()) {
          return;
        }
        const uint64_t seq = ++seq_joint_speed_;
        std::ostringstream oss;
        oss << std::setprecision(9) << seq << ',' << wall_ns << ',' << mono_ns;
        append_fixed_6(oss, msg->joint_speed);
        writer_->enqueue_csv(
          "joint_speed", "/rm_driver/udp_joint_speed",
          "seq,recv_wall_ns,recv_mono_ns,j1_deg_s,j2_deg_s,j3_deg_s,j4_deg_s,j5_deg_s,j6_deg_s",
          oss.str(), wall_ns, mono_ns);
      });

    // 3. /rm_driver/udp_arm_position
    sub_arm_pos_ = this->create_subscription<geometry_msgs::msg::Pose>(
      "/rm_driver/udp_arm_position", robot_qos,
      [this](const geometry_msgs::msg::Pose::SharedPtr msg) {
        const int64_t wall_ns = wall_now_ns();
        const int64_t mono_ns = mono_now_ns();
        mark_robot_rx(mono_ns, false);
        if (!writer_->is_recording()) {
          return;
        }
        const uint64_t seq = ++seq_arm_pos_;
        std::ostringstream oss;
        oss << std::setprecision(9)
            << seq << ',' << wall_ns << ',' << mono_ns << ','
            << msg->position.x << ',' << msg->position.y << ',' << msg->position.z << ','
            << msg->orientation.x << ',' << msg->orientation.y << ','
            << msg->orientation.z << ',' << msg->orientation.w;
        writer_->enqueue_csv(
          "end_effector_pose", "/rm_driver/udp_arm_position",
          "seq,recv_wall_ns,recv_mono_ns,pos_x_m,pos_y_m,pos_z_m,qx,qy,qz,qw",
          oss.str(), wall_ns, mono_ns);
      });

    // 4. /rm_driver/udp_six_force
    sub_six_force_ = this->create_subscription<rm_ros_interfaces::msg::Sixforce>(
      "/rm_driver/udp_six_force", robot_qos,
      [this](const rm_ros_interfaces::msg::Sixforce::SharedPtr msg) {
        const int64_t wall_ns = wall_now_ns();
        const int64_t mono_ns = mono_now_ns();
        mark_robot_rx(mono_ns, false);
        if (!writer_->is_recording()) {
          return;
        }
        const uint64_t seq = ++seq_six_force_;
        std::ostringstream oss;
        oss << std::setprecision(9)
            << seq << ',' << wall_ns << ',' << mono_ns << ','
            << msg->force_fx << ',' << msg->force_fy << ',' << msg->force_fz << ','
            << msg->force_mx << ',' << msg->force_my << ',' << msg->force_mz;
        writer_->enqueue_csv(
          "six_force_raw", "/rm_driver/udp_six_force",
          "seq,recv_wall_ns,recv_mono_ns,fx,fy,fz,mx,my,mz",
          oss.str(), wall_ns, mono_ns);
      });

    // 5. /rm_driver/udp_six_zero_force
    sub_six_zero_force_ = this->create_subscription<rm_ros_interfaces::msg::Sixforce>(
      "/rm_driver/udp_six_zero_force", robot_qos,
      [this](const rm_ros_interfaces::msg::Sixforce::SharedPtr msg) {
        const int64_t wall_ns = wall_now_ns();
        const int64_t mono_ns = mono_now_ns();
        mark_robot_rx(mono_ns, false);
        if (!writer_->is_recording()) {
          return;
        }
        const uint64_t seq = ++seq_six_zero_force_;
        std::ostringstream oss;
        oss << std::setprecision(9)
            << seq << ',' << wall_ns << ',' << mono_ns << ','
            << msg->force_fx << ',' << msg->force_fy << ',' << msg->force_fz << ','
            << msg->force_mx << ',' << msg->force_my << ',' << msg->force_mz;
        writer_->enqueue_csv(
          "six_force_zero", "/rm_driver/udp_six_zero_force",
          "seq,recv_wall_ns,recv_mono_ns,fx,fy,fz,mx,my,mz",
          oss.str(), wall_ns, mono_ns);
      });

    // 6. /rm_driver/udp_arm_coordinate
    sub_arm_coord_ = this->create_subscription<std_msgs::msg::UInt16>(
      "/rm_driver/udp_arm_coordinate", robot_qos,
      [this](const std_msgs::msg::UInt16::SharedPtr msg) {
        const int64_t wall_ns = wall_now_ns();
        const int64_t mono_ns = mono_now_ns();
        mark_robot_rx(mono_ns, false);
        if (!writer_->is_recording()) {
          return;
        }
        const uint64_t seq = ++seq_arm_coord_;
        std::ostringstream oss;
        oss << seq << ',' << wall_ns << ',' << mono_ns << ',' << msg->data;
        writer_->enqueue_csv(
          "force_coordinate", "/rm_driver/udp_arm_coordinate",
          "seq,recv_wall_ns,recv_mono_ns,coordinate",
          oss.str(), wall_ns, mono_ns);
      });

    // 7. /rm_driver/udp_joint_current
    sub_joint_current_ = this->create_subscription<rm_ros_interfaces::msg::Jointcurrent>(
      "/rm_driver/udp_joint_current", robot_qos,
      [this](const rm_ros_interfaces::msg::Jointcurrent::SharedPtr msg) {
        const int64_t wall_ns = wall_now_ns();
        const int64_t mono_ns = mono_now_ns();
        mark_robot_rx(mono_ns, false);
        if (!writer_->is_recording()) {
          return;
        }
        const uint64_t seq = ++seq_joint_current_;
        std::ostringstream oss;
        oss << std::setprecision(9) << seq << ',' << wall_ns << ',' << mono_ns;
        append_fixed_6(oss, msg->joint_current);
        writer_->enqueue_csv(
          "joint_current", "/rm_driver/udp_joint_current",
          "seq,recv_wall_ns,recv_mono_ns,j1_mA,j2_mA,j3_mA,j4_mA,j5_mA,j6_mA",
          oss.str(), wall_ns, mono_ns);
      });

    // 8. /rm_driver/udp_joint_voltage
    sub_joint_voltage_ = this->create_subscription<rm_ros_interfaces::msg::Jointvoltage>(
      "/rm_driver/udp_joint_voltage", robot_qos,
      [this](const rm_ros_interfaces::msg::Jointvoltage::SharedPtr msg) {
        const int64_t wall_ns = wall_now_ns();
        const int64_t mono_ns = mono_now_ns();
        mark_robot_rx(mono_ns, false);
        if (!writer_->is_recording()) {
          return;
        }
        const uint64_t seq = ++seq_joint_voltage_;
        std::ostringstream oss;
        oss << std::setprecision(9) << seq << ',' << wall_ns << ',' << mono_ns;
        append_fixed_6(oss, msg->joint_voltage);
        writer_->enqueue_csv(
          "joint_voltage", "/rm_driver/udp_joint_voltage",
          "seq,recv_wall_ns,recv_mono_ns,j1_V,j2_V,j3_V,j4_V,j5_V,j6_V",
          oss.str(), wall_ns, mono_ns);
      });

    // 9. /rm_driver/udp_joint_temperature
    sub_joint_temp_ = this->create_subscription<rm_ros_interfaces::msg::Jointtemperature>(
      "/rm_driver/udp_joint_temperature", robot_qos,
      [this](const rm_ros_interfaces::msg::Jointtemperature::SharedPtr msg) {
        const int64_t wall_ns = wall_now_ns();
        const int64_t mono_ns = mono_now_ns();
        mark_robot_rx(mono_ns, false);
        if (!writer_->is_recording()) {
          return;
        }
        const uint64_t seq = ++seq_joint_temp_;
        std::ostringstream oss;
        oss << std::setprecision(9) << seq << ',' << wall_ns << ',' << mono_ns;
        append_fixed_6(oss, msg->joint_temperature);
        writer_->enqueue_csv(
          "joint_temperature", "/rm_driver/udp_joint_temperature",
          "seq,recv_wall_ns,recv_mono_ns,j1_C,j2_C,j3_C,j4_C,j5_C,j6_C",
          oss.str(), wall_ns, mono_ns);
      });

    // 10. /rm_driver/udp_joint_en_flag
    sub_joint_en_ = this->create_subscription<rm_ros_interfaces::msg::Jointenflag>(
      "/rm_driver/udp_joint_en_flag", robot_qos,
      [this](const rm_ros_interfaces::msg::Jointenflag::SharedPtr msg) {
        const int64_t wall_ns = wall_now_ns();
        const int64_t mono_ns = mono_now_ns();
        mark_robot_rx(mono_ns, false);
        if (!writer_->is_recording()) {
          return;
        }
        const uint64_t seq = ++seq_joint_en_;
        std::ostringstream oss;
        oss << seq << ',' << wall_ns << ',' << mono_ns;
        for (std::size_t i = 0; i < 6; ++i) {
          oss << ',' << (i < msg->joint_en_flag.size() ? (msg->joint_en_flag[i] ? 1 : 0) : 0);
        }
        writer_->enqueue_csv(
          "joint_en_flag", "/rm_driver/udp_joint_en_flag",
          "seq,recv_wall_ns,recv_mono_ns,j1_en,j2_en,j3_en,j4_en,j5_en,j6_en",
          oss.str(), wall_ns, mono_ns);
      });

    // 11. /rm_driver/udp_joint_error_code
    sub_joint_err_ = this->create_subscription<rm_ros_interfaces::msg::Jointerrorcode>(
      "/rm_driver/udp_joint_error_code", robot_qos,
      [this](const rm_ros_interfaces::msg::Jointerrorcode::SharedPtr msg) {
        const int64_t wall_ns = wall_now_ns();
        const int64_t mono_ns = mono_now_ns();
        mark_robot_rx(mono_ns, false);
        if (!writer_->is_recording()) {
          return;
        }
        const uint64_t seq = ++seq_joint_err_;
        std::ostringstream oss;
        oss << seq << ',' << wall_ns << ',' << mono_ns;
        for (std::size_t i = 0; i < 6; ++i) {
          oss << ',' << (i < msg->joint_error.size() ? msg->joint_error[i] : 65535);
        }
        writer_->enqueue_csv(
          "joint_error_code", "/rm_driver/udp_joint_error_code",
          "seq,recv_wall_ns,recv_mono_ns,j1_err,j2_err,j3_err,j4_err,j5_err,j6_err",
          oss.str(), wall_ns, mono_ns);
      });

    // 12. /rm_driver/udp_arm_current_status (Gen-3 rm_driver publishes BEST_EFFORT)
    sub_arm_status_ = this->create_subscription<rm_ros_interfaces::msg::Armcurrentstatus>(
      "/rm_driver/udp_arm_current_status", arm_status_qos,
      [this](const rm_ros_interfaces::msg::Armcurrentstatus::SharedPtr msg) {
        const int64_t wall_ns = wall_now_ns();
        const int64_t mono_ns = mono_now_ns();
        mark_robot_rx(mono_ns, false);
        if (!writer_->is_recording()) {
          return;
        }
        const uint64_t seq = ++seq_arm_status_;
        std::ostringstream oss;
        oss << seq << ',' << wall_ns << ',' << mono_ns << ',' << msg->arm_current_status;
        writer_->enqueue_csv(
          "arm_status", "/rm_driver/udp_arm_current_status",
          "seq,recv_wall_ns,recv_mono_ns,arm_current_status",
          oss.str(), wall_ns, mono_ns);
      });

    // Live tool profile tracking from /synced_robot_state
    sub_synced_state_ = this->create_subscription<rm_screw_interfaces::msg::SyncedRobotState>(
      "/synced_robot_state", opt_qos,
      [this](const rm_screw_interfaces::msg::SyncedRobotState::SharedPtr msg) {
        if (msg->active_tool_profile.empty()) {
          return;
        }
        std::lock_guard<std::mutex> lock(tool_mutex_);
        tool_profile_synced_ = normalize_tool_profile(msg->active_tool_profile);
        last_synced_profile_mono_ = mono_now_ns();
      });

    // Optional 13. /tool_manager/state
    sub_tool_state_ = this->create_subscription<rm_screw_interfaces::msg::ToolSystemState>(
      "/tool_manager/state", opt_qos,
      [this](const rm_screw_interfaces::msg::ToolSystemState::SharedPtr msg) {
        const int64_t wall_ns = wall_now_ns();
        const int64_t mono_ns = mono_now_ns();
        if (msg->state_valid && !msg->active_tool_id.empty()) {
          std::lock_guard<std::mutex> lock(tool_mutex_);
          tool_profile_manager_ = normalize_tool_profile(msg->active_tool_id);
        }
        if (!writer_->is_recording()) {
          return;
        }
        const uint64_t seq = ++seq_tool_state_;
        std::ostringstream oss;
        oss << std::setprecision(9)
            << seq << ',' << wall_ns << ',' << mono_ns << ',' << stamp_to_ns(msg->header.stamp) << ','
            << csv_escape(msg->active_tool_id) << ','
            << (msg->quicklink_locked ? 1 : 0) << ','
            << (msg->quicklink_power_on ? 1 : 0) << ','
            << msg->suction_vacuum_kpa << ','
            << (msg->suction_attached ? 1 : 0) << ','
            << msg->gripper_position << ','
            << (msg->gripper_grasped ? 1 : 0) << ','
            << (msg->screwdriver_running ? 1 : 0) << ','
            << (msg->screwdriver_torque ? 1 : 0) << ','
            << csv_escape(msg->screwdriver_phase) << ','
            << (msg->screwdriver_link_ok ? 1 : 0) << ','
            << (msg->state_valid ? 1 : 0);
        writer_->enqueue_csv(
          "tool_state", "/tool_manager/state",
          "seq,recv_wall_ns,recv_mono_ns,header_stamp_ns,active_tool_id,quicklink_locked,"
          "quicklink_power_on,suction_vacuum_kpa,suction_attached,gripper_position,"
          "gripper_grasped,screwdriver_running,screwdriver_torque,screwdriver_phase,"
          "screwdriver_link_ok,state_valid",
          oss.str(), wall_ns, mono_ns);
      });

    // Optional 14. /spacenav/twist
    sub_spacemouse_twist_ = this->create_subscription<geometry_msgs::msg::Twist>(
      "/spacenav/twist", opt_qos,
      [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
        const int64_t wall_ns = wall_now_ns();
        const int64_t mono_ns = mono_now_ns();
        if (!writer_->is_recording()) {
          return;
        }
        const uint64_t seq = ++seq_spacemouse_twist_;
        std::ostringstream oss;
        oss << std::setprecision(9)
            << seq << ',' << wall_ns << ',' << mono_ns << ','
            << msg->linear.x << ',' << msg->linear.y << ',' << msg->linear.z << ','
            << msg->angular.x << ',' << msg->angular.y << ',' << msg->angular.z;
        writer_->enqueue_csv(
          "spacemouse_twist", "/spacenav/twist",
          "seq,recv_wall_ns,recv_mono_ns,vx,vy,vz,wx,wy,wz",
          oss.str(), wall_ns, mono_ns);
      });

    // Optional 15. /spacenav/joy
    sub_spacemouse_joy_ = this->create_subscription<sensor_msgs::msg::Joy>(
      "/spacenav/joy", opt_qos,
      [this](const sensor_msgs::msg::Joy::SharedPtr msg) {
        const int64_t wall_ns = wall_now_ns();
        const int64_t mono_ns = mono_now_ns();
        if (!writer_->is_recording()) {
          return;
        }
        const uint64_t seq = ++seq_spacemouse_joy_;
        std::ostringstream axes_oss;
        axes_oss << std::setprecision(6);
        for (std::size_t i = 0; i < msg->axes.size(); ++i) {
          if (i > 0) axes_oss << ';';
          axes_oss << msg->axes[i];
        }
        std::ostringstream btn_oss;
        for (std::size_t i = 0; i < msg->buttons.size(); ++i) {
          if (i > 0) btn_oss << ';';
          btn_oss << msg->buttons[i];
        }
        std::ostringstream oss;
        oss << seq << ',' << wall_ns << ',' << mono_ns << ',' << stamp_to_ns(msg->header.stamp)
            << ',' << csv_escape(axes_oss.str()) << ',' << csv_escape(btn_oss.str());
        writer_->enqueue_csv(
          "spacemouse_joy", "/spacenav/joy",
          "seq,recv_wall_ns,recv_mono_ns,header_stamp_ns,axes,buttons",
          oss.str(), wall_ns, mono_ns);
      });

    // Camera subscriptions (SensorDataQoS = BEST_EFFORT)
    for (const auto & cam : cameras_) {
      const std::string rgb_topic = "/" + cam.name + "/color/image_raw";
      const std::string rgb_info_topic = "/" + cam.name + "/color/camera_info";
      const std::string depth_topic = "/" + cam.name + "/aligned_depth_to_color/image_raw";
      const std::string depth_info_topic = "/" + cam.name + "/aligned_depth_to_color/camera_info";

      cam_subs_.push_back(this->create_subscription<sensor_msgs::msg::Image>(
        rgb_topic, cam_qos,
        [this, cam_name = cam.name, rgb_topic](const sensor_msgs::msg::Image::SharedPtr msg) {
          const int64_t wall_ns = wall_now_ns();
          const int64_t mono_ns = mono_now_ns();
          const int64_t hdr_ns = stamp_to_ns(msg->header.stamp);
          mark_camera_rx(rgb_topic, mono_ns, wall_ns, hdr_ns);
          if (!writer_->is_recording()) {
            return;
          }
          writer_->enqueue_image(
            cam_name, false, rgb_topic, wall_ns, mono_ns, hdr_ns,
            msg->width, msg->height, msg->step, msg->encoding, msg->data);
        }));

      cam_info_subs_.push_back(this->create_subscription<sensor_msgs::msg::CameraInfo>(
        rgb_info_topic, cam_qos,
        [this, cam_name = cam.name](const sensor_msgs::msg::CameraInfo::SharedPtr msg) {
          if (!writer_->is_recording()) {
            return;
          }
          writer_->save_camera_info_once(cam_name, false, serialize_camera_info_yaml(*msg));
        }));

      cam_subs_.push_back(this->create_subscription<sensor_msgs::msg::Image>(
        depth_topic, cam_qos,
        [this, cam_name = cam.name, depth_topic](const sensor_msgs::msg::Image::SharedPtr msg) {
          const int64_t wall_ns = wall_now_ns();
          const int64_t mono_ns = mono_now_ns();
          const int64_t hdr_ns = stamp_to_ns(msg->header.stamp);
          mark_camera_rx(depth_topic, mono_ns, wall_ns, hdr_ns);
          if (!writer_->is_recording() || !writer_->active_include_depth()) {
            return;
          }
          writer_->enqueue_image(
            cam_name, true, depth_topic, wall_ns, mono_ns, hdr_ns,
            msg->width, msg->height, msg->step, msg->encoding, msg->data);
        }));

      cam_info_subs_.push_back(this->create_subscription<sensor_msgs::msg::CameraInfo>(
        depth_info_topic, cam_qos,
        [this, cam_name = cam.name](const sensor_msgs::msg::CameraInfo::SharedPtr msg) {
          if (!writer_->is_recording() || !writer_->active_include_depth()) {
            return;
          }
          writer_->save_camera_info_once(cam_name, true, serialize_camera_info_yaml(*msg));
        }));
    }

    status_timer_ = this->create_wall_timer(
      std::chrono::seconds(1),
      std::bind(&FolderRecorderNode::publish_status, this));

    if (auto_start_) {
      auto_start_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(500),
        [this]() {
          if (auto_start_timer_) {
            auto_start_timer_->cancel();
          }
          auto [ok, path, msg] = start_recording_session(auto_session_name_, default_enable_depth_);
          if (ok) {
            RCLCPP_INFO(this->get_logger(), "Auto-started folder recording: %s", path.c_str());
          } else {
            RCLCPP_ERROR(this->get_logger(), "Auto-start failed: %s", msg.c_str());
          }
        });
    }

    RCLCPP_INFO(
      this->get_logger(),
      "folder_recorder_node ready (root=%s, jpeg_q=%d, png_comp=%d, cameras=%zu)",
      expand_user_path(cfg.output_root_dir).c_str(),
      cfg.jpeg_quality,
      cfg.png_compression,
      cameras_.size());
  }

  ~FolderRecorderNode() override
  {
    if (writer_ && writer_->is_recording()) {
      writer_->stop_session();
    }
  }

private:
  std::string resolve_active_tool_profile()
  {
    const int64_t now_mono = mono_now_ns();
    std::lock_guard<std::mutex> lock(tool_mutex_);
    if (last_synced_profile_mono_ > 0 &&
        (now_mono - last_synced_profile_mono_) <= 2000000000LL &&
        tool_profile_synced_ != "uncalibrated")
    {
      return tool_profile_synced_;
    }
    if (!tool_profile_manager_.empty() && tool_profile_manager_ != "uncalibrated") {
      return tool_profile_manager_;
    }
    return tool_profile_param_;
  }

  void reset_seq_counters()
  {
    seq_joint_states_.store(0);
    seq_joint_speed_.store(0);
    seq_arm_pos_.store(0);
    seq_six_force_.store(0);
    seq_six_zero_force_.store(0);
    seq_arm_coord_.store(0);
    seq_joint_current_.store(0);
    seq_joint_voltage_.store(0);
    seq_joint_temp_.store(0);
    seq_joint_en_.store(0);
    seq_joint_err_.store(0);
    seq_arm_status_.store(0);
    seq_tool_state_.store(0);
    seq_spacemouse_twist_.store(0);
    seq_spacemouse_joy_.store(0);
  }

  std::tuple<bool, std::string, std::string> start_recording_session(
    const std::string & session_name,
    bool include_depth)
  {
    const std::string active_profile = resolve_active_tool_profile();
    SessionStartMeta meta;
    meta.tool_profile = active_profile;
    meta.gravity_snapshot = load_gravity_snapshot(gravity_params_file_, active_profile);
    meta.cameras = cameras_;
    const char * distro = std::getenv("ROS_DISTRO");
    meta.ros_distro = distro != nullptr ? std::string(distro) : "unknown";
    meta.hostname = get_hostname_str();
    auto res = writer_->start_session(session_name, include_depth, meta);
    if (std::get<0>(res)) {
      reset_seq_counters();
      RCLCPP_INFO(
        this->get_logger(),
        "Folder recording STARTED: dir=%s, include_depth=%s, tool_profile=%s",
        std::get<1>(res).c_str(),
        include_depth ? "true" : "false",
        active_profile.c_str());
    }
    return res;
  }

  void handle_control(
    const std::shared_ptr<rm_screw_interfaces::srv::RecordControl::Request> req,
    std::shared_ptr<rm_screw_interfaces::srv::RecordControl::Response> res)
  {
    if (req->start) {
      auto [ok, path, msg] = start_recording_session(req->session_name, req->include_depth);
      res->success = ok;
      res->bag_path = path;
      res->message = msg;
    } else {
      auto [ok, path, msg] = writer_->stop_session();
      if (ok) {
        RCLCPP_INFO(this->get_logger(), "Folder recording STOPPED: dir=%s (%s)", path.c_str(), msg.c_str());
      }
      res->success = ok;
      res->bag_path = path;
      res->message = msg;
    }
  }

  void mark_robot_rx(int64_t mono_ns, bool is_joint_states)
  {
    std::lock_guard<std::mutex> lock(health_mutex_);
    last_robot_rx_mono_ = mono_ns;
    if (is_joint_states) {
      joint_state_rx_times_.push_back(mono_ns);
      while (joint_state_rx_times_.size() > 400 ||
             (!joint_state_rx_times_.empty() && (mono_ns - joint_state_rx_times_.front()) > 1000000000LL))
      {
        joint_state_rx_times_.pop_front();
      }
    }
  }

  void mark_camera_rx(const std::string & topic, int64_t mono_ns, int64_t wall_ns, int64_t hdr_ns)
  {
    const double skew_sec =
      hdr_ns > 0 ? std::abs(static_cast<double>(wall_ns - hdr_ns)) * 1e-9 : std::numeric_limits<double>::infinity();
    std::lock_guard<std::mutex> lock(health_mutex_);
    cam_last_rx_mono_[topic] = mono_ns;
    cam_clock_skew_sec_[topic] = skew_sec;
  }

  void publish_status()
  {
    const int64_t now_mono = mono_now_ns();
    rm_screw_interfaces::msg::RecorderStatus msg;
    msg.header.stamp = this->get_clock()->now();
    msg.header.frame_id = "host";

    msg.is_recording = writer_->is_recording();
    msg.session_name = writer_->session_name();
    msg.bag_path = writer_->session_dir();
    msg.duration_sec = writer_->current_duration_sec();
    msg.include_depth = msg.is_recording ? writer_->active_include_depth() : default_enable_depth_;
    msg.free_disk_gb = writer_->free_disk_gb();

    std::vector<std::string> warnings;
    if (msg.free_disk_gb < this->get_parameter("min_free_disk_gb").as_double()) {
      std::ostringstream oss;
      oss << std::fixed << std::setprecision(2) << "Low disk space: " << msg.free_disk_gb << " GB";
      warnings.push_back(oss.str());
    }

    const uint64_t dropped = writer_->total_dropped();
    if (dropped > 0) {
      warnings.push_back("Queue dropped " + std::to_string(dropped) + " message(s)");
    }

    {
      std::lock_guard<std::mutex> lock(health_mutex_);
      msg.robot_state_online =
        last_robot_rx_mono_ > 0 &&
        (static_cast<double>(now_mono - last_robot_rx_mono_) * 1e-9) <= robot_stale_sec_;
      while (!joint_state_rx_times_.empty() &&
             (now_mono - joint_state_rx_times_.front()) > 1000000000LL)
      {
        joint_state_rx_times_.pop_front();
      }
      msg.robot_state_hz =
        msg.robot_state_online ? static_cast<double>(joint_state_rx_times_.size()) : 0.0;

      if (msg.is_recording && !msg.robot_state_online) {
        warnings.push_back("Robot topics offline during recording");
      }

      for (const auto & cam : cameras_) {
        const std::string rgb_topic = "/" + cam.name + "/color/image_raw";
        auto it = cam_last_rx_mono_.find(rgb_topic);
        const bool online =
          it != cam_last_rx_mono_.end() &&
          (static_cast<double>(now_mono - it->second) * 1e-9) <= camera_stale_sec_;
        if (online) {
          msg.online_camera_topics.push_back(rgb_topic);
          const double skew = cam_clock_skew_sec_[rgb_topic];
          if (!std::isfinite(skew)) {
            warnings.push_back(rgb_topic + " unstamped frame (header.stamp=0)");
          } else if (skew > max_clock_skew_sec_) {
            std::ostringstream oss;
            oss << std::fixed << std::setprecision(3) << rgb_topic << " clock skew " << skew << "s";
            warnings.push_back(oss.str());
          }
        } else if (msg.is_recording) {
          warnings.push_back(rgb_topic + " offline during recording");
        }
      }
    }

    msg.warnings = std::move(warnings);
    status_pub_->publish(msg);
  }

  std::unique_ptr<FolderSessionWriter> writer_;
  bool default_enable_depth_{false};
  bool auto_start_{false};
  std::string auto_session_name_;
  std::string tool_profile_param_;
  std::string gravity_params_file_;
  double robot_stale_sec_{0.5};
  double camera_stale_sec_{1.0};
  double max_clock_skew_sec_{0.5};
  std::vector<CameraConfigEntry> cameras_;

  std::mutex tool_mutex_;
  std::string tool_profile_synced_{"uncalibrated"};
  int64_t last_synced_profile_mono_{0};
  std::string tool_profile_manager_{"uncalibrated"};

  rclcpp::Publisher<rm_screw_interfaces::msg::RecorderStatus>::SharedPtr status_pub_;
  rclcpp::Service<rm_screw_interfaces::srv::RecordControl>::SharedPtr control_srv_;
  rclcpp::TimerBase::SharedPtr status_timer_;
  rclcpp::TimerBase::SharedPtr auto_start_timer_;

  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_joint_states_;
  rclcpp::Subscription<rm_ros_interfaces::msg::Jointspeed>::SharedPtr sub_joint_speed_;
  rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr sub_arm_pos_;
  rclcpp::Subscription<rm_ros_interfaces::msg::Sixforce>::SharedPtr sub_six_force_;
  rclcpp::Subscription<rm_ros_interfaces::msg::Sixforce>::SharedPtr sub_six_zero_force_;
  rclcpp::Subscription<std_msgs::msg::UInt16>::SharedPtr sub_arm_coord_;
  rclcpp::Subscription<rm_ros_interfaces::msg::Jointcurrent>::SharedPtr sub_joint_current_;
  rclcpp::Subscription<rm_ros_interfaces::msg::Jointvoltage>::SharedPtr sub_joint_voltage_;
  rclcpp::Subscription<rm_ros_interfaces::msg::Jointtemperature>::SharedPtr sub_joint_temp_;
  rclcpp::Subscription<rm_ros_interfaces::msg::Jointenflag>::SharedPtr sub_joint_en_;
  rclcpp::Subscription<rm_ros_interfaces::msg::Jointerrorcode>::SharedPtr sub_joint_err_;
  rclcpp::Subscription<rm_ros_interfaces::msg::Armcurrentstatus>::SharedPtr sub_arm_status_;
  rclcpp::Subscription<rm_screw_interfaces::msg::SyncedRobotState>::SharedPtr sub_synced_state_;
  rclcpp::Subscription<rm_screw_interfaces::msg::ToolSystemState>::SharedPtr sub_tool_state_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_spacemouse_twist_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr sub_spacemouse_joy_;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr> cam_subs_;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr> cam_info_subs_;

  std::atomic<uint64_t> seq_joint_states_{0};
  std::atomic<uint64_t> seq_joint_speed_{0};
  std::atomic<uint64_t> seq_arm_pos_{0};
  std::atomic<uint64_t> seq_six_force_{0};
  std::atomic<uint64_t> seq_six_zero_force_{0};
  std::atomic<uint64_t> seq_arm_coord_{0};
  std::atomic<uint64_t> seq_joint_current_{0};
  std::atomic<uint64_t> seq_joint_voltage_{0};
  std::atomic<uint64_t> seq_joint_temp_{0};
  std::atomic<uint64_t> seq_joint_en_{0};
  std::atomic<uint64_t> seq_joint_err_{0};
  std::atomic<uint64_t> seq_arm_status_{0};
  std::atomic<uint64_t> seq_tool_state_{0};
  std::atomic<uint64_t> seq_spacemouse_twist_{0};
  std::atomic<uint64_t> seq_spacemouse_joy_{0};

  std::mutex health_mutex_;
  int64_t last_robot_rx_mono_{0};
  std::deque<int64_t> joint_state_rx_times_;
  std::unordered_map<std::string, int64_t> cam_last_rx_mono_;
  std::unordered_map<std::string, double> cam_clock_skew_sec_;
};

}  // namespace rm_data_recorder

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rm_data_recorder::FolderRecorderNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
