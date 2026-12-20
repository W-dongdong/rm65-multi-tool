#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdlib>
#include <ctime>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <yaml-cpp/yaml.h>

#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rm_ros_interfaces/msg/cartepos.hpp"
#include "rm_ros_interfaces/msg/jointpos.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "sensor_msgs/msg/joy.hpp"
#include "std_msgs/msg/empty.hpp"

#include "rm_spacemouse_teleop/teleop_kinematics.hpp"

namespace fs = std::filesystem;

namespace rm_spacemouse_teleop
{

namespace
{

inline int64_t mono_now_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

std::string format_iso_now()
{
  const auto now = std::chrono::system_clock::now();
  const std::time_t tt = std::chrono::system_clock::to_time_t(now);
  std::tm local_tm{};
  localtime_r(&tt, &local_tm);
  char buf[64];
  std::strftime(buf, sizeof(buf), "%Y-%m-%dT%H:%M:%S%z", &local_tm);
  std::string s(buf);
  if (s.size() >= 5) {
    s.insert(s.size() - 2, ":");
  }
  return s;
}

std::string expand_user(const std::string & path)
{
  if (path.empty()) {
    return path;
  }
  if (path[0] == '~' && (path.size() == 1 || path[1] == '/')) {
    const char * home = std::getenv("HOME");
    if (home != nullptr && home[0] != '\0') {
      return std::string(home) + path.substr(1);
    }
  }
  return path;
}

std::string resolve_repo_root(const std::string & pkg_name)
{
  const char * env_root = std::getenv("RM_REPO_ROOT");
  if (env_root != nullptr && env_root[0] != '\0') {
    const fs::path p = expand_user(env_root);
    std::error_code ec;
    if (fs::is_directory(p, ec)) {
      return p.string();
    }
  }

  try {
    fs::path p = ament_index_cpp::get_package_share_directory(pkg_name);
    // Walk up from <repo>/rm_screw_ws/install/<pkg>/share/<pkg>
    for (int i = 0; i < 6 && p.has_parent_path(); ++i) {
      if (p.filename() == "rm_screw_ws") {
        const fs::path candidate = p.parent_path();
        std::error_code ec;
        if (fs::is_directory(candidate, ec)) {
          return candidate.string();
        }
        break;
      }
      p = p.parent_path();
    }
    fs::path fallback = ament_index_cpp::get_package_share_directory(pkg_name);
    for (int i = 0; i < 4 && fallback.has_parent_path(); ++i) {
      fallback = fallback.parent_path();
    }
    std::error_code ec;
    if (fs::is_directory(fallback / "rm_screw_ws", ec)) {
      return fallback.string();
    }
  } catch (const std::exception &) {
  }

  const fs::path dev_path = expand_user("~/Desktop/robot_arm_dev");
  std::error_code ec;
  if (fs::is_directory(dev_path, ec)) {
    return dev_path.string();
  }
  return expand_user("~/Desktop/robot_arm");
}

struct WaypointSaveJob
{
  Eigen::Matrix<double, 6, 1> q{Eigen::Matrix<double, 6, 1>::Zero()};
  Eigen::Vector3d p{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond quat{Eigen::Quaterniond::Identity()};
  std::string timestamp_iso;
};

}  // namespace

class SpaceMouseTeleopNode : public rclcpp::Node
{
public:
  SpaceMouseTeleopNode()
  : Node("spacemouse_teleop_node")
  {
    this->declare_parameter<std::string>("urdf_path", "");
    this->declare_parameter<std::string>("backend_mode", "movej_canfd");
    this->declare_parameter<std::string>("control_frame", "base");
    this->declare_parameter<double>("control_rate_hz", 50.0);
    this->declare_parameter<bool>("canfd_follow", false);
    this->declare_parameter<double>("watchdog_timeout_ms", 150.0);
    this->declare_parameter<double>("joint_state_timeout_ms", 500.0);
    this->declare_parameter<bool>("require_deadman", true);
    this->declare_parameter<int>("deadman_button_index", 0);
    this->declare_parameter<int>("waypoint_button_index", 1);
    this->declare_parameter<std::string>("waypoints_file", "");
    this->declare_parameter<std::vector<int64_t>>("axis_map", {0, 1, 2, 3, 4, 5});
    this->declare_parameter<std::vector<double>>("axis_signs", {1.0, 1.0, 1.0, 1.0, 1.0, 1.0});
    this->declare_parameter<double>("deadzone", 0.08);
    this->declare_parameter<double>("curve_exponent", 1.6);
    this->declare_parameter<double>("alpha_up", 0.25);
    this->declare_parameter<double>("alpha_down", 0.70);
    this->declare_parameter<double>("max_linear_vel_m_s", 0.10);
    this->declare_parameter<double>("max_angular_vel_rad_s", 0.40);
    this->declare_parameter<double>("speed_scale", 1.0);
    this->declare_parameter<double>("min_z_m", 0.02);
    this->declare_parameter<double>("joint_limit_margin_rad", 0.05);
    this->declare_parameter<double>("sigma_stop", 0.015);
    this->declare_parameter<double>("sigma_warn", 0.05);
    this->declare_parameter<double>("max_joint_lead_rad", 0.05);
    this->declare_parameter<std::vector<double>>("tcp_offset_xyz", {0.0, 0.0, 0.0});
    this->declare_parameter<std::string>("trace_csv_path", "");

    backend_mode_ = this->get_parameter("backend_mode").as_string();
    control_rate_hz_ = std::max(5.0, this->get_parameter("control_rate_hz").as_double());
    canfd_follow_ = this->get_parameter("canfd_follow").as_bool();
    watchdog_timeout_ms_ = this->get_parameter("watchdog_timeout_ms").as_double();
    joint_state_timeout_ms_ = this->get_parameter("joint_state_timeout_ms").as_double();
    require_deadman_ = this->get_parameter("require_deadman").as_bool();
    deadman_btn_idx_ = static_cast<int>(this->get_parameter("deadman_button_index").as_int());
    waypoint_btn_idx_ = static_cast<int>(this->get_parameter("waypoint_button_index").as_int());
    waypoints_file_ = expand_user(this->get_parameter("waypoints_file").as_string());
    if (waypoints_file_.empty()) {
      waypoints_file_ =
        (fs::path(resolve_repo_root("rm_spacemouse_teleop")) / "config" / "taught_waypoints.yaml")
          .string();
    }
    max_joint_lead_rad_ = this->get_parameter("max_joint_lead_rad").as_double();
    trace_csv_path_ = expand_user(this->get_parameter("trace_csv_path").as_string());

    ShaperConfig scfg;
    auto amap = this->get_parameter("axis_map").as_integer_array();
    auto asigns = this->get_parameter("axis_signs").as_double_array();
    for (std::size_t i = 0; i < 6; ++i) {
      if (i < amap.size()) scfg.axis_map[i] = static_cast<int>(amap[i]);
      if (i < asigns.size()) scfg.axis_signs[i] = asigns[i];
    }
    scfg.deadzone = this->get_parameter("deadzone").as_double();
    scfg.curve_exponent = this->get_parameter("curve_exponent").as_double();
    scfg.alpha_up = this->get_parameter("alpha_up").as_double();
    scfg.alpha_down = this->get_parameter("alpha_down").as_double();
    scfg.max_linear_vel_m_s = this->get_parameter("max_linear_vel_m_s").as_double();
    scfg.max_angular_vel_rad_s = this->get_parameter("max_angular_vel_rad_s").as_double();
    scfg.speed_scale = this->get_parameter("speed_scale").as_double();
    shaper_.set_config(scfg);

    KinematicsConfig kcfg;
    kcfg.control_frame = this->get_parameter("control_frame").as_string();
    kcfg.min_z_m = this->get_parameter("min_z_m").as_double();
    kcfg.joint_limit_margin_rad = this->get_parameter("joint_limit_margin_rad").as_double();
    kcfg.sigma_stop = this->get_parameter("sigma_stop").as_double();
    kcfg.sigma_warn = this->get_parameter("sigma_warn").as_double();
    auto tcp = this->get_parameter("tcp_offset_xyz").as_double_array();
    for (std::size_t i = 0; i < 3 && i < tcp.size(); ++i) {
      kcfg.tcp_offset_xyz[i] = tcp[i];
    }
    kinematics_.set_config(kcfg);

    std::string urdf_path = expand_user(this->get_parameter("urdf_path").as_string());
    if (urdf_path.empty()) {
      urdf_path =
        ament_index_cpp::get_package_share_directory("rm_description") + "/urdf/rm_65_6fb.urdf";
    }
    std::string kdl_err;
    if (!kinematics_.load_urdf_file(urdf_path, kdl_err)) {
      RCLCPP_FATAL(this->get_logger(), "Kinematics init failed: %s", kdl_err.c_str());
      throw std::runtime_error(kdl_err);
    }

    if (!trace_csv_path_.empty()) {
      std::error_code ec;
      fs::create_directories(fs::path(trace_csv_path_).parent_path(), ec);
      trace_ofs_.open(trace_csv_path_, std::ios::out | std::ios::trunc);
      if (trace_ofs_.is_open()) {
        trace_ofs_ << "tick,t_mono_ns,deadman,watchdog_ok,x,y,z,qx,qy,qz,qw,"
                      "vx_cmd,vy_cmd,vz_cmd,wx_cmd,wy_cmd,wz_cmd,"
                      "sigma_min,scale_sing,scale_vel,scale_pos,"
                      "joint_limit_hit,limiting_joint,z_limit_hit,singularity_hit\n";
      }
    }

    // Start background writer thread so YAML disk I/O never blocks ROS callbacks.
    save_thread_ = std::thread(&SpaceMouseTeleopNode::waypoint_writer_loop, this);

    // Latest-only QoS on SpaceMouse inputs to prevent command lag buildup.
    const auto latest_qos = rclcpp::QoS(rclcpp::KeepLast(1));

    sub_twist_ = this->create_subscription<geometry_msgs::msg::Twist>(
      "/spacenav/twist", latest_qos,
      [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
        const std::array<double, 6> vals{
          msg->linear.x, msg->linear.y, msg->linear.z,
          msg->angular.x, msg->angular.y, msg->angular.z};
        for (double v : vals) {
          if (!std::isfinite(v)) {
            RCLCPP_WARN_THROTTLE(
              this->get_logger(), *this->get_clock(), 1000,
              "Rejecting non-finite /spacenav/twist message");
            return;
          }
        }
        std::lock_guard<std::mutex> lock(data_mutex_);
        for (int i = 0; i < 6; ++i) {
          raw_twist_(i) = vals[static_cast<std::size_t>(i)];
        }
        has_twist_ = true;
        last_twist_mono_ns_ = mono_now_ns();
      });

    sub_joy_ = this->create_subscription<sensor_msgs::msg::Joy>(
      "/spacenav/joy", latest_qos,
      [this](const sensor_msgs::msg::Joy::SharedPtr msg) {
        bool save_requested = false;
        {
          std::lock_guard<std::mutex> lock(data_mutex_);
          last_joy_ = *msg;
          has_joy_ = true;
          last_joy_mono_ns_ = mono_now_ns();
          const bool wp_down =
            waypoint_btn_idx_ >= 0 &&
            static_cast<std::size_t>(waypoint_btn_idx_) < msg->buttons.size() &&
            msg->buttons[static_cast<std::size_t>(waypoint_btn_idx_)] != 0;
          if (wp_down && !prev_waypoint_btn_) {
            save_requested = true;
          }
          prev_waypoint_btn_ = wp_down;
        }
        if (save_requested) {
          enqueue_current_waypoint_save();
        }
      });

    sub_joint_states_ = this->create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", 50,
      [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
        if (msg->position.size() < 6) {
          return;
        }
        Eigen::Matrix<double, 6, 1> q_tmp;
        bool matched_all = false;
        if (msg->name.size() == msg->position.size()) {
          static const std::array<std::string, 6> expected{
            "joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};
          matched_all = true;
          for (std::size_t i = 0; i < 6; ++i) {
            auto it = std::find(msg->name.begin(), msg->name.end(), expected[i]);
            if (it == msg->name.end()) {
              matched_all = false;
              break;
            }
            const std::size_t idx = static_cast<std::size_t>(std::distance(msg->name.begin(), it));
            q_tmp(static_cast<int>(i)) = msg->position[idx];
          }
        }
        if (!matched_all) {
          for (int i = 0; i < 6; ++i) {
            q_tmp(i) = msg->position[static_cast<std::size_t>(i)];
          }
        }
        for (int i = 0; i < 6; ++i) {
          if (!std::isfinite(q_tmp(i))) {
            RCLCPP_WARN_THROTTLE(
              this->get_logger(), *this->get_clock(), 1000,
              "Rejecting non-finite /joint_states message");
            return;
          }
        }
        std::lock_guard<std::mutex> lock(data_mutex_);
        q_actual_ = q_tmp;
        has_joint_state_ = true;
        last_joint_state_mono_ns_ = mono_now_ns();
      });

    sub_arm_pose_ = this->create_subscription<geometry_msgs::msg::Pose>(
      "/rm_driver/udp_arm_position", 50,
      [this](const geometry_msgs::msg::Pose::SharedPtr msg) {
        if (!std::isfinite(msg->position.x) || !std::isfinite(msg->position.y) ||
            !std::isfinite(msg->position.z) || !std::isfinite(msg->orientation.x) ||
            !std::isfinite(msg->orientation.y) || !std::isfinite(msg->orientation.z) ||
            !std::isfinite(msg->orientation.w))
        {
          RCLCPP_WARN_THROTTLE(
            this->get_logger(), *this->get_clock(), 1000,
            "Rejecting non-finite /rm_driver/udp_arm_position message");
          return;
        }
        const Eigen::Quaterniond q_in(
          msg->orientation.w, msg->orientation.x, msg->orientation.y, msg->orientation.z);
        if (q_in.squaredNorm() < 1e-9) {
          RCLCPP_WARN_THROTTLE(
            this->get_logger(), *this->get_clock(), 1000,
            "Rejecting zero-norm quaternion on /rm_driver/udp_arm_position");
          return;
        }
        std::lock_guard<std::mutex> lock(data_mutex_);
        p_actual_ = Eigen::Vector3d(msg->position.x, msg->position.y, msg->position.z);
        quat_actual_ = q_in.normalized();
        has_arm_pose_ = true;
      });

    pub_movej_ = this->create_publisher<rm_ros_interfaces::msg::Jointpos>(
      "/rm_driver/movej_canfd_cmd", 10);
    pub_movep_ = this->create_publisher<rm_ros_interfaces::msg::Cartepos>(
      "/rm_driver/movep_canfd_cmd", 10);
    // Keep publisher declared for interface visibility; NEVER publish on deadman release/watchdog.
    pub_stop_ = this->create_publisher<std_msgs::msg::Empty>(
      "/rm_driver/move_stop_cmd", 10);

    param_cb_handle_ = this->add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & params) {
        rcl_interfaces::msg::SetParametersResult res;
        res.successful = true;
        std::lock_guard<std::mutex> lock(data_mutex_);
        ShaperConfig new_scfg = shaper_.config();
        KinematicsConfig new_kcfg = kinematics_.config();
        bool new_req_deadman = require_deadman_;
        double new_watchdog_ms = watchdog_timeout_ms_;
        double new_js_timeout_ms = joint_state_timeout_ms_;
        bool tcp_changed = false;

        for (const auto & p : params) {
          const std::string & name = p.get_name();
          if (name == "speed_scale") {
            const double v = p.as_double();
            if (!std::isfinite(v) || v <= 0.0 || v > 2.0) {
              res.successful = false;
              res.reason = "speed_scale must be finite and in (0.0, 2.0]";
              return res;
            }
            new_scfg.speed_scale = v;
          } else if (name == "max_linear_vel_m_s") {
            const double v = p.as_double();
            if (!std::isfinite(v) || v <= 0.0 || v > 0.5) {
              res.successful = false;
              res.reason = "max_linear_vel_m_s must be finite and in (0.0, 0.5]";
              return res;
            }
            new_scfg.max_linear_vel_m_s = v;
          } else if (name == "max_angular_vel_rad_s") {
            const double v = p.as_double();
            if (!std::isfinite(v) || v <= 0.0 || v > 2.0) {
              res.successful = false;
              res.reason = "max_angular_vel_rad_s must be finite and in (0.0, 2.0]";
              return res;
            }
            new_scfg.max_angular_vel_rad_s = v;
          } else if (name == "deadzone") {
            const double v = p.as_double();
            if (!std::isfinite(v) || v < 0.0 || v >= 0.9) {
              res.successful = false;
              res.reason = "deadzone must be finite and in [0.0, 0.9)";
              return res;
            }
            new_scfg.deadzone = v;
          } else if (name == "curve_exponent") {
            const double v = p.as_double();
            if (!std::isfinite(v) || v < 1.0 || v > 4.0) {
              res.successful = false;
              res.reason = "curve_exponent must be finite and in [1.0, 4.0]";
              return res;
            }
            new_scfg.curve_exponent = v;
          } else if (name == "alpha_up") {
            const double v = p.as_double();
            if (!std::isfinite(v) || v <= 0.0 || v > 1.0) {
              res.successful = false;
              res.reason = "alpha_up must be finite and in (0.0, 1.0]";
              return res;
            }
            new_scfg.alpha_up = v;
          } else if (name == "alpha_down") {
            const double v = p.as_double();
            if (!std::isfinite(v) || v <= 0.0 || v > 1.0) {
              res.successful = false;
              res.reason = "alpha_down must be finite and in (0.0, 1.0]";
              return res;
            }
            new_scfg.alpha_down = v;
          } else if (name == "min_z_m") {
            const double v = p.as_double();
            if (!std::isfinite(v) || v < -0.2 || v > 1.0) {
              res.successful = false;
              res.reason = "min_z_m must be finite and in [-0.2, 1.0]";
              return res;
            }
            new_kcfg.min_z_m = v;
          } else if (name == "sigma_stop") {
            const double v = p.as_double();
            if (!std::isfinite(v) || v <= 0.0 || v > 0.5) {
              res.successful = false;
              res.reason = "sigma_stop must be finite and in (0.0, 0.5]";
              return res;
            }
            new_kcfg.sigma_stop = v;
          } else if (name == "sigma_warn") {
            const double v = p.as_double();
            if (!std::isfinite(v) || v <= 0.0 || v > 1.0) {
              res.successful = false;
              res.reason = "sigma_warn must be finite and in (0.0, 1.0]";
              return res;
            }
            new_kcfg.sigma_warn = v;
          } else if (name == "control_frame") {
            const std::string v = p.as_string();
            if (v != "base" && v != "tool") {
              res.successful = false;
              res.reason = "control_frame must be 'base' or 'tool'";
              return res;
            }
            new_kcfg.control_frame = v;
          } else if (name == "require_deadman") {
            new_req_deadman = p.as_bool();
          } else if (name == "watchdog_timeout_ms") {
            const double v = p.as_double();
            if (!std::isfinite(v) || v < 20.0 || v > 2000.0) {
              res.successful = false;
              res.reason = "watchdog_timeout_ms must be finite and in [20.0, 2000.0]";
              return res;
            }
            new_watchdog_ms = v;
          } else if (name == "joint_state_timeout_ms") {
            const double v = p.as_double();
            if (!std::isfinite(v) || v < 50.0 || v > 5000.0) {
              res.successful = false;
              res.reason = "joint_state_timeout_ms must be finite and in [50.0, 5000.0]";
              return res;
            }
            new_js_timeout_ms = v;
          } else if (name == "axis_signs") {
            const auto arr = p.as_double_array();
            if (arr.size() != 6) {
              res.successful = false;
              res.reason = "axis_signs must have 6 elements";
              return res;
            }
            for (std::size_t i = 0; i < 6; ++i) {
              if (!std::isfinite(arr[i]) || (arr[i] != 1.0 && arr[i] != -1.0)) {
                res.successful = false;
                res.reason = "each axis_signs entry must be 1.0 or -1.0";
                return res;
              }
              new_scfg.axis_signs[i] = arr[i];
            }
          } else if (name == "tcp_offset_xyz") {
            const auto arr = p.as_double_array();
            if (arr.size() != 3) {
              res.successful = false;
              res.reason = "tcp_offset_xyz must have 3 elements";
              return res;
            }
            for (std::size_t i = 0; i < 3; ++i) {
              if (!std::isfinite(arr[i]) || std::abs(arr[i]) > 1.0) {
                res.successful = false;
                res.reason = "each tcp_offset_xyz entry must be finite and in [-1.0, 1.0]";
                return res;
              }
              new_kcfg.tcp_offset_xyz[i] = arr[i];
            }
            tcp_changed = true;
          } else {
            res.successful = false;
            res.reason = "Parameter '" + name + "' is read-only after startup";
            return res;
          }
        }

        if (new_kcfg.sigma_warn <= new_kcfg.sigma_stop) {
          res.successful = false;
          res.reason = "sigma_warn must be strictly greater than sigma_stop";
          return res;
        }

        shaper_.set_config(new_scfg);
        kinematics_.set_config(new_kcfg);
        if (tcp_changed) {
          has_p_ref_ = false;
          has_q_cmd_ = false;
        }
        require_deadman_ = new_req_deadman;
        watchdog_timeout_ms_ = new_watchdog_ms;
        joint_state_timeout_ms_ = new_js_timeout_ms;
        return res;
      });

    const auto period_ns =
      std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / control_rate_hz_));
    control_timer_ = this->create_wall_timer(
      period_ns, std::bind(&SpaceMouseTeleopNode::on_control_tick, this));

    RCLCPP_INFO(
      this->get_logger(),
      "spacemouse_teleop_node ready (backend=%s, frame=%s, rate=%.1fHz, watchdog=%.0fms, waypoints=%s, urdf=%s)",
      backend_mode_.c_str(),
      kcfg.control_frame.c_str(),
      control_rate_hz_,
      watchdog_timeout_ms_,
      waypoints_file_.c_str(),
      urdf_path.c_str());
  }

  ~SpaceMouseTeleopNode() override
  {
    {
      std::lock_guard<std::mutex> lock(save_mutex_);
      save_thread_stop_ = true;
    }
    save_cv_.notify_all();
    if (save_thread_.joinable()) {
      save_thread_.join();
    }
    if (trace_ofs_.is_open()) {
      trace_ofs_.flush();
      trace_ofs_.close();
    }
  }

private:
  void on_control_tick()
  {
    const int64_t now_ns = mono_now_ns();
    const double dt = 1.0 / control_rate_hz_;

    bool deadman_active = false;
    bool watchdog_ok = false;
    bool js_fresh = false;
    bool should_pub_movej = false;
    bool should_pub_movep = false;
    bool log_watchdog_warn = false;
    bool log_js_stale_warn = false;
    bool should_write_trace = false;
    double min_z_for_log = 0.0;
    StepDiagnostics diag;

    {
      std::lock_guard<std::mutex> lock(data_mutex_);
      ++tick_count_;
      min_z_for_log = kinematics_.config().min_z_m;

      const bool joy_fresh =
        has_joy_ &&
        (static_cast<double>(now_ns - last_joy_mono_ns_) * 1e-6) <= watchdog_timeout_ms_;

      if (!require_deadman_) {
        deadman_active = true;
      } else if (
        joy_fresh && deadman_btn_idx_ >= 0 &&
        static_cast<std::size_t>(deadman_btn_idx_) < last_joy_.buttons.size())
      {
        deadman_active = (last_joy_.buttons[static_cast<std::size_t>(deadman_btn_idx_)] != 0);
      }

      const bool twist_fresh =
        has_twist_ &&
        (static_cast<double>(now_ns - last_twist_mono_ns_) * 1e-6) <= watchdog_timeout_ms_;
      watchdog_ok = twist_fresh && (!require_deadman_ || joy_fresh);

      js_fresh =
        has_joint_state_ &&
        (static_cast<double>(now_ns - last_joint_state_mono_ns_) * 1e-6) <= joint_state_timeout_ms_;

      if (!deadman_active || !watchdog_ok) {
        if (was_moving_) {
          if (deadman_active && !watchdog_ok) {
            log_watchdog_warn = true;
          }
          // Do NOT publish /rm_driver/move_stop_cmd (causes RM_STOP_E=9 latch on RM65 Gen-3).
          // Reset shaper and stop streaming CANFD cleanly instead.
          was_moving_ = false;
        }
        shaper_.reset();
        kinematics_.reset_locks();
        has_q_cmd_ = false;
        has_p_ref_ = false;
        if (trace_ofs_.is_open() && has_joint_state_) {
          Eigen::Vector3d p_fk;
          Eigen::Matrix3d r_fk;
          kinematics_.compute_fk(q_actual_, p_fk, r_fk);
          Eigen::Quaterniond q_fk(r_fk);
          q_fk.normalize();
          diag.p_next = has_arm_pose_ ? p_actual_ : p_fk;
          diag.quat_next = has_arm_pose_ ? quat_actual_ : q_fk;
          should_write_trace = true;
        }
      } else {
        const Eigen::Matrix<double, 6, 1> twist_cmd = shaper_.shape(raw_twist_);

        if (backend_mode_ == "movep_canfd") {
          Eigen::Vector3d p_use = p_actual_;
          Eigen::Quaterniond q_use = quat_actual_;
          bool have_pose = has_arm_pose_;
          if (!have_pose && js_fresh) {
            Eigen::Matrix3d r_fk;
            kinematics_.compute_fk(q_actual_, p_use, r_fk);
            q_use = Eigen::Quaterniond(r_fk).normalized();
            have_pose = true;
          }
          if (have_pose) {
            diag = kinematics_.compute_movep_step(
              p_use, q_use, p_ref_, quat_ref_, has_p_ref_, twist_cmd, dt);
            p_ref_ = diag.p_next;
            quat_ref_ = diag.quat_next;
            has_p_ref_ = true;
            was_moving_ = true;
            should_pub_movep = true;
            should_write_trace = true;
          }
        } else {
          if (!js_fresh) {
            if (has_joint_state_) {
              log_js_stale_warn = true;
            }
            shaper_.reset();
            kinematics_.reset_locks();
            has_q_cmd_ = false;
            was_moving_ = false;
          } else {
            Eigen::Matrix<double, 6, 1> q_base = has_q_cmd_ ? q_cmd_ : q_actual_;
            // Uniformly scale lead vector so Cartesian direction is preserved.
            const Eigen::Matrix<double, 6, 1> lead = q_base - q_actual_;
            const double max_abs_lead = lead.cwiseAbs().maxCoeff();
            if (max_abs_lead > max_joint_lead_rad_ && max_joint_lead_rad_ > 0.0) {
              q_base = q_actual_ + lead * (max_joint_lead_rad_ / max_abs_lead);
            }

            diag = kinematics_.compute_movej_step(q_base, twist_cmd, dt);
            q_cmd_ = diag.q_next;
            has_q_cmd_ = true;
            was_moving_ = true;
            should_pub_movej = true;
            should_write_trace = true;
          }
        }
      }
    }

    if (log_watchdog_warn) {
      RCLCPP_WARN(
        this->get_logger(),
        "SpaceMouse watchdog expired (>%.0f ms); halting CANFD stream (no move_stop_cmd)",
        watchdog_timeout_ms_);
    }
    if (log_js_stale_warn) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 1000,
        "/joint_states stale (>%.0f ms); pausing CANFD stream",
        joint_state_timeout_ms_);
    }

    if (should_pub_movep) {
      rm_ros_interfaces::msg::Cartepos cmd;
      cmd.pose.position.x = diag.p_next.x();
      cmd.pose.position.y = diag.p_next.y();
      cmd.pose.position.z = diag.p_next.z();
      cmd.pose.orientation.x = diag.quat_next.x();
      cmd.pose.orientation.y = diag.quat_next.y();
      cmd.pose.orientation.z = diag.quat_next.z();
      cmd.pose.orientation.w = diag.quat_next.w();
      cmd.follow = canfd_follow_;
      pub_movep_->publish(cmd);
    } else if (should_pub_movej) {
      rm_ros_interfaces::msg::Jointpos cmd;
      cmd.joint.resize(6);
      for (int i = 0; i < 6; ++i) {
        cmd.joint[static_cast<std::size_t>(i)] = static_cast<float>(diag.q_next(i));
      }
      cmd.follow = canfd_follow_;
      cmd.expand = 0.0f;
      cmd.dof = 6;
      pub_movej_->publish(cmd);

      if (diag.joint_limit_hit) {
        RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), 1000,
          "Joint %d limit reached; scaling motion to %.3f",
          diag.limiting_joint + 1, diag.scale_pos);
      }
      if (diag.z_limit_hit) {
        RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), 1000,
          "Z-axis table soft limit reached (min_z=%.3f m)",
          min_z_for_log);
      }
      if (diag.singularity_hit) {
        RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), 1000,
          "Singularity guard active (sigma_min=%.4f, scale=%.2f)",
          diag.sigma_min, diag.scale_sing);
      }
    }

    if (should_write_trace) {
      write_trace_row(now_ns, deadman_active, watchdog_ok, diag);
    }
  }

  void write_trace_row(
    int64_t t_mono_ns,
    bool deadman,
    bool watchdog_ok,
    const StepDiagnostics & diag)
  {
    if (!trace_ofs_.is_open()) {
      return;
    }
    trace_ofs_ << std::setprecision(9)
               << tick_count_ << ','
               << t_mono_ns << ','
               << (deadman ? 1 : 0) << ','
               << (watchdog_ok ? 1 : 0) << ','
               << diag.p_next.x() << ',' << diag.p_next.y() << ',' << diag.p_next.z() << ','
               << diag.quat_next.x() << ',' << diag.quat_next.y() << ','
               << diag.quat_next.z() << ',' << diag.quat_next.w() << ','
               << diag.v_cmd(0) << ',' << diag.v_cmd(1) << ',' << diag.v_cmd(2) << ','
               << diag.v_cmd(3) << ',' << diag.v_cmd(4) << ',' << diag.v_cmd(5) << ','
               << diag.sigma_min << ','
               << diag.scale_sing << ','
               << diag.scale_vel << ','
               << diag.scale_pos << ','
               << (diag.joint_limit_hit ? 1 : 0) << ','
               << diag.limiting_joint << ','
               << (diag.z_limit_hit ? 1 : 0) << ','
               << (diag.singularity_hit ? 1 : 0) << '\n';
    if (tick_count_ % 10 == 0) {
      trace_ofs_.flush();
    }
  }

  void enqueue_current_waypoint_save()
  {
    WaypointSaveJob job;
    {
      std::lock_guard<std::mutex> lock(data_mutex_);
      if (!has_joint_state_ && !has_arm_pose_) {
        RCLCPP_WARN(
          this->get_logger(), "Cannot save waypoint: no /joint_states or pose received yet");
        return;
      }
      job.q = q_actual_;
      job.p = p_actual_;
      job.quat = quat_actual_;
      if (!has_arm_pose_ && has_joint_state_) {
        Eigen::Matrix3d R;
        kinematics_.compute_fk(job.q, job.p, R);
        job.quat = Eigen::Quaterniond(R).normalized();
      }
      job.timestamp_iso = format_iso_now();
    }
    {
      std::lock_guard<std::mutex> lock(save_mutex_);
      save_queue_.push_back(std::move(job));
    }
    save_cv_.notify_one();
  }

  void waypoint_writer_loop()
  {
    while (true) {
      WaypointSaveJob job;
      {
        std::unique_lock<std::mutex> lock(save_mutex_);
        save_cv_.wait(lock, [this]() { return save_thread_stop_ || !save_queue_.empty(); });
        if (save_queue_.empty()) {
          if (save_thread_stop_) {
            return;
          }
          continue;
        }
        job = std::move(save_queue_.front());
        save_queue_.pop_front();
      }
      write_waypoint_yaml(job);
    }
  }

  void write_waypoint_yaml(const WaypointSaveJob & job)
  {
    try {
      YAML::Node root;
      if (fs::exists(waypoints_file_)) {
        try {
          root = YAML::LoadFile(waypoints_file_);
        } catch (const std::exception &) {
          root = YAML::Node();
        }
      }
      if (!root["waypoints"] || !root["waypoints"].IsSequence()) {
        root["waypoints"] = YAML::Node(YAML::NodeType::Sequence);
      }

      const std::size_t idx = root["waypoints"].size() + 1;
      std::ostringstream name_oss;
      name_oss << "wp_" << std::setw(3) << std::setfill('0') << idx;

      YAML::Node wp;
      wp["name"] = name_oss.str();
      wp["timestamp_iso"] = job.timestamp_iso;
      std::vector<double> q_vec(6);
      for (int i = 0; i < 6; ++i) {
        q_vec[static_cast<std::size_t>(i)] = job.q(i);
      }
      wp["joint_positions_rad"] = q_vec;
      YAML::Node pose_node;
      pose_node["position"] = std::vector<double>{job.p.x(), job.p.y(), job.p.z()};
      pose_node["orientation_xyzw"] =
        std::vector<double>{job.quat.x(), job.quat.y(), job.quat.z(), job.quat.w()};
      wp["end_effector_pose"] = pose_node;
      root["waypoints"].push_back(wp);

      std::error_code ec;
      fs::create_directories(fs::path(waypoints_file_).parent_path(), ec);
      const std::string tmp_path = waypoints_file_ + ".tmp";
      {
        std::ofstream ofs(tmp_path, std::ios::out | std::ios::trunc);
        ofs << root << '\n';
        ofs.flush();
      }
      fs::rename(tmp_path, waypoints_file_, ec);
      if (ec) {
        RCLCPP_ERROR(
          this->get_logger(), "Failed to rename waypoint file '%s': %s",
          waypoints_file_.c_str(), ec.message().c_str());
        return;
      }
      RCLCPP_INFO(
        this->get_logger(), "Saved waypoint '%s' to %s",
        name_oss.str().c_str(), waypoints_file_.c_str());
    } catch (const std::exception & exc) {
      RCLCPP_ERROR(
        this->get_logger(), "Failed to save waypoint to '%s': %s",
        waypoints_file_.c_str(), exc.what());
    }
  }

  std::string backend_mode_;
  double control_rate_hz_{50.0};
  bool canfd_follow_{false};
  double watchdog_timeout_ms_{150.0};
  double joint_state_timeout_ms_{500.0};
  bool require_deadman_{true};
  int deadman_btn_idx_{0};
  int waypoint_btn_idx_{1};
  std::string waypoints_file_;
  double max_joint_lead_rad_{0.05};
  std::string trace_csv_path_;

  SpaceMouseShaper shaper_;
  TeleopKinematics kinematics_;

  std::mutex data_mutex_;
  Eigen::Matrix<double, 6, 1> raw_twist_{Eigen::Matrix<double, 6, 1>::Zero()};
  bool has_twist_{false};
  int64_t last_twist_mono_ns_{0};
  sensor_msgs::msg::Joy last_joy_;
  bool has_joy_{false};
  int64_t last_joy_mono_ns_{0};
  bool prev_waypoint_btn_{false};
  Eigen::Matrix<double, 6, 1> q_actual_{Eigen::Matrix<double, 6, 1>::Zero()};
  bool has_joint_state_{false};
  int64_t last_joint_state_mono_ns_{0};
  Eigen::Vector3d p_actual_{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond quat_actual_{Eigen::Quaterniond::Identity()};
  bool has_arm_pose_{false};

  bool was_moving_{false};
  bool has_q_cmd_{false};
  Eigen::Matrix<double, 6, 1> q_cmd_{Eigen::Matrix<double, 6, 1>::Zero()};
  bool has_p_ref_{false};
  Eigen::Vector3d p_ref_{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond quat_ref_{Eigen::Quaterniond::Identity()};
  uint64_t tick_count_{0};
  std::ofstream trace_ofs_;

  std::mutex save_mutex_;
  std::condition_variable save_cv_;
  std::deque<WaypointSaveJob> save_queue_;
  bool save_thread_stop_{false};
  std::thread save_thread_;

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_twist_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr sub_joy_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_joint_states_;
  rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr sub_arm_pose_;

  rclcpp::Publisher<rm_ros_interfaces::msg::Jointpos>::SharedPtr pub_movej_;
  rclcpp::Publisher<rm_ros_interfaces::msg::Cartepos>::SharedPtr pub_movep_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr pub_stop_;
  rclcpp::TimerBase::SharedPtr control_timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;
};

}  // namespace rm_spacemouse_teleop

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rm_spacemouse_teleop::SpaceMouseTeleopNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
