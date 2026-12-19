#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <yaml-cpp/yaml.h>

#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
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
    this->declare_parameter<bool>("require_deadman", true);
    this->declare_parameter<int>("deadman_button_index", 0);
    this->declare_parameter<int>("waypoint_button_index", 1);
    this->declare_parameter<std::string>(
      "waypoints_file", "~/Desktop/robot_arm/config/taught_waypoints.yaml");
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
    require_deadman_ = this->get_parameter("require_deadman").as_bool();
    deadman_btn_idx_ = static_cast<int>(this->get_parameter("deadman_button_index").as_int());
    waypoint_btn_idx_ = static_cast<int>(this->get_parameter("waypoint_button_index").as_int());
    waypoints_file_ = expand_user(this->get_parameter("waypoints_file").as_string());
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

    sub_twist_ = this->create_subscription<geometry_msgs::msg::Twist>(
      "/spacenav/twist", 10,
      [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(data_mutex_);
        raw_twist_(0) = msg->linear.x;
        raw_twist_(1) = msg->linear.y;
        raw_twist_(2) = msg->linear.z;
        raw_twist_(3) = msg->angular.x;
        raw_twist_(4) = msg->angular.y;
        raw_twist_(5) = msg->angular.z;
        has_twist_ = true;
        last_twist_mono_ns_ = mono_now_ns();
      });

    sub_joy_ = this->create_subscription<sensor_msgs::msg::Joy>(
      "/spacenav/joy", 10,
      [this](const sensor_msgs::msg::Joy::SharedPtr msg) {
        bool save_requested = false;
        {
          std::lock_guard<std::mutex> lock(data_mutex_);
          last_joy_ = *msg;
          has_joy_ = true;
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
          save_current_waypoint();
        }
      });

    sub_joint_states_ = this->create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", 50,
      [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
        if (msg->position.size() < 6) {
          return;
        }
        std::lock_guard<std::mutex> lock(data_mutex_);
        if (msg->name.size() == msg->position.size()) {
          static const std::array<std::string, 6> expected{
            "joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};
          bool matched_all = true;
          Eigen::Matrix<double, 6, 1> q_tmp;
          for (std::size_t i = 0; i < 6; ++i) {
            auto it = std::find(msg->name.begin(), msg->name.end(), expected[i]);
            if (it == msg->name.end()) {
              matched_all = false;
              break;
            }
            const std::size_t idx = static_cast<std::size_t>(std::distance(msg->name.begin(), it));
            q_tmp(static_cast<int>(i)) = msg->position[idx];
          }
          if (matched_all) {
            q_actual_ = q_tmp;
            has_joint_state_ = true;
            return;
          }
        }
        for (int i = 0; i < 6; ++i) {
          q_actual_(i) = msg->position[static_cast<std::size_t>(i)];
        }
        has_joint_state_ = true;
      });

    sub_arm_pose_ = this->create_subscription<geometry_msgs::msg::Pose>(
      "/rm_driver/udp_arm_position", 50,
      [this](const geometry_msgs::msg::Pose::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(data_mutex_);
        p_actual_ = Eigen::Vector3d(msg->position.x, msg->position.y, msg->position.z);
        quat_actual_ = Eigen::Quaterniond(
          msg->orientation.w, msg->orientation.x, msg->orientation.y, msg->orientation.z).normalized();
        has_arm_pose_ = true;
      });

    pub_movej_ = this->create_publisher<rm_ros_interfaces::msg::Jointpos>(
      "/rm_driver/movej_canfd_cmd", 10);
    pub_movep_ = this->create_publisher<rm_ros_interfaces::msg::Cartepos>(
      "/rm_driver/movep_canfd_cmd", 10);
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

        for (const auto & p : params) {
          const std::string & name = p.get_name();
          if (name == "speed_scale") {
            const double v = p.as_double();
            if (v <= 0.0 || v > 2.0) {
              res.successful = false;
              res.reason = "speed_scale must be in (0.0, 2.0]";
              return res;
            }
            new_scfg.speed_scale = v;
          } else if (name == "max_linear_vel_m_s") {
            const double v = p.as_double();
            if (v <= 0.0 || v > 0.5) {
              res.successful = false;
              res.reason = "max_linear_vel_m_s must be in (0.0, 0.5]";
              return res;
            }
            new_scfg.max_linear_vel_m_s = v;
          } else if (name == "max_angular_vel_rad_s") {
            const double v = p.as_double();
            if (v <= 0.0 || v > 2.0) {
              res.successful = false;
              res.reason = "max_angular_vel_rad_s must be in (0.0, 2.0]";
              return res;
            }
            new_scfg.max_angular_vel_rad_s = v;
          } else if (name == "deadzone") {
            const double v = p.as_double();
            if (v < 0.0 || v >= 0.9) {
              res.successful = false;
              res.reason = "deadzone must be in [0.0, 0.9)";
              return res;
            }
            new_scfg.deadzone = v;
          } else if (name == "curve_exponent") {
            const double v = p.as_double();
            if (v < 1.0 || v > 4.0) {
              res.successful = false;
              res.reason = "curve_exponent must be in [1.0, 4.0]";
              return res;
            }
            new_scfg.curve_exponent = v;
          } else if (name == "alpha_up") {
            const double v = p.as_double();
            if (v <= 0.0 || v > 1.0) {
              res.successful = false;
              res.reason = "alpha_up must be in (0.0, 1.0]";
              return res;
            }
            new_scfg.alpha_up = v;
          } else if (name == "alpha_down") {
            const double v = p.as_double();
            if (v <= 0.0 || v > 1.0) {
              res.successful = false;
              res.reason = "alpha_down must be in (0.0, 1.0]";
              return res;
            }
            new_scfg.alpha_down = v;
          } else if (name == "min_z_m") {
            const double v = p.as_double();
            if (v < -0.2 || v > 1.0) {
              res.successful = false;
              res.reason = "min_z_m must be in [-0.2, 1.0]";
              return res;
            }
            new_kcfg.min_z_m = v;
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
            if (v < 20.0 || v > 2000.0) {
              res.successful = false;
              res.reason = "watchdog_timeout_ms must be in [20.0, 2000.0]";
              return res;
            }
            new_watchdog_ms = v;
          } else if (name == "axis_signs") {
            const auto arr = p.as_double_array();
            if (arr.size() != 6) {
              res.successful = false;
              res.reason = "axis_signs must have 6 elements";
              return res;
            }
            for (std::size_t i = 0; i < 6; ++i) {
              if (arr[i] != 1.0 && arr[i] != -1.0) {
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
              new_kcfg.tcp_offset_xyz[i] = arr[i];
            }
          }
        }

        shaper_.set_config(new_scfg);
        kinematics_.set_config(new_kcfg);
        require_deadman_ = new_req_deadman;
        watchdog_timeout_ms_ = new_watchdog_ms;
        return res;
      });

    const auto period_ns =
      std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / control_rate_hz_));
    control_timer_ = this->create_wall_timer(
      period_ns, std::bind(&SpaceMouseTeleopNode::on_control_tick, this));

    RCLCPP_INFO(
      this->get_logger(),
      "spacemouse_teleop_node ready (backend=%s, frame=%s, rate=%.1fHz, watchdog=%.0fms, urdf=%s)",
      backend_mode_.c_str(),
      kcfg.control_frame.c_str(),
      control_rate_hz_,
      watchdog_timeout_ms_,
      urdf_path.c_str());
  }

  ~SpaceMouseTeleopNode() override
  {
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

    bool has_js = false;
    bool has_pose = false;
    bool deadman_active = false;
    bool watchdog_ok = false;
    Eigen::Matrix<double, 6, 1> raw_twist = Eigen::Matrix<double, 6, 1>::Zero();
    Eigen::Matrix<double, 6, 1> q_actual = Eigen::Matrix<double, 6, 1>::Zero();
    Eigen::Vector3d p_actual = Eigen::Vector3d::Zero();
    Eigen::Quaterniond quat_actual = Eigen::Quaterniond::Identity();

    {
      std::lock_guard<std::mutex> lock(data_mutex_);
      has_js = has_joint_state_;
      has_pose = has_arm_pose_;
      q_actual = q_actual_;
      p_actual = p_actual_;
      quat_actual = quat_actual_;
      raw_twist = raw_twist_;

      if (!require_deadman_) {
        deadman_active = true;
      } else if (
        has_joy_ && deadman_btn_idx_ >= 0 &&
        static_cast<std::size_t>(deadman_btn_idx_) < last_joy_.buttons.size())
      {
        deadman_active = (last_joy_.buttons[static_cast<std::size_t>(deadman_btn_idx_)] != 0);
      }

      watchdog_ok =
        has_twist_ &&
        (static_cast<double>(now_ns - last_twist_mono_ns_) * 1e-6) <= watchdog_timeout_ms_;
    }

    ++tick_count_;

    if (!deadman_active || !watchdog_ok) {
      if (was_moving_) {
        if (deadman_active && !watchdog_ok) {
          RCLCPP_WARN(this->get_logger(), "SpaceMouse watchdog expired (>%.0f ms); stopping arm", watchdog_timeout_ms_);
        }
        pub_stop_->publish(std_msgs::msg::Empty());
        was_moving_ = false;
      }
      shaper_.reset();
      kinematics_.reset_locks();
      has_q_cmd_ = false;
      has_p_ref_ = false;
      if (trace_ofs_.is_open() && has_js) {
        Eigen::Vector3d p_fk;
        Eigen::Matrix3d r_fk;
        kinematics_.compute_fk(q_actual, p_fk, r_fk);
        Eigen::Quaterniond q_fk(r_fk);
        q_fk.normalize();
        StepDiagnostics idle_diag;
        idle_diag.p_next = has_pose ? p_actual : p_fk;
        idle_diag.quat_next = has_pose ? quat_actual : q_fk;
        write_trace_row(now_ns, deadman_active, watchdog_ok, idle_diag);
      }
      return;
    }

    const Eigen::Matrix<double, 6, 1> twist_cmd = shaper_.shape(raw_twist);

    if (backend_mode_ == "movep_canfd") {
      if (!has_pose && has_js) {
        Eigen::Matrix3d r_fk;
        kinematics_.compute_fk(q_actual, p_actual, r_fk);
        quat_actual = Eigen::Quaterniond(r_fk).normalized();
        has_pose = true;
      }
      if (!has_pose) {
        return;
      }
      StepDiagnostics diag = kinematics_.compute_movep_step(
        p_actual, quat_actual, p_ref_, quat_ref_, has_p_ref_, twist_cmd, dt);
      p_ref_ = diag.p_next;
      quat_ref_ = diag.quat_next;
      has_p_ref_ = true;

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
      was_moving_ = true;
      write_trace_row(now_ns, deadman_active, watchdog_ok, diag);
      return;
    }

    // Default: movej_canfd with KDL Jacobian + uniform joint scaling
    if (!has_js) {
      return;
    }

    Eigen::Matrix<double, 6, 1> q_base = has_q_cmd_ ? q_cmd_ : q_actual;
    for (int i = 0; i < 6; ++i) {
      const double diff = q_base(i) - q_actual(i);
      if (std::abs(diff) > max_joint_lead_rad_) {
        q_base(i) = q_actual(i) + std::copysign(max_joint_lead_rad_, diff);
      }
    }

    StepDiagnostics diag = kinematics_.compute_movej_step(q_base, twist_cmd, dt);
    q_cmd_ = diag.q_next;
    has_q_cmd_ = true;

    rm_ros_interfaces::msg::Jointpos cmd;
    cmd.joint.resize(6);
    for (int i = 0; i < 6; ++i) {
      cmd.joint[static_cast<std::size_t>(i)] = static_cast<float>(diag.q_next(i));
    }
    cmd.follow = canfd_follow_;
    cmd.expand = 0.0f;
    cmd.dof = 6;
    pub_movej_->publish(cmd);
    was_moving_ = true;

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
        kinematics_.config().min_z_m);
    }
    if (diag.singularity_hit) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 1000,
        "Singularity guard halt (sigma_min=%.4f)", diag.sigma_min);
    }

    write_trace_row(now_ns, deadman_active, watchdog_ok, diag);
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

  void save_current_waypoint()
  {
    bool has_js = false;
    bool has_pose = false;
    Eigen::Matrix<double, 6, 1> q = Eigen::Matrix<double, 6, 1>::Zero();
    Eigen::Vector3d p = Eigen::Vector3d::Zero();
    Eigen::Quaterniond quat = Eigen::Quaterniond::Identity();

    {
      std::lock_guard<std::mutex> lock(data_mutex_);
      has_js = has_joint_state_;
      has_pose = has_arm_pose_;
      q = q_actual_;
      p = p_actual_;
      quat = quat_actual_;
    }

    if (!has_js && !has_pose) {
      RCLCPP_WARN(this->get_logger(), "Cannot save waypoint: no /joint_states or pose received yet");
      return;
    }
    if (!has_pose && has_js) {
      Eigen::Matrix3d R;
      kinematics_.compute_fk(q, p, R);
      quat = Eigen::Quaterniond(R).normalized();
    }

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
    wp["timestamp_iso"] = format_iso_now();
    std::vector<double> q_vec(6);
    for (int i = 0; i < 6; ++i) {
      q_vec[static_cast<std::size_t>(i)] = q(i);
    }
    wp["joint_positions_rad"] = q_vec;
    YAML::Node pose_node;
    pose_node["position"] = std::vector<double>{p.x(), p.y(), p.z()};
    pose_node["orientation_xyzw"] = std::vector<double>{quat.x(), quat.y(), quat.z(), quat.w()};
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
    RCLCPP_INFO(this->get_logger(), "Saved waypoint '%s' to %s", name_oss.str().c_str(), waypoints_file_.c_str());
  }

  std::string backend_mode_;
  double control_rate_hz_{50.0};
  bool canfd_follow_{false};
  double watchdog_timeout_ms_{150.0};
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
  bool prev_waypoint_btn_{false};
  Eigen::Matrix<double, 6, 1> q_actual_{Eigen::Matrix<double, 6, 1>::Zero()};
  bool has_joint_state_{false};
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
