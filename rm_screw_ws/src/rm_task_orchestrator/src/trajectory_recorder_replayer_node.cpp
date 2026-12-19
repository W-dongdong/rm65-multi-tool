#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <memory>
#include <mutex>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>

#include "geometry_msgs/msg/pose.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rm_ros_interfaces/msg/jointpos.hpp"
#include "rm_screw_interfaces/msg/tool_system_state.hpp"
#include "rm_task_orchestrator/scurve_trajectory_planner.hpp"
#include "rm_task_orchestrator/srv/trajectory_record_control.hpp"
#include "rm_task_orchestrator/srv/trajectory_replay_control.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/empty.hpp"

namespace fs = std::filesystem;

namespace rm_task_orchestrator
{

class TrajectoryRecorderReplayerNode : public rclcpp::Node
{
public:
  TrajectoryRecorderReplayerNode()
  : Node("trajectory_recorder_replayer_node")
  {
    this->declare_parameter<std::string>(
      "output_root_dir", "~/Desktop/robot_arm/trajectories_recording");
    this->declare_parameter<std::string>("urdf_path", "");
    this->declare_parameter<double>("control_rate_hz", 50.0);
    this->declare_parameter<bool>("canfd_follow", false);
    this->declare_parameter<std::vector<double>>(
      "max_joint_vel_rad_s", {1.0, 1.0, 1.0, 1.5, 1.5, 1.5});
    this->declare_parameter<std::vector<double>>(
      "max_joint_acc_rad_s2", {2.0, 2.0, 2.0, 3.0, 3.0, 3.0});
    this->declare_parameter<std::vector<double>>(
      "max_joint_jerk_rad_s3", {8.0, 8.0, 8.0, 12.0, 12.0, 12.0});
    this->declare_parameter<double>("max_linear_vel_m_s", 0.06);
    this->declare_parameter<double>("max_linear_acc_m_s2", 0.25);
    this->declare_parameter<double>("max_linear_jerk_m_s3", 1.5);

    this->declare_parameter<std::string>("tool_profile", "none");
    this->declare_parameter<std::vector<double>>("tcp_offset_xyz", {0.0, 0.0, 0.0});
    this->declare_parameter<bool>("enable_safety_height_guard", true);
    this->declare_parameter<bool>("enable_auto_arch_replan", true);
    this->declare_parameter<double>("min_safe_z_m", 0.02);
    this->declare_parameter<double>("safe_arch_z_m", 0.24);
    this->declare_parameter<bool>("monitor_gripper_grasp", false);
    this->declare_parameter<int>("empty_grasp_debounce_count", 3);
    this->declare_parameter<double>("return_to_start_speed_scale", 0.35);
    this->declare_parameter<bool>("exit_on_empty_grasp_abort", false);

    monitor_gripper_grasp_ = this->get_parameter("monitor_gripper_grasp").as_bool();
    empty_grasp_debounce_count_ =
      std::max(1, static_cast<int>(this->get_parameter("empty_grasp_debounce_count").as_int()));
    return_to_start_speed_scale_ =
      std::clamp(this->get_parameter("return_to_start_speed_scale").as_double(), 0.05, 1.0);
    exit_on_empty_grasp_abort_ = this->get_parameter("exit_on_empty_grasp_abort").as_bool();

    output_root_dir_ = expand_user_path(this->get_parameter("output_root_dir").as_string());
    control_rate_hz_ = std::max(10.0, this->get_parameter("control_rate_hz").as_double());
    canfd_follow_ = this->get_parameter("canfd_follow").as_bool();

    PlannerLimits limits;
    auto v = this->get_parameter("max_joint_vel_rad_s").as_double_array();
    auto a = this->get_parameter("max_joint_acc_rad_s2").as_double_array();
    auto j = this->get_parameter("max_joint_jerk_rad_s3").as_double_array();
    for (std::size_t i = 0; i < 6; ++i) {
      if (i < v.size()) limits.max_joint_vel[i] = v[i];
      if (i < a.size()) limits.max_joint_acc[i] = a[i];
      if (i < j.size()) limits.max_joint_jerk[i] = j[i];
    }
    limits.max_linear_vel_m_s = this->get_parameter("max_linear_vel_m_s").as_double();
    limits.max_linear_acc_m_s2 = this->get_parameter("max_linear_acc_m_s2").as_double();
    limits.max_linear_jerk_m_s3 = this->get_parameter("max_linear_jerk_m_s3").as_double();

    limits.tool_profile = this->get_parameter("tool_profile").as_string();
    auto tcp_vec = this->get_parameter("tcp_offset_xyz").as_double_array();
    if (tcp_vec.size() == 3 &&
        (std::abs(tcp_vec[0]) > 1e-6 || std::abs(tcp_vec[1]) > 1e-6 || std::abs(tcp_vec[2]) > 1e-6))
    {
      limits.tcp_offset_xyz = Eigen::Vector3d(tcp_vec[0], tcp_vec[1], tcp_vec[2]);
    } else {
      limits.tcp_offset_xyz = SCurveTrajectoryPlanner::default_tcp_offset_for_profile(limits.tool_profile);
    }
    limits.enable_safety_height_guard = this->get_parameter("enable_safety_height_guard").as_bool();
    limits.enable_auto_arch_replan = this->get_parameter("enable_auto_arch_replan").as_bool();
    limits.min_safe_z_m = this->get_parameter("min_safe_z_m").as_double();
    limits.safe_arch_z_m = this->get_parameter("safe_arch_z_m").as_double();
    planner_.set_limits(limits);

    std::string urdf_path = this->get_parameter("urdf_path").as_string();
    if (urdf_path.empty()) {
      urdf_path =
        ament_index_cpp::get_package_share_directory("rm_description") + "/urdf/rm_65_6fb.urdf";
    } else {
      urdf_path = expand_user_path(urdf_path);
    }
    std::string err;
    if (!planner_.load_urdf_file(urdf_path, err)) {
      RCLCPP_FATAL(this->get_logger(), "Planner init failed: %s", err.c_str());
      throw std::runtime_error(err);
    }

    // Dynamic parameter callback for future safety-height / tool-length tuning UI
    param_cb_handle_ = this->add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & params) {
        std::lock_guard<std::mutex> lock(state_mutex_);
        PlannerLimits lim = planner_.limits();
        for (const auto & p : params) {
          if (p.get_name() == "min_safe_z_m") {
            lim.min_safe_z_m = p.as_double();
          } else if (p.get_name() == "safe_arch_z_m") {
            lim.safe_arch_z_m = p.as_double();
          } else if (p.get_name() == "enable_safety_height_guard") {
            lim.enable_safety_height_guard = p.as_bool();
          } else if (p.get_name() == "enable_auto_arch_replan") {
            lim.enable_auto_arch_replan = p.as_bool();
          } else if (p.get_name() == "tool_profile") {
            lim.tool_profile = p.as_string();
            lim.tcp_offset_xyz =
              SCurveTrajectoryPlanner::default_tcp_offset_for_profile(lim.tool_profile);
          } else if (p.get_name() == "tcp_offset_xyz") {
            const auto tv = p.as_double_array();
            if (tv.size() != 3) {
              rcl_interfaces::msg::SetParametersResult r;
              r.successful = false;
              r.reason = "tcp_offset_xyz must have 3 elements";
              return r;
            }
            lim.tcp_offset_xyz = Eigen::Vector3d(tv[0], tv[1], tv[2]);
          }
        }
        planner_.set_limits(lim);
        rcl_interfaces::msg::SetParametersResult res;
        res.successful = true;
        return res;
      });

    sub_joint_states_ = this->create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", 50,
      [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
        if (msg->position.size() < 6) {
          return;
        }
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (msg->name.size() == msg->position.size()) {
          static const std::array<std::string, 6> expected{
            "joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};
          bool matched = true;
          std::array<double, 6> tmp{};
          for (std::size_t i = 0; i < 6; ++i) {
            auto it = std::find(msg->name.begin(), msg->name.end(), expected[i]);
            if (it == msg->name.end()) {
              matched = false;
              break;
            }
            const std::size_t idx = static_cast<std::size_t>(std::distance(msg->name.begin(), it));
            tmp[i] = msg->position[idx];
          }
          if (matched) {
            q_actual_ = tmp;
            has_joint_state_ = true;
            return;
          }
        }
        for (std::size_t i = 0; i < 6; ++i) {
          q_actual_[i] = msg->position[i];
        }
        has_joint_state_ = true;
      });

    sub_arm_pose_ = this->create_subscription<geometry_msgs::msg::Pose>(
      "/rm_driver/udp_arm_position", 50,
      [this](const geometry_msgs::msg::Pose::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(state_mutex_);
        pose_actual_ = *msg;
        has_arm_pose_ = true;
      });

    sub_tool_state_ = this->create_subscription<rm_screw_interfaces::msg::ToolSystemState>(
      "/tool_manager/state", 20,
      [this](const rm_screw_interfaces::msg::ToolSystemState::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (!replaying_ || returning_to_start_abort_ || !monitor_gripper_grasp_) {
          empty_grasp_streak_ = 0;
          return;
        }
        if (msg->state_valid && msg->active_tool_id == "gripper_90d" && !msg->gripper_grasped) {
          ++empty_grasp_streak_;
          if (empty_grasp_streak_ >= empty_grasp_debounce_count_) {
            std::string abort_msg;
            (void)trigger_return_to_start_and_abort_locked(
              "Gripper empty/drop detected during replay", abort_msg);
            RCLCPP_ERROR(this->get_logger(), "AUTO-ABORT: %s", abort_msg.c_str());
          }
        } else {
          empty_grasp_streak_ = 0;
        }
      });

    pub_movej_ = this->create_publisher<rm_ros_interfaces::msg::Jointpos>(
      "/rm_driver/movej_canfd_cmd", 10);
    pub_stop_ = this->create_publisher<std_msgs::msg::Empty>(
      "/rm_driver/move_stop_cmd", 10);

    record_srv_ = this->create_service<rm_task_orchestrator::srv::TrajectoryRecordControl>(
      "/trajectory_recorder/record_control",
      std::bind(
        &TrajectoryRecorderReplayerNode::handle_record_control,
        this, std::placeholders::_1, std::placeholders::_2));

    replay_srv_ = this->create_service<rm_task_orchestrator::srv::TrajectoryReplayControl>(
      "/trajectory_replayer/replay_control",
      std::bind(
        &TrajectoryRecorderReplayerNode::handle_replay_control,
        this, std::placeholders::_1, std::placeholders::_2));

    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / control_rate_hz_));
    replay_timer_ = this->create_wall_timer(
      period, std::bind(&TrajectoryRecorderReplayerNode::on_replay_tick, this));

    RCLCPP_INFO(
      this->get_logger(),
      "trajectory_recorder_replayer_node ready (root=%s, rate=%.1fHz, tool=%s, min_safe_z=%.3fm)",
      output_root_dir_.c_str(),
      control_rate_hz_,
      limits.tool_profile.c_str(),
      limits.min_safe_z_m);
  }

private:
  void handle_record_control(
    const std::shared_ptr<rm_task_orchestrator::srv::TrajectoryRecordControl::Request> req,
    std::shared_ptr<rm_task_orchestrator::srv::TrajectoryRecordControl::Response> res)
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    const std::string & act = req->action;

    if (act == "start") {
      recording_active_ = true;
      rec_session_name_ = sanitize_folder_name(req->session_name);
      rec_waypoints_.clear();
      res->success = true;
      res->waypoint_count = 0;
      res->trajectory_dir = "";
      res->message = "Trajectory recording started";
      return;
    }

    if (act == "cancel") {
      recording_active_ = false;
      rec_waypoints_.clear();
      res->success = true;
      res->waypoint_count = 0;
      res->trajectory_dir = "";
      res->message = "Trajectory recording canceled";
      return;
    }

    if (act == "add_waypoint") {
      if (!recording_active_) {
        res->success = false;
        res->message = "Recording session not started";
        return;
      }
      if (!has_joint_state_) {
        res->success = false;
        res->message = "No /joint_states received yet";
        return;
      }
      TaughtWaypoint wp;
      wp.name = req->waypoint_name.empty()
                  ? ("wp_" + std::to_string(rec_waypoints_.size()))
                  : req->waypoint_name;
      wp.role = req->role.empty()
                  ? (rec_waypoints_.empty() ? "start" : "checkpoint")
                  : req->role;
      wp.motion_type = req->motion_type.empty() ? "joint_scurve" : req->motion_type;
      wp.stop_at_point = req->stop_at_point || (wp.role == "start") || (wp.role == "end");
      wp.q = q_actual_;
      planner_.compute_fk(wp.q, wp.pos, wp.quat);
      wp.tool_action = req->tool_action;
      rec_waypoints_.push_back(wp);

      res->success = true;
      res->waypoint_count = static_cast<int32_t>(rec_waypoints_.size());
      res->message = "Added waypoint '" + wp.name + "'";
      return;
    }

    if (act == "finish") {
      if (!recording_active_) {
        res->success = false;
        res->message = "No active recording session";
        return;
      }
      if (rec_waypoints_.size() < 2) {
        res->success = false;
        res->waypoint_count = static_cast<int32_t>(rec_waypoints_.size());
        res->message = "Need at least 2 waypoints (start and end) to finish";
        return;
      }

      rec_waypoints_.front().role = "start";
      rec_waypoints_.front().stop_at_point = true;
      rec_waypoints_.back().role = "end";
      rec_waypoints_.back().stop_at_point = true;

      PlannedTrajectory planned;
      std::string err;
      const double dt = 1.0 / control_rate_hz_;
      if (!planner_.plan_trajectory(rec_waypoints_, dt, 1.0, planned, err)) {
        res->success = false;
        res->waypoint_count = static_cast<int32_t>(rec_waypoints_.size());
        res->message = "S-curve planning failed: " + err;
        return;
      }

      const std::string dir_path = build_flat_trajectory_dir(
        output_root_dir_, rec_session_name_, std::chrono::system_clock::now());
      if (!SCurveTrajectoryPlanner::save_flat_trajectory_folder(
            dir_path, rec_session_name_, planned, err))
      {
        res->success = false;
        res->message = err;
        return;
      }

      recording_active_ = false;
      res->success = true;
      res->trajectory_dir = dir_path;
      res->waypoint_count = static_cast<int32_t>(planned.waypoints.size());
      res->message = "Saved S-curve trajectory (" +
                     std::to_string(planned.metrics.num_samples) + " samples)";
      RCLCPP_INFO(
        this->get_logger(),
        "Trajectory SAVED: dir=%s, waypoints=%d, samples=%d, duration=%.2fs, min_z=%.3fm, auto_arch=%d",
        dir_path.c_str(),
        res->waypoint_count,
        planned.metrics.num_samples,
        planned.metrics.duration_sec,
        planned.metrics.min_arm_and_tool_z_m,
        planned.metrics.auto_arch_replans);
      return;
    }

    res->success = false;
    res->message = "Unknown action: " + act;
  }

  void handle_replay_control(
    const std::shared_ptr<rm_task_orchestrator::srv::TrajectoryReplayControl::Request> req,
    std::shared_ptr<rm_task_orchestrator::srv::TrajectoryReplayControl::Response> res)
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (req->action == "set_start") {
      if (!has_joint_state_) {
        res->success = false;
        res->message = "Cannot record start position before receiving /joint_states";
        return;
      }
      start_q_ = q_actual_;
      has_start_q_ = true;
      res->success = true;
      res->message = "Start position saved";
      return;
    }

    if (req->action == "reset_abort") {
      aborted_ = false;
      returning_to_start_abort_ = false;
      empty_grasp_streak_ = 0;
      res->success = true;
      res->message = "Abort latch cleared";
      return;
    }

    if (req->action == "return_to_start_and_abort" || req->action == "abort_empty_grasp") {
      std::string msg;
      res->success = trigger_return_to_start_and_abort_locked(
        "Empty-grasp abort requested", msg);
      res->message = msg;
      return;
    }

    if (req->action == "stop") {
      replaying_ = false;
      returning_to_start_abort_ = false;
      replay_samples_.clear();
      replay_idx_ = 0;
      empty_grasp_streak_ = 0;
      pub_stop_->publish(std_msgs::msg::Empty());
      res->success = true;
      res->message = "Replay stopped";
      RCLCPP_WARN(this->get_logger(), "Trajectory replay STOPPED by request");
      return;
    }

    if (req->action == "play") {
      if (aborted_) {
        res->success = false;
        res->message = "Program ABORTED (empty grasp); call reset_abort or restart before playing";
        return;
      }
      if (replaying_) {
        res->success = false;
        res->message = "Already replaying a trajectory";
        return;
      }
      if (!has_joint_state_) {
        res->success = false;
        res->message = "Cannot replay before receiving /joint_states";
        return;
      }

      PlannedTrajectory loaded;
      std::string err;
      if (!SCurveTrajectoryPlanner::load_flat_trajectory_folder(req->trajectory_dir, loaded, err)) {
        res->success = false;
        res->message = err;
        return;
      }

      const double speed_scale = req->speed_scale > 0.0 ? std::clamp(req->speed_scale, 0.05, 1.0) : 1.0;
      std::vector<std::array<double, 6>> queue;

      double max_start_diff = 0.0;
      for (std::size_t j = 0; j < 6; ++j) {
        max_start_diff = std::max(max_start_diff, std::abs(q_actual_[j] - loaded.samples[0].q[j]));
      }
      if (max_start_diff > 0.005) {
        PlannedTrajectory lead_in;
        if (!planner_.plan_point_to_point(
              q_actual_, loaded.samples[0].q, 1.0 / control_rate_hz_, speed_scale, lead_in, err))
        {
          res->success = false;
          res->message = "Lead-in planning failed: " + err;
          return;
        }
        for (const auto & s : lead_in.samples) {
          queue.push_back(s.q);
        }
      }

      const auto scaled_main = SCurveTrajectoryPlanner::resample_for_speed_scale(
        loaded.samples, 1.0 / control_rate_hz_, speed_scale);
      for (const auto & q : scaled_main) {
        queue.push_back(q);
      }

      start_q_ = loaded.samples[0].q;
      has_start_q_ = true;
      empty_grasp_streak_ = 0;
      returning_to_start_abort_ = false;
      replay_samples_ = std::move(queue);
      replay_idx_ = 0;
      replaying_ = true;
      const double total_dur_s = static_cast<double>(replay_samples_.size()) / control_rate_hz_;
      std::ostringstream oss;
      oss << std::fixed << std::setprecision(1)
          << "Replay started (" << replay_samples_.size() << " ticks, "
          << total_dur_s << "s @ " << std::setprecision(2) << speed_scale << "x)";
      res->success = true;
      res->message = oss.str();
      RCLCPP_INFO(
        this->get_logger(),
        "Trajectory replay STARTED: dir=%s, ticks=%zu, dur=%.1fs, speed_scale=%.2fx",
        req->trajectory_dir.c_str(),
        replay_samples_.size(),
        total_dur_s,
        speed_scale);
      return;
    }

    res->success = false;
    res->message = "Unknown replay action: " + req->action;
  }

  bool trigger_return_to_start_and_abort_locked(
    const std::string & reason, std::string & out_msg)
  {
    replaying_ = false;
    replay_samples_.clear();
    replay_idx_ = 0;
    empty_grasp_streak_ = 0;
    aborted_ = true;
    pub_stop_->publish(std_msgs::msg::Empty());

    if (!has_joint_state_ || !has_start_q_) {
      returning_to_start_abort_ = false;
      out_msg = reason + " (no start_q/joint_state; stopped in place & aborted)";
      RCLCPP_ERROR(this->get_logger(), "%s", out_msg.c_str());
      if (exit_on_empty_grasp_abort_) {
        rclcpp::shutdown();
      }
      return true;
    }

    double max_diff = 0.0;
    for (std::size_t j = 0; j < 6; ++j) {
      max_diff = std::max(max_diff, std::abs(q_actual_[j] - start_q_[j]));
    }
    if (max_diff <= 0.005) {
      returning_to_start_abort_ = false;
      out_msg = reason + " (already at start; aborted)";
      RCLCPP_ERROR(this->get_logger(), "%s", out_msg.c_str());
      if (exit_on_empty_grasp_abort_) {
        rclcpp::shutdown();
      }
      return true;
    }

    PlannedTrajectory ret_traj;
    std::string err;
    if (!planner_.plan_point_to_point(
          q_actual_, start_q_, 1.0 / control_rate_hz_, return_to_start_speed_scale_, ret_traj, err))
    {
      returning_to_start_abort_ = false;
      out_msg = reason + " (return-to-start plan failed: " + err + "; aborted in place)";
      RCLCPP_ERROR(this->get_logger(), "%s", out_msg.c_str());
      if (exit_on_empty_grasp_abort_) {
        rclcpp::shutdown();
      }
      return false;
    }

    replay_samples_.clear();
    replay_samples_.reserve(ret_traj.samples.size());
    for (const auto & s : ret_traj.samples) {
      replay_samples_.push_back(s.q);
    }
    replay_idx_ = 0;
    replaying_ = true;
    returning_to_start_abort_ = true;
    out_msg = reason + " -> returning to start (" +
      std::to_string(replay_samples_.size()) + " ticks) and aborting program";
    RCLCPP_ERROR(this->get_logger(), "%s", out_msg.c_str());
    return true;
  }

  void on_replay_tick()
  {
    std::array<double, 6> q_cmd{};
    bool should_pub = false;
    bool finished_now = false;
    bool finished_abort_return = false;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (!replaying_) {
        return;
      }
      if (replay_idx_ < replay_samples_.size()) {
        q_cmd = replay_samples_[replay_idx_++];
        should_pub = true;
      }
      if (replay_idx_ >= replay_samples_.size()) {
        replaying_ = false;
        finished_now = true;
        finished_abort_return = returning_to_start_abort_;
        returning_to_start_abort_ = false;
      }
    }

    if (should_pub) {
      rm_ros_interfaces::msg::Jointpos cmd;
      cmd.joint.resize(6);
      for (std::size_t i = 0; i < 6; ++i) {
        cmd.joint[i] = static_cast<float>(q_cmd[i]);
      }
      cmd.follow = canfd_follow_;
      cmd.expand = 0.0f;
      cmd.dof = 6;
      pub_movej_->publish(cmd);
    }
    if (finished_now) {
      if (finished_abort_return) {
        RCLCPP_ERROR(
          this->get_logger(),
          "Returned to start after empty-grasp abort; program ABORTED%s",
          exit_on_empty_grasp_abort_ ? " (shutting down)" : "");
        if (exit_on_empty_grasp_abort_) {
          rclcpp::shutdown();
        }
      } else {
        RCLCPP_INFO(this->get_logger(), "Trajectory replay FINISHED cleanly");
      }
    }
  }

  std::string output_root_dir_;
  double control_rate_hz_{50.0};
  bool canfd_follow_{false};
  SCurveTrajectoryPlanner planner_;

  std::mutex state_mutex_;
  std::array<double, 6> q_actual_{};
  bool has_joint_state_{false};
  geometry_msgs::msg::Pose pose_actual_;
  bool has_arm_pose_{false};

  bool recording_active_{false};
  std::string rec_session_name_;
  std::vector<TaughtWaypoint> rec_waypoints_;

  bool replaying_{false};
  bool returning_to_start_abort_{false};
  bool aborted_{false};
  bool has_start_q_{false};
  std::array<double, 6> start_q_{};
  bool monitor_gripper_grasp_{false};
  int empty_grasp_debounce_count_{3};
  int empty_grasp_streak_{0};
  double return_to_start_speed_scale_{0.35};
  bool exit_on_empty_grasp_abort_{false};
  std::vector<std::array<double, 6>> replay_samples_;
  std::size_t replay_idx_{0};

  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_joint_states_;
  rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr sub_arm_pose_;
  rclcpp::Subscription<rm_screw_interfaces::msg::ToolSystemState>::SharedPtr sub_tool_state_;
  rclcpp::Publisher<rm_ros_interfaces::msg::Jointpos>::SharedPtr pub_movej_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr pub_stop_;
  rclcpp::Service<rm_task_orchestrator::srv::TrajectoryRecordControl>::SharedPtr record_srv_;
  rclcpp::Service<rm_task_orchestrator::srv::TrajectoryReplayControl>::SharedPtr replay_srv_;
  rclcpp::TimerBase::SharedPtr replay_timer_;
};

}  // namespace rm_task_orchestrator

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rm_task_orchestrator::TrajectoryRecorderReplayerNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
