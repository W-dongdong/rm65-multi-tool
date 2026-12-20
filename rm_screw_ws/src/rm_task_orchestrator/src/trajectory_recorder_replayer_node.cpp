#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <future>
#include <iomanip>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <yaml-cpp/yaml.h>

#include "geometry_msgs/msg/pose.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/executors/multi_threaded_executor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rm_ros_interfaces/msg/jointpos.hpp"
#include "rm_screw_interfaces/msg/tool_system_state.hpp"
#include "rm_screw_interfaces/srv/tool_control.hpp"
#include "rm_task_orchestrator/scurve_trajectory_planner.hpp"
#include "rm_task_orchestrator/srv/trajectory_record_control.hpp"
#include "rm_task_orchestrator/srv/trajectory_replay_control.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_msgs/msg/string.hpp"

namespace fs = std::filesystem;

namespace rm_task_orchestrator
{

namespace
{

inline int64_t mono_now_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

std::string json_escape(const std::string & s)
{
  std::ostringstream oss;
  for (unsigned char c : s) {
    switch (c) {
      case '"': oss << "\\\""; break;
      case '\\': oss << "\\\\"; break;
      case '\b': oss << "\\b"; break;
      case '\f': oss << "\\f"; break;
      case '\n': oss << "\\n"; break;
      case '\r': oss << "\\r"; break;
      case '\t': oss << "\\t"; break;
      default:
        if (c < 0x20) {
          oss << "\\u" << std::hex << std::setw(4) << std::setfill('0') << static_cast<int>(c)
              << std::dec;
        } else {
          oss << static_cast<char>(c);
        }
    }
  }
  return oss.str();
}

std::string resolve_repo_root(const std::string & pkg_name)
{
  const char * env_root = std::getenv("RM_REPO_ROOT");
  if (env_root != nullptr && env_root[0] != '\0') {
    const fs::path p = expand_user_path(env_root);
    std::error_code ec;
    if (fs::is_directory(p, ec)) {
      return p.string();
    }
  }

  try {
    fs::path p = ament_index_cpp::get_package_share_directory(pkg_name);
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

  const fs::path dev_path = expand_user_path("~/Desktop/robot_arm_dev");
  std::error_code ec;
  if (fs::is_directory(dev_path, ec)) {
    return dev_path.string();
  }
  return expand_user_path("~/Desktop/robot_arm");
}

struct TaskStep
{
  std::string step_id;
  std::string name;
  std::string role{"checkpoint"};
  std::string skill;
  bool has_pose{true};
  std::array<double, 6> q{};
  std::string motion_type{"joint_scurve"};
  bool stop_at_point{false};
  std::string tool{"any"};
  std::string tool_action{"none"};
  std::map<std::string, std::string> tool_params_str;
  std::map<std::string, double> tool_params_num;
  std::map<std::string, bool> tool_params_bool;
  std::string hold_monitor{"none"};
  std::string on_fail{"pause"};
  double dwell_s{0.0};
  double approach_offset_mm{50.0};
  bool placeholder{false};
  bool early_stop_on_torque{false};
  bool check_screwdriver_fault_while_moving{false};
  bool ensure_feed_delay{false};
};

bool is_releasing_action(const std::string & act)
{
  return act == "release" || act == "open" || act == "stop" || act == "unmount";
}

bool must_stop_at_step(const TaskStep & st, std::size_t idx, std::size_t total)
{
  return st.stop_at_point ||
         (idx + 1 >= total) ||
         (!st.tool_action.empty() && st.tool_action != "none") ||
         (st.dwell_s > 0.0) ||
         (st.skill == "screw_hole");
}

bool read_q6_from_node(const YAML::Node & n, std::array<double, 6> & q_out)
{
  YAML::Node arr;
  if (n["joints_rad"] && n["joints_rad"].IsSequence()) {
    arr = n["joints_rad"];
  } else if (n["q"] && n["q"].IsSequence()) {
    arr = n["q"];
  } else if (n["joint_positions_rad"] && n["joint_positions_rad"].IsSequence()) {
    arr = n["joint_positions_rad"];
  } else {
    return false;
  }
  if (arr.size() < 6) {
    return false;
  }
  for (std::size_t i = 0; i < 6; ++i) {
    const double v = arr[i].as<double>();
    if (!std::isfinite(v)) {
      return false;
    }
    q_out[i] = v;
  }
  return true;
}

void parse_tool_params(const YAML::Node & tp_node, TaskStep & st)
{
  if (!tp_node || !tp_node.IsMap()) {
    return;
  }
  for (auto it = tp_node.begin(); it != tp_node.end(); ++it) {
    if (!it->first.IsScalar() || !it->second.IsScalar()) {
      continue;
    }
    const std::string key = it->first.as<std::string>();
    const std::string raw = it->second.as<std::string>();
    st.tool_params_str[key] = raw;

    if (raw == "true" || raw == "True" || raw == "TRUE") {
      st.tool_params_bool[key] = true;
      continue;
    }
    if (raw == "false" || raw == "False" || raw == "FALSE") {
      st.tool_params_bool[key] = false;
      continue;
    }
    try {
      std::size_t idx = 0;
      const double dv = std::stod(raw, &idx);
      if (idx == raw.size() && std::isfinite(dv)) {
        st.tool_params_num[key] = dv;
      }
    } catch (const std::exception &) {
    }
  }
}

double get_tp_num(const TaskStep & st, const std::string & key, double def_val)
{
  auto it = st.tool_params_num.find(key);
  if (it != st.tool_params_num.end() && std::isfinite(it->second)) {
    return it->second;
  }
  return def_val;
}

bool get_tp_bool(const TaskStep & st, const std::string & key, bool def_val)
{
  auto it = st.tool_params_bool.find(key);
  if (it != st.tool_params_bool.end()) {
    return it->second;
  }
  return def_val;
}

std::string get_tp_str(const TaskStep & st, const std::string & key, const std::string & def_val)
{
  auto it = st.tool_params_str.find(key);
  if (it != st.tool_params_str.end() && !it->second.empty()) {
    return it->second;
  }
  return def_val;
}

TaskStep parse_task_step_node(
  const YAML::Node & n,
  std::size_t idx,
  const std::string & default_role,
  bool & ok_out,
  std::string & err_out)
{
  TaskStep st;
  ok_out = false;
  if (!n || !n.IsMap()) {
    err_out = "Step entry at index " + std::to_string(idx) + " is not a map";
    return st;
  }

  if (n["id"] && n["id"].IsScalar() && !n["id"].as<std::string>().empty()) {
    st.step_id = n["id"].as<std::string>();
  } else if (n["step_id"] && n["step_id"].IsScalar() && !n["step_id"].as<std::string>().empty()) {
    st.step_id = n["step_id"].as<std::string>();
  } else {
    st.step_id = "step_" + std::to_string(idx);
  }
  st.name = (n["name"] && n["name"].IsScalar())
              ? n["name"].as<std::string>()
              : ("WP" + std::to_string(idx + 1));
  st.role = (n["role"] && n["role"].IsScalar())
              ? n["role"].as<std::string>()
              : default_role;
  st.skill = (n["skill"] && n["skill"].IsScalar())
               ? n["skill"].as<std::string>()
               : "";
  const std::string kind_str =
    (n["kind"] && n["kind"].IsScalar()) ? n["kind"].as<std::string>() : "";
  const std::string task_str =
    (n["task"] && n["task"].IsScalar()) ? n["task"].as<std::string>() : "";
  if (n["has_pose"] && n["has_pose"].IsScalar()) {
    st.has_pose = n["has_pose"].as<bool>();
  } else {
    st.has_pose =
      (n["joints_rad"] && n["joints_rad"].IsSequence()) ||
      (n["q"] && n["q"].IsSequence()) ||
      (n["joint_positions_rad"] && n["joint_positions_rad"].IsSequence());
  }
  if (st.has_pose) {
    if (!read_q6_from_node(n, st.q)) {
      err_out = "Posed step '" + st.name + "' is missing valid 6-DoF joints_rad";
      return st;
    }
  }
  st.motion_type = (n["motion_type"] && n["motion_type"].IsScalar())
                     ? n["motion_type"].as<std::string>()
                     : "joint_scurve";
  if (st.motion_type != "joint_scurve" && st.motion_type != "linear_scurve") {
    st.motion_type = "joint_scurve";
  }
  st.tool = (n["tool"] && n["tool"].IsScalar())
              ? n["tool"].as<std::string>()
              : "any";
  st.tool_action = (n["tool_action"] && n["tool_action"].IsScalar())
                     ? n["tool_action"].as<std::string>()
                     : "none";
  if (st.tool_action.empty()) {
    st.tool_action = "none";
  }
  if (st.tool_action == "mount_auto" || st.tool_action == "unmount" ||
      kind_str == "tool_change" || task_str == "change_tool")
  {
    st.skill = "tool_change";
  }
  if (n["tool_params"]) {
    parse_tool_params(n["tool_params"], st);
  }
  st.hold_monitor = (n["hold_monitor"] && n["hold_monitor"].IsScalar())
                      ? n["hold_monitor"].as<std::string>()
                      : "none";
  if (st.hold_monitor != "suction_attached" && st.hold_monitor != "gripper_grasped") {
    st.hold_monitor = "none";
  }
  st.on_fail = (n["on_fail"] && n["on_fail"].IsScalar())
                 ? n["on_fail"].as<std::string>()
                 : "pause";
  if (st.on_fail != "return_start_abort" && st.on_fail != "pause" && st.on_fail != "continue") {
    st.on_fail = "pause";
  }
  if (n["dwell_s"] && n["dwell_s"].IsScalar()) {
    const double d = n["dwell_s"].as<double>();
    st.dwell_s = (std::isfinite(d) && d > 0.0) ? std::min(d, 60.0) : 0.0;
  }
  if (n["placeholder"] && n["placeholder"].IsScalar()) {
    st.placeholder = n["placeholder"].as<bool>();
  }
  if (n["approach_offset_mm"] && n["approach_offset_mm"].IsScalar()) {
    const double a = n["approach_offset_mm"].as<double>();
    if (std::isfinite(a) && a > 0.0) {
      st.approach_offset_mm = std::clamp(a, 10.0, 200.0);
    }
  } else if (st.skill == "screw_hole") {
    const double a = get_tp_num(st, "approach_offset_mm", 50.0);
    st.approach_offset_mm = std::clamp(a, 10.0, 200.0);
  }
  st.stop_at_point =
    (n["stop_at_point"] && n["stop_at_point"].IsScalar())
      ? n["stop_at_point"].as<bool>()
      : (st.role == "start" || st.role == "end");
  if (st.tool_action != "none" || st.dwell_s > 0.0 || st.skill == "screw_hole") {
    st.stop_at_point = true;
  }

  ok_out = true;
  return st;
}

bool load_taught_waypoints_json(
  const fs::path & json_path,
  std::vector<TaskStep> & steps_out,
  std::string & err_out)
{
  steps_out.clear();
  try {
    const YAML::Node doc = YAML::LoadFile(json_path.string());
    if (doc["steps"] && doc["steps"].IsSequence()) {
      std::size_t idx = 0;
      for (const auto & item : doc["steps"]) {
        bool ok = false;
        TaskStep st = parse_task_step_node(item, idx, "checkpoint", ok, err_out);
        if (!ok) {
          return false;
        }
        steps_out.push_back(std::move(st));
        ++idx;
      }
    } else if (doc["checkpoints"] && doc["checkpoints"].IsSequence()) {
      std::size_t idx = 0;
      for (const auto & item : doc["checkpoints"]) {
        bool ok = false;
        TaskStep st = parse_task_step_node(item, idx, "checkpoint", ok, err_out);
        if (!ok) {
          return false;
        }
        steps_out.push_back(std::move(st));
        ++idx;
      }
      if (doc["endpoint"] && doc["endpoint"].IsMap()) {
        bool ok = false;
        TaskStep ep = parse_task_step_node(doc["endpoint"], idx, "end", ok, err_out);
        if (!ok) {
          return false;
        }
        steps_out.push_back(std::move(ep));
      }
    } else {
      err_out = "taught_waypoints.json contains neither steps[] nor checkpoints[]";
      return false;
    }
  } catch (const std::exception & exc) {
    err_out = std::string("Failed to parse taught_waypoints.json: ") + exc.what();
    return false;
  }

  if (steps_out.empty()) {
    err_out = "taught_waypoints.json has no steps";
    return false;
  }
  steps_out.back().stop_at_point = true;
  return true;
}

bool build_tool_control_request(
  const TaskStep & st,
  std::shared_ptr<rm_screw_interfaces::srv::ToolControl::Request> & req_out,
  double & timeout_s_out,
  bool & skip_action_out,
  std::string & skip_reason_out,
  std::string & err_out)
{
  skip_action_out = false;
  skip_reason_out.clear();
  err_out.clear();

  if (st.tool_action.empty() || st.tool_action == "none" || st.tool_action == "wait") {
    skip_action_out = true;
    return true;
  }
  if (st.skill == "screw_hole" && st.placeholder && st.tool_action == "none") {
    skip_action_out = true;
    skip_reason_out = "Ignoring placeholder screw_hole action on step '" + st.name + "'";
    return true;
  }

  req_out = std::make_shared<rm_screw_interfaces::srv::ToolControl::Request>();
  const double timeout_s = std::clamp(get_tp_num(st, "timeout_s", 3.0), 0.1, 60.0);
  const bool wait_done = get_tp_bool(st, "wait_done", true);
  timeout_s_out = std::max(12.0, timeout_s + 5.0);
  req_out->wait_done = wait_done;

  // QuickLink tool change actions
  if (st.tool_action == "mount_auto" || st.tool_action == "unmount" || st.skill == "tool_change") {
    req_out->target = "quicklink";
    if (st.tool_action == "mount_auto" || st.tool_action == "mount") {
      req_out->action = "mount";
      const std::string def_prof =
        (!st.tool.empty() && st.tool != "any") ? st.tool : "auto";
      req_out->tool_profile = get_tp_str(st, "tool_profile", def_prof);
    } else if (st.tool_action == "unmount") {
      req_out->action = "unmount";
      req_out->tool_profile =
        (!st.tool.empty() && st.tool != "any") ? st.tool : "auto";
    } else {
      err_out = "Unsupported tool_change action '" + st.tool_action + "'";
      return false;
    }
    return true;
  }

  // Suction EVS01 actions
  if (st.tool == "suction_evs01" ||
      st.tool_action == "suck" || st.tool_action == "release")
  {
    req_out->target = "suction";
    if (st.tool_action == "suck") {
      req_out->action = "suck";
      req_out->value = get_tp_num(st, "target_vacuum_pct", 60.0);
      req_out->aux_value = get_tp_num(st, "min_vacuum_pct", 30.0);
      req_out->limit_value = std::round(timeout_s * 10.0);
    } else if (st.tool_action == "release") {
      req_out->action = "release";
    } else if (st.tool_action == "stop") {
      req_out->action = "stop";
    } else {
      err_out = "Unsupported suction action '" + st.tool_action + "'";
      return false;
    }
    return true;
  }

  // Gripper 90D actions
  if (st.tool == "gripper_90d" ||
      st.tool_action == "grasp" || st.tool_action == "open" ||
      st.tool_action == "close" || st.tool_action == "move")
  {
    req_out->target = "gripper";
    if (st.tool_action == "grasp") {
      req_out->action = "grasp";
      const double force_pct = get_tp_num(st, "force_pct", 40.0);
      const double speed_pct = get_tp_num(st, "speed_pct", 40.0);
      req_out->value = force_pct;
      req_out->aux_value = speed_pct;
      req_out->limit_value = force_pct;
    } else if (st.tool_action == "open") {
      req_out->action = "open";
      req_out->value = 0.0;
      req_out->aux_value = get_tp_num(st, "speed_pct", 40.0);
      req_out->limit_value = get_tp_num(st, "force_pct", 40.0);
    } else if (st.tool_action == "close") {
      req_out->action = "close";
      req_out->value = 0.0;
      req_out->aux_value = get_tp_num(st, "speed_pct", 40.0);
      req_out->limit_value = get_tp_num(st, "force_pct", 40.0);
    } else if (st.tool_action == "move") {
      req_out->action = "move";
      req_out->value = get_tp_num(st, "position_mm", 0.0);
      req_out->aux_value = get_tp_num(st, "speed_pct", 40.0);
      req_out->limit_value = get_tp_num(st, "force_pct", 40.0);
    } else {
      err_out = "Unsupported gripper action '" + st.tool_action + "'";
      return false;
    }
    return true;
  }

  // Screwdriver ESP32 actions (MUST run before legacy suction stop fallback)
  if (st.tool == "screwdriver" ||
      st.tool_action == "next" || st.tool_action == "feed" || st.tool_action == "rotate")
  {
    req_out->target = "screwdriver";
    if (st.tool_action == "next" || st.tool_action == "feed" ||
        st.tool_action == "rotate" || st.tool_action == "stop")
    {
      req_out->action = st.tool_action;
      timeout_s_out = (st.tool_action == "next") ? 20.0 : 10.0;
      return true;
    }
    err_out = "Unsupported screwdriver action '" + st.tool_action + "'";
    return false;
  }

  // Explicit suction stop
  if (st.tool_action == "stop") {
    req_out->target = "suction";
    req_out->action = "stop";
    return true;
  }

  err_out = "Unsupported tool/action pair: tool='" + st.tool + "', action='" + st.tool_action + "'";
  return false;
}

enum class RunnerState
{
  IDLE,
  RUNNING,
  PAUSED,
  PAUSED_ON_FAULT,
  RETURNING,
  COMPLETED,
  STOPPED,
  ERROR
};

enum class RunnerPhase
{
  IDLE,
  MOVING,
  SETTLING,
  TOOL_ACTION,
  WAIT_TORQUE,
  DWELL,
  DONE,
  ABORT
};

const char * state_to_str(RunnerState s)
{
  switch (s) {
    case RunnerState::IDLE: return "IDLE";
    case RunnerState::RUNNING: return "RUNNING";
    case RunnerState::PAUSED: return "PAUSED";
    case RunnerState::PAUSED_ON_FAULT: return "PAUSED_ON_FAULT";
    case RunnerState::RETURNING: return "RETURNING";
    case RunnerState::COMPLETED: return "COMPLETED";
    case RunnerState::STOPPED: return "STOPPED";
    case RunnerState::ERROR: return "ERROR";
  }
  return "IDLE";
}

const char * phase_to_str(RunnerPhase p)
{
  switch (p) {
    case RunnerPhase::IDLE: return "IDLE";
    case RunnerPhase::MOVING: return "MOVING";
    case RunnerPhase::SETTLING: return "SETTLING";
    case RunnerPhase::TOOL_ACTION: return "TOOL_ACTION";
    case RunnerPhase::WAIT_TORQUE: return "WAIT_TORQUE";
    case RunnerPhase::DWELL: return "DWELL";
    case RunnerPhase::DONE: return "DONE";
    case RunnerPhase::ABORT: return "ABORT";
  }
  return "IDLE";
}

}  // namespace

class TrajectoryRecorderReplayerNode : public rclcpp::Node
{
public:
  TrajectoryRecorderReplayerNode()
  : Node("trajectory_recorder_replayer_node")
  {
    this->declare_parameter<std::string>("output_root_dir", "");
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
    this->declare_parameter<double>("max_following_error_rad", 0.35);
    this->declare_parameter<double>("joint_state_timeout_ms", 500.0);
    this->declare_parameter<bool>("monitor_gripper_grasp", false);
    this->declare_parameter<int>("empty_grasp_debounce_count", 3);
    this->declare_parameter<double>("return_to_start_speed_scale", 0.35);
    this->declare_parameter<bool>("exit_on_empty_grasp_abort", false);
    this->declare_parameter<double>("screwdriver_min_feed_to_rotate_delay_s", 1.0);

    monitor_gripper_grasp_ = this->get_parameter("monitor_gripper_grasp").as_bool();
    empty_grasp_debounce_count_ =
      std::max(1, static_cast<int>(this->get_parameter("empty_grasp_debounce_count").as_int()));
    return_to_start_speed_scale_ =
      std::clamp(this->get_parameter("return_to_start_speed_scale").as_double(), 0.05, 1.0);
    exit_on_empty_grasp_abort_ = this->get_parameter("exit_on_empty_grasp_abort").as_bool();
    max_following_error_rad_ =
      std::clamp(this->get_parameter("max_following_error_rad").as_double(), 0.02, 2.0);
    joint_state_timeout_ms_ =
      std::clamp(this->get_parameter("joint_state_timeout_ms").as_double(), 50.0, 5000.0);
    screwdriver_min_feed_to_rotate_delay_s_ =
      std::clamp(this->get_parameter("screwdriver_min_feed_to_rotate_delay_s").as_double(), 0.0, 10.0);

    std::string raw_root = this->get_parameter("output_root_dir").as_string();
    if (raw_root.empty()) {
      output_root_dir_ =
        (fs::path(resolve_repo_root("rm_task_orchestrator")) / "trajectories_recording").string();
    } else {
      output_root_dir_ = expand_user_path(raw_root);
    }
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
    if (limits.safe_arch_z_m < limits.min_safe_z_m) {
      limits.safe_arch_z_m = limits.min_safe_z_m;
    }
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

    // Separate callback groups so heavy S-curve planning in timer_cb_group_ NEVER starves
    // /joint_states or /tool_manager/state telemetry or stop/estop services.
    tool_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    telemetry_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    service_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    timer_cb_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    tool_client_ = this->create_client<rm_screw_interfaces::srv::ToolControl>(
      "/tool_manager/control", rmw_qos_profile_services_default, tool_cb_group_);

    // Strict dynamic parameter validation: process tool_profile BEFORE tcp_offset_xyz,
    // validate finiteness/ranges, reject unsupported read-only params.
    param_cb_handle_ = this->add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & params) {
        rcl_interfaces::msg::SetParametersResult res;
        res.successful = true;

        PlannerLimits lim;
        {
          std::lock_guard<std::mutex> plock(planner_mutex_);
          lim = planner_.limits();
        }
        double new_max_fe = 0.0;
        double new_js_to = 0.0;
        double new_ret_scale = 0.0;
        int new_debounce = 0;
        bool new_mon_grip = false;
        {
          std::lock_guard<std::mutex> slock(state_mutex_);
          new_max_fe = max_following_error_rad_;
          new_js_to = joint_state_timeout_ms_;
          new_ret_scale = return_to_start_speed_scale_;
          new_debounce = empty_grasp_debounce_count_;
          new_mon_grip = monitor_gripper_grasp_;
        }

        // First pass: validate parameter names and process tool_profile before explicit tcp_offset_xyz.
        bool has_explicit_tcp = false;
        Eigen::Vector3d explicit_tcp = Eigen::Vector3d::Zero();

        for (const auto & p : params) {
          const std::string & name = p.get_name();
          if (name == "tool_profile") {
            const std::string prof = p.as_string();
            lim.tool_profile = prof;
            lim.tcp_offset_xyz = SCurveTrajectoryPlanner::default_tcp_offset_for_profile(prof);
          } else if (name == "tcp_offset_xyz") {
            const auto tv = p.as_double_array();
            if (tv.size() != 3 || !std::isfinite(tv[0]) || !std::isfinite(tv[1]) ||
                !std::isfinite(tv[2]) || std::abs(tv[0]) > 1.0 ||
                std::abs(tv[1]) > 1.0 || std::abs(tv[2]) > 1.0)
            {
              res.successful = false;
              res.reason = "tcp_offset_xyz must have 3 finite elements in [-1.0, 1.0]";
              return res;
            }
            has_explicit_tcp = true;
            explicit_tcp = Eigen::Vector3d(tv[0], tv[1], tv[2]);
          } else if (name == "min_safe_z_m") {
            const double val = p.as_double();
            if (!std::isfinite(val) || val < -0.2 || val > 1.0) {
              res.successful = false;
              res.reason = "min_safe_z_m must be finite and in [-0.2, 1.0]";
              return res;
            }
            lim.min_safe_z_m = val;
          } else if (name == "safe_arch_z_m") {
            const double val = p.as_double();
            if (!std::isfinite(val) || val < -0.2 || val > 1.2) {
              res.successful = false;
              res.reason = "safe_arch_z_m must be finite and in [-0.2, 1.2]";
              return res;
            }
            lim.safe_arch_z_m = val;
          } else if (name == "max_linear_vel_m_s") {
            const double val = p.as_double();
            if (!std::isfinite(val) || val <= 0.0 || val > 0.5) {
              res.successful = false;
              res.reason = "max_linear_vel_m_s must be finite and in (0.0, 0.5]";
              return res;
            }
            lim.max_linear_vel_m_s = val;
          } else if (name == "enable_safety_height_guard") {
            lim.enable_safety_height_guard = p.as_bool();
          } else if (name == "enable_auto_arch_replan") {
            lim.enable_auto_arch_replan = p.as_bool();
          } else if (name == "max_following_error_rad") {
            const double val = p.as_double();
            if (!std::isfinite(val) || val < 0.02 || val > 2.0) {
              res.successful = false;
              res.reason = "max_following_error_rad must be finite and in [0.02, 2.0]";
              return res;
            }
            new_max_fe = val;
          } else if (name == "joint_state_timeout_ms") {
            const double val = p.as_double();
            if (!std::isfinite(val) || val < 50.0 || val > 5000.0) {
              res.successful = false;
              res.reason = "joint_state_timeout_ms must be finite and in [50.0, 5000.0]";
              return res;
            }
            new_js_to = val;
          } else if (name == "return_to_start_speed_scale") {
            const double val = p.as_double();
            if (!std::isfinite(val) || val < 0.05 || val > 1.0) {
              res.successful = false;
              res.reason = "return_to_start_speed_scale must be finite and in [0.05, 1.0]";
              return res;
            }
            new_ret_scale = val;
          } else if (name == "empty_grasp_debounce_count") {
            const int64_t val = p.as_int();
            if (val < 1 || val > 100) {
              res.successful = false;
              res.reason = "empty_grasp_debounce_count must be in [1, 100]";
              return res;
            }
            new_debounce = static_cast<int>(val);
          } else if (name == "monitor_gripper_grasp") {
            new_mon_grip = p.as_bool();
          } else {
            res.successful = false;
            res.reason = "Parameter '" + name + "' is read-only after startup";
            return res;
          }
        }

        if (has_explicit_tcp) {
          lim.tcp_offset_xyz = explicit_tcp;
        }
        if (lim.safe_arch_z_m < lim.min_safe_z_m) {
          res.successful = false;
          res.reason = "safe_arch_z_m must be >= min_safe_z_m";
          return res;
        }

        {
          std::lock_guard<std::mutex> plock(planner_mutex_);
          planner_.set_limits(lim);
        }
        {
          std::lock_guard<std::mutex> slock(state_mutex_);
          max_following_error_rad_ = new_max_fe;
          joint_state_timeout_ms_ = new_js_to;
          return_to_start_speed_scale_ = new_ret_scale;
          empty_grasp_debounce_count_ = new_debounce;
          monitor_gripper_grasp_ = new_mon_grip;
        }
        return res;
      });

    rclcpp::SubscriptionOptions tele_opts;
    tele_opts.callback_group = telemetry_cb_group_;

    sub_joint_states_ = this->create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", 50,
      [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
        if (msg->position.size() < 6) {
          return;
        }
        std::array<double, 6> tmp{};
        bool matched = false;
        if (msg->name.size() == msg->position.size()) {
          static const std::array<std::string, 6> expected{
            "joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};
          matched = true;
          for (std::size_t i = 0; i < 6; ++i) {
            auto it = std::find(msg->name.begin(), msg->name.end(), expected[i]);
            if (it == msg->name.end()) {
              matched = false;
              break;
            }
            const std::size_t idx = static_cast<std::size_t>(std::distance(msg->name.begin(), it));
            tmp[i] = msg->position[idx];
          }
        }
        if (!matched) {
          for (std::size_t i = 0; i < 6; ++i) {
            tmp[i] = msg->position[i];
          }
        }
        for (std::size_t i = 0; i < 6; ++i) {
          if (!std::isfinite(tmp[i])) {
            return;
          }
        }
        std::lock_guard<std::mutex> lock(state_mutex_);
        q_actual_ = tmp;
        has_joint_state_ = true;
        last_joint_state_mono_ns_ = mono_now_ns();
      },
      tele_opts);

    sub_arm_pose_ = this->create_subscription<geometry_msgs::msg::Pose>(
      "/rm_driver/udp_arm_position", 50,
      [this](const geometry_msgs::msg::Pose::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(state_mutex_);
        pose_actual_ = *msg;
        has_arm_pose_ = true;
      },
      tele_opts);

    sub_tool_state_ = this->create_subscription<rm_screw_interfaces::msg::ToolSystemState>(
      "/tool_manager/state", 20,
      std::bind(&TrajectoryRecorderReplayerNode::on_tool_state, this, std::placeholders::_1),
      tele_opts);

    pub_movej_ = this->create_publisher<rm_ros_interfaces::msg::Jointpos>(
      "/rm_driver/movej_canfd_cmd", 10);
    pub_stop_ = this->create_publisher<std_msgs::msg::Empty>(
      "/rm_driver/move_stop_cmd", 10);
    pub_status_ = this->create_publisher<std_msgs::msg::String>(
      "/trajectory_replayer/status", 10);

    record_srv_ = this->create_service<rm_task_orchestrator::srv::TrajectoryRecordControl>(
      "/trajectory_recorder/record_control",
      std::bind(
        &TrajectoryRecorderReplayerNode::handle_record_control,
        this, std::placeholders::_1, std::placeholders::_2),
      rmw_qos_profile_services_default, service_cb_group_);

    replay_srv_ = this->create_service<rm_task_orchestrator::srv::TrajectoryReplayControl>(
      "/trajectory_replayer/replay_control",
      std::bind(
        &TrajectoryRecorderReplayerNode::handle_replay_control,
        this, std::placeholders::_1, std::placeholders::_2),
      rmw_qos_profile_services_default, service_cb_group_);

    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / control_rate_hz_));
    replay_timer_ = this->create_wall_timer(
      period, std::bind(&TrajectoryRecorderReplayerNode::on_replay_tick, this), timer_cb_group_);

    publish_status_now();

    RCLCPP_INFO(
      this->get_logger(),
      "trajectory_recorder_replayer_node ready (root=%s, rate=%.1fHz, tool=%s, min_safe_z=%.3fm)",
      output_root_dir_.c_str(),
      control_rate_hz_,
      limits.tool_profile.c_str(),
      limits.min_safe_z_m);
  }

private:
  bool is_joint_state_fresh_locked(int64_t now_ns) const
  {
    return has_joint_state_ &&
           (static_cast<double>(now_ns - last_joint_state_mono_ns_) * 1e-6) <= joint_state_timeout_ms_;
  }

  void publish_status_now()
  {
    std::string payload;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      payload = format_status_json_locked();
      last_status_pub_ns_ = mono_now_ns();
    }
    std_msgs::msg::String msg;
    msg.data = std::move(payload);
    pub_status_->publish(msg);
  }

  std::string format_status_json_locked() const
  {
    std::ostringstream oss;
    oss << std::fixed
        << "{\"state\":\"" << state_to_str(state_) << "\""
        << ",\"trajectory_dir\":\"" << json_escape(current_traj_dir_) << "\""
        << ",\"step_id\":\"" << json_escape(active_step_id_) << "\""
        << ",\"step_name\":\"" << json_escape(active_step_name_) << "\""
        << ",\"step_index\":" << step_index_
        << ",\"total_steps\":" << total_steps_
        << ",\"phase\":\"" << phase_to_str(phase_) << "\""
        << ",\"dwell_elapsed_s\":" << std::setprecision(2) << dwell_elapsed_s_
        << ",\"dwell_total_s\":" << std::setprecision(2) << dwell_total_s_
        << ",\"hold_monitor\":\"" << json_escape(active_hold_monitor_) << "\""
        << ",\"message\":\"" << json_escape(status_message_) << "\"}";
    return oss.str();
  }

  void update_status_locked(
    RunnerState st,
    RunnerPhase ph,
    const std::string & msg)
  {
    state_ = st;
    phase_ = ph;
    status_message_ = msg;
    status_dirty_ = true;
  }

  void on_tool_state(const rm_screw_interfaces::msg::ToolSystemState::SharedPtr msg)
  {
    bool trigger_fault = false;
    std::string fault_reason;
    std::string on_fail_policy = "pause";
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (msg) {
        last_tool_state_ = *msg;
        has_tool_state_ = true;
        last_tool_state_mono_ns_ = mono_now_ns();
      }
      if (state_ != RunnerState::RUNNING) {
        hold_drop_streak_ = 0;
        return;
      }

      std::string guard = active_hold_monitor_;
      // Backward-compat fallback only during legacy CSV replay if monitor_gripper_grasp is set.
      if (guard == "none" && csv_replay_mode_ && monitor_gripper_grasp_) {
        guard = "gripper_grasped";
      }
      if (guard == "none") {
        hold_drop_streak_ = 0;
        return;
      }

      // Do NOT abort while executing a releasing tool action!
      if (phase_ == RunnerPhase::TOOL_ACTION &&
          batch_end_idx_ < steps_.size() &&
          is_releasing_action(steps_[batch_end_idx_].tool_action))
      {
        hold_drop_streak_ = 0;
        return;
      }

      bool dropped = false;
      if (msg->state_valid) {
        if (guard == "suction_attached" && !msg->suction_attached) {
          dropped = true;
          fault_reason = "Suction vacuum drop detected (hold_monitor=suction_attached)";
        } else if (guard == "gripper_grasped" && !msg->gripper_grasped) {
          dropped = true;
          fault_reason = "Gripper grasp drop detected (hold_monitor=gripper_grasped)";
        }
      }

      if (dropped) {
        ++hold_drop_streak_;
        if (hold_drop_streak_ >= empty_grasp_debounce_count_) {
          hold_drop_streak_ = 0;
          trigger_fault = true;
          if (!csv_replay_mode_ && batch_end_idx_ < steps_.size()) {
            on_fail_policy = steps_[batch_end_idx_].on_fail;
          }
        }
      } else {
        hold_drop_streak_ = 0;
      }
    }

    if (trigger_fault) {
      RCLCPP_ERROR(this->get_logger(), "HOLD MONITOR FAULT: %s (on_fail=%s)",
        fault_reason.c_str(), on_fail_policy.c_str());
      apply_fault_policy(fault_reason, on_fail_policy);
    }
  }

  void apply_fault_policy(
    const std::string & reason,
    const std::string & policy,
    bool force_screwdriver_stop = false)
  {
    if (policy == "continue") {
      RCLCPP_WARN(this->get_logger(), "Continuing past fault (%s)", reason.c_str());
      std::lock_guard<std::mutex> lock(state_mutex_);
      status_message_ = "WARN(continued): " + reason;
      status_dirty_ = true;
      return;
    }

    // Never leave the screwdriver spinning on any non-"continue" fault; never pull LOW after torque!
    bool should_stop_scr = false;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      const bool torque_latched = has_tool_state_ && last_tool_state_.screwdriver_torque;
      const bool scr_running = has_tool_state_ && last_tool_state_.screwdriver_running;
      const bool scr_wait_rotate =
        has_tool_state_ && (last_tool_state_.screwdriver_phase == "WAIT_ROTATE");
      should_stop_scr = !torque_latched && (force_screwdriver_stop || scr_running || scr_wait_rotate);
    }
    if (should_stop_scr) {
      send_safe_screwdriver_stop_async();
    }

    // Automatic return-to-start fault protection disabled: pause in place for all non-"continue" faults
    // (including legacy saved "return_start_abort" policies). Manual return_start remains available.
    if (policy == "return_start_abort") {
      RCLCPP_WARN(
        this->get_logger(),
        "Fault paused in place (return-to-start protection disabled): %s", reason.c_str());
    } else {
      RCLCPP_WARN(
        this->get_logger(),
        "Fault paused in place (policy=%s): %s", policy.c_str(), reason.c_str());
    }
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      replay_samples_.clear();
      replay_idx_ = 0;
      tool_call_in_flight_ = false;
      tool_future_ = {};
      mount_retry_wait_active_ = false;
      update_status_locked(RunnerState::PAUSED_ON_FAULT, RunnerPhase::IDLE, reason);
    }
    publish_status_now();
    return;
  }

  bool start_smooth_return_to_start(
    const std::string & reason,
    bool abort_after,
    std::string & out_msg)
  {
    bool have_js = false;
    bool have_start = false;
    std::array<double, 6> q_cur{};
    std::array<double, 6> q_target{};
    double ret_scale = 0.35;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      replay_samples_.clear();
      replay_idx_ = 0;
      tool_call_in_flight_ = false;
      tool_future_ = {};
      mount_retry_wait_active_ = false;
      active_hold_monitor_ = "none";
      hold_drop_streak_ = 0;
      abort_after_return_ = abort_after;
      if (abort_after) {
        aborted_ = true;
      }
      have_js = has_joint_state_;
      have_start = has_start_q_;
      q_cur = q_actual_;
      q_target = start_q_;
      ret_scale = return_to_start_speed_scale_;
    }

    if (!have_js || !have_start) {
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        update_status_locked(
          abort_after ? RunnerState::ERROR : RunnerState::STOPPED,
          RunnerPhase::ABORT,
          reason + " (no start_q/joint_state)");
      }
      publish_status_now();
      out_msg = reason + " (no start_q/joint_state; stopped in place without move_stop_cmd)";
      RCLCPP_ERROR(this->get_logger(), "%s", out_msg.c_str());
      if (abort_after && exit_on_empty_grasp_abort_) {
        rclcpp::shutdown();
      }
      return false;
    }

    double max_diff = 0.0;
    for (std::size_t j = 0; j < 6; ++j) {
      max_diff = std::max(max_diff, std::abs(q_cur[j] - q_target[j]));
    }
    if (max_diff <= 0.005) {
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        update_status_locked(
          abort_after ? RunnerState::ERROR : RunnerState::IDLE,
          abort_after ? RunnerPhase::ABORT : RunnerPhase::DONE,
          reason + " (already at start)");
      }
      publish_status_now();
      out_msg = reason + " (already at start)";
      if (abort_after && exit_on_empty_grasp_abort_) {
        rclcpp::shutdown();
      }
      return true;
    }

    // Plan OUTSIDE state_mutex_ using plan_return_to_start (can lift out of minor min_safe_z_m dip).
    PlannedTrajectory ret_traj;
    std::string err;
    bool ok = false;
    {
      std::lock_guard<std::mutex> plock(planner_mutex_);
      ok = planner_.plan_return_to_start(
        q_cur, q_target, 1.0 / control_rate_hz_, ret_scale, ret_traj, err);
    }
    if (!ok) {
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        update_status_locked(
          RunnerState::ERROR, RunnerPhase::ABORT,
          reason + " (return plan failed: " + err + ")");
      }
      publish_status_now();
      out_msg = reason + " (return-to-start plan failed: " + err + ")";
      RCLCPP_ERROR(this->get_logger(), "%s", out_msg.c_str());
      if (abort_after && exit_on_empty_grasp_abort_) {
        rclcpp::shutdown();
      }
      return false;
    }

    std::vector<std::array<double, 6>> queue;
    queue.reserve(ret_traj.samples.size());
    for (const auto & s : ret_traj.samples) {
      queue.push_back(s.q);
    }
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      replay_samples_ = std::move(queue);
      replay_idx_ = 0;
      target_q_ = q_target;
      update_status_locked(
        RunnerState::RETURNING, RunnerPhase::MOVING,
        reason + " -> smooth Ruckig return to start");
    }
    publish_status_now();
    out_msg = reason + " -> returning smoothly to start (" +
              std::to_string(ret_traj.samples.size()) + " ticks, no move_stop_cmd)";
    RCLCPP_WARN(this->get_logger(), "%s", out_msg.c_str());
    return true;
  }

  void handle_record_control(
    const std::shared_ptr<rm_task_orchestrator::srv::TrajectoryRecordControl::Request> req,
    std::shared_ptr<rm_task_orchestrator::srv::TrajectoryRecordControl::Response> res)
  {
    const std::string & act = req->action;

    if (act == "start") {
      std::lock_guard<std::mutex> lock(state_mutex_);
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
      std::lock_guard<std::mutex> lock(state_mutex_);
      recording_active_ = false;
      rec_waypoints_.clear();
      res->success = true;
      res->waypoint_count = 0;
      res->trajectory_dir = "";
      res->message = "Trajectory recording canceled";
      return;
    }

    if (act == "add_waypoint") {
      std::array<double, 6> q_snap{};
      std::size_t cur_count = 0;
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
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
        q_snap = q_actual_;
        cur_count = rec_waypoints_.size();
      }
      TaughtWaypoint wp;
      wp.name = req->waypoint_name.empty()
                  ? ("wp_" + std::to_string(cur_count))
                  : req->waypoint_name;
      wp.role = req->role.empty()
                  ? (cur_count == 0 ? "start" : "checkpoint")
                  : req->role;
      wp.motion_type = req->motion_type.empty() ? "joint_scurve" : req->motion_type;
      wp.stop_at_point = req->stop_at_point || (wp.role == "start") || (wp.role == "end");
      wp.q = q_snap;
      {
        std::lock_guard<std::mutex> plock(planner_mutex_);
        planner_.compute_fk(wp.q, wp.pos, wp.quat);
      }
      wp.tool_action = req->tool_action;

      std::lock_guard<std::mutex> lock(state_mutex_);
      rec_waypoints_.push_back(wp);
      res->success = true;
      res->waypoint_count = static_cast<int32_t>(rec_waypoints_.size());
      res->message = "Added waypoint '" + wp.name + "'";
      return;
    }

    if (act == "finish") {
      std::vector<TaughtWaypoint> wps_copy;
      std::string session_name;
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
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
        wps_copy = rec_waypoints_;
        session_name = rec_session_name_;
      }

      wps_copy.front().role = "start";
      wps_copy.front().stop_at_point = true;
      wps_copy.back().role = "end";
      wps_copy.back().stop_at_point = true;

      PlannedTrajectory planned;
      std::string err;
      const double dt = 1.0 / control_rate_hz_;
      bool ok = false;
      {
        std::lock_guard<std::mutex> plock(planner_mutex_);
        ok = planner_.plan_trajectory(wps_copy, dt, 1.0, planned, err);
      }
      if (!ok) {
        res->success = false;
        res->waypoint_count = static_cast<int32_t>(wps_copy.size());
        res->message = "S-curve planning failed: " + err;
        return;
      }

      const std::string dir_path = build_flat_trajectory_dir(
        output_root_dir_, session_name, std::chrono::system_clock::now());
      if (!SCurveTrajectoryPlanner::save_flat_trajectory_folder(
            dir_path, session_name, planned, err))
      {
        res->success = false;
        res->message = err;
        return;
      }

      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        recording_active_ = false;
      }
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
    const std::string & act = req->action;

    if (act == "set_start") {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (!has_joint_state_) {
        res->success = false;
        res->message = "Cannot record start position before receiving /joint_states";
        return;
      }
      start_q_ = q_actual_;
      has_start_q_ = true;
      has_explicit_start_q_ = true;
      res->success = true;
      res->message = "Start position saved";
      return;
    }

    if (act == "reset_abort") {
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        aborted_ = false;
        abort_after_return_ = false;
        hold_drop_streak_ = 0;
        if (state_ == RunnerState::ERROR) {
          update_status_locked(RunnerState::IDLE, RunnerPhase::IDLE, "Abort latch cleared");
        }
      }
      publish_status_now();
      res->success = true;
      res->message = "Abort latch cleared";
      return;
    }

    if (act == "return_start" || act == "return_to_start_and_abort" || act == "abort_empty_grasp") {
      const bool abort_after = (act != "return_start");
      std::string msg;
      res->success = start_smooth_return_to_start(
        abort_after ? "Empty-grasp abort requested" : "Manual return_start requested",
        abort_after,
        msg);
      res->message = msg;
      return;
    }

    if (act == "stop") {
      // Graceful stop: halt CANFD stream & clear queues WITHOUT publishing /rm_driver/move_stop_cmd!
      bool stop_safe_scr = false;
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        stop_safe_scr =
          has_tool_state_ && !last_tool_state_.screwdriver_torque &&
          (last_tool_state_.screwdriver_running ||
           last_tool_state_.screwdriver_phase == "WAIT_ROTATE");
        replay_samples_.clear();
        replay_idx_ = 0;
        tool_call_in_flight_ = false;
        tool_future_ = {};
        mount_retry_wait_active_ = false;
        active_hold_monitor_ = "none";
        hold_drop_streak_ = 0;
        aborted_ = false;
        abort_after_return_ = false;
        step_once_mode_ = false;
        update_status_locked(RunnerState::STOPPED, RunnerPhase::IDLE, "Stopped gracefully");
      }
      if (stop_safe_scr) {
        send_safe_screwdriver_stop_async();
      }
      publish_status_now();
      res->success = true;
      res->message = "Replay stopped gracefully (no move_stop_cmd)";
      RCLCPP_WARN(this->get_logger(), "Trajectory replay STOPPED gracefully by request");
      return;
    }

    if (act == "estop") {
      // Emergency stop: immediately publish /rm_driver/move_stop_cmd AND clear queues.
      pub_stop_->publish(std_msgs::msg::Empty());
      bool stop_spinning_screwdriver = false;
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        stop_spinning_screwdriver =
          has_tool_state_ && !last_tool_state_.screwdriver_torque &&
          (last_tool_state_.screwdriver_running ||
           last_tool_state_.screwdriver_phase == "WAIT_ROTATE");
        replay_samples_.clear();
        replay_idx_ = 0;
        tool_call_in_flight_ = false;
        tool_future_ = {};
        mount_retry_wait_active_ = false;
        active_hold_monitor_ = "none";
        hold_drop_streak_ = 0;
        abort_after_return_ = false;
        step_once_mode_ = false;
        update_status_locked(RunnerState::STOPPED, RunnerPhase::ABORT, "E-STOP issued");
      }
      if (stop_spinning_screwdriver) {
        send_safe_screwdriver_stop_async();
      }
      publish_status_now();
      res->success = true;
      res->message = "Emergency stop sent (/rm_driver/move_stop_cmd)";
      RCLCPP_ERROR(this->get_logger(), "Trajectory replay E-STOP issued by request");
      return;
    }

    if (act == "pause") {
      bool ok = false;
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (state_ == RunnerState::RUNNING) {
          update_status_locked(RunnerState::PAUSED, phase_, "Paused by request");
          ok = true;
        }
      }
      if (!ok) {
        res->success = false;
        res->message = "Cannot pause: runner is not RUNNING";
        return;
      }
      publish_status_now();
      res->success = true;
      res->message = "Paused (no move_stop_cmd)";
      return;
    }

    if (act == "resume") {
      const int64_t now_ns = mono_now_ns();
      bool need_replan = false;
      bool can_resume = false;
      std::array<double, 6> q_cur{};
      std::array<double, 6> q_next{};
      std::size_t idx_copy = 0;
      double speed = 1.0;
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (state_ != RunnerState::PAUSED && state_ != RunnerState::PAUSED_ON_FAULT) {
          res->success = false;
          res->message = "Cannot resume: runner is not PAUSED/PAUSED_ON_FAULT";
          return;
        }
        if (!is_joint_state_fresh_locked(now_ns)) {
          res->success = false;
          res->message = "Cannot resume: /joint_states missing or stale";
          return;
        }
        step_once_mode_ = false;
        q_cur = q_actual_;
        speed = speed_scale_;
        idx_copy = step_index_;
        if (phase_ == RunnerPhase::MOVING && replay_idx_ < replay_samples_.size()) {
          q_next = replay_samples_[replay_idx_];
          double diff = 0.0;
          for (std::size_t j = 0; j < 6; ++j) {
            diff = std::max(diff, std::abs(q_cur[j] - q_next[j]));
          }
          if (diff > 0.01) {
            need_replan = true;
          }
        }
        if (phase_ == RunnerPhase::DWELL) {
          // Reset monotonic dwell anchor so paused duration doesn't eat remaining dwell.
          dwell_start_mono_ns_ = now_ns - static_cast<int64_t>(dwell_elapsed_s_ * 1e9);
        }
        if (phase_ == RunnerPhase::WAIT_TORQUE) {
          torque_wait_start_mono_ns_ = now_ns - static_cast<int64_t>(torque_wait_elapsed_s_ * 1e9);
        }
        can_resume = true;
      }

      if (need_replan) {
        PlannedTrajectory lead_in;
        std::string err;
        bool ok = false;
        {
          std::lock_guard<std::mutex> plock(planner_mutex_);
          ok = planner_.plan_point_to_point(
            q_cur, q_next, 1.0 / control_rate_hz_, speed, lead_in, err);
        }
        if (!ok) {
          res->success = false;
          res->message = "Resume lead-in planning failed: " + err;
          return;
        }
        std::lock_guard<std::mutex> lock(state_mutex_);
        std::vector<std::array<double, 6>> merged;
        merged.reserve(lead_in.samples.size() + (replay_samples_.size() - replay_idx_));
        for (std::size_t i = 0; i + 1 < lead_in.samples.size(); ++i) {
          merged.push_back(lead_in.samples[i].q);
        }
        for (std::size_t i = replay_idx_; i < replay_samples_.size(); ++i) {
          merged.push_back(replay_samples_[i]);
        }
        replay_samples_ = std::move(merged);
        replay_idx_ = 0;
      }

      if (can_resume) {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (phase_ == RunnerPhase::IDLE && !csv_replay_mode_) {
          // Trigger next step kickoff on tick
          need_step_kickoff_ = true;
        }
        update_status_locked(RunnerState::RUNNING, phase_, "Resumed step " + std::to_string(idx_copy));
      }
      publish_status_now();
      res->success = true;
      res->message = "Resumed";
      return;
    }

    if (act == "step") {
      RunnerState st;
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        st = state_;
      }
      if (st == RunnerState::PAUSED || st == RunnerState::PAUSED_ON_FAULT) {
        const int64_t now_ns = mono_now_ns();
        std::size_t step_idx_msg = 0;
        {
          std::lock_guard<std::mutex> lock(state_mutex_);
          if (!is_joint_state_fresh_locked(now_ns)) {
            res->success = false;
            res->message = "Cannot step: /joint_states missing or stale";
            return;
          }
          if (csv_replay_mode_) {
            res->success = false;
            res->message = "Single-step is only supported in Segment Task Runner mode";
            return;
          }
          step_idx_msg = step_index_;
          step_once_mode_ = true;
          need_step_kickoff_ = true;
          update_status_locked(
            RunnerState::RUNNING, RunnerPhase::IDLE,
            "Stepping " + std::to_string(step_idx_msg));
        }
        publish_status_now();
        res->success = true;
        res->message = "Executing single step " + std::to_string(step_idx_msg);
        return;
      }
      if (!req->trajectory_dir.empty()) {
        start_play_or_step(req, res, /*step_once=*/true);
        return;
      }
      res->success = false;
      res->message = "Cannot step: provide trajectory_dir or pause an active task";
      return;
    }

    if (act == "play") {
      start_play_or_step(req, res, /*step_once=*/false);
      return;
    }

    res->success = false;
    res->message = "Unknown replay action: " + act;
  }

  void start_play_or_step(
    const std::shared_ptr<rm_task_orchestrator::srv::TrajectoryReplayControl::Request> req,
    std::shared_ptr<rm_task_orchestrator::srv::TrajectoryReplayControl::Response> res,
    bool step_once)
  {
    const int64_t now_ns = mono_now_ns();
    std::array<double, 6> q_cur{};
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (aborted_) {
        res->success = false;
        res->message = "Program ABORTED; call reset_abort or stop before playing";
        return;
      }
      if (state_ == RunnerState::RUNNING || state_ == RunnerState::RETURNING) {
        res->success = false;
        res->message = "Already executing a trajectory";
        return;
      }
      if (!is_joint_state_fresh_locked(now_ns)) {
        res->success = false;
        res->message = "Cannot play: /joint_states missing or stale";
        return;
      }
      q_cur = q_actual_;
    }

    const std::string resolved_dir = expand_user_path(req->trajectory_dir);
    const double speed = (req->speed_scale > 0.0 && std::isfinite(req->speed_scale))
                           ? std::clamp(req->speed_scale, 0.05, 1.0)
                           : 1.0;

    // Mode 1: Segment Task Runner if taught_waypoints.json exists.
    const fs::path taught_json = fs::path(resolved_dir) / "taught_waypoints.json";
    if (fs::is_regular_file(taught_json)) {
      std::vector<TaskStep> loaded_steps;
      std::string err;
      if (!load_taught_waypoints_json(taught_json, loaded_steps, err)) {
        res->success = false;
        res->message = err;
        return;
      }

      // Pre-validate all posed steps against joint limits & clearance under current tool profile.
      {
        std::lock_guard<std::mutex> plock(planner_mutex_);
        const auto & lim = planner_.limits();
        for (std::size_t i = 0; i < loaded_steps.size(); ++i) {
          if (!loaded_steps[i].has_pose) {
            continue;
          }
          std::string jerr;
          if (!planner_.check_joint_limits(loaded_steps[i].q, lim.joint_limit_margin_rad, jerr)) {
            res->success = false;
            res->message = "Step " + std::to_string(i) + " ('" + loaded_steps[i].name + "'): " + jerr;
            return;
          }
          if (lim.enable_safety_height_guard) {
            double cz = 0.0;
            Eigen::Vector3d tip;
            if (!planner_.compute_link_clearance(loaded_steps[i].q, cz, tip) ||
                cz < lim.min_safe_z_m - 1e-4)
            {
              std::ostringstream oss;
              oss << std::fixed << std::setprecision(4)
                  << "Step " << i << " ('" << loaded_steps[i].name
                  << "') violates min_safe_z_m: clearance=" << cz
                  << "m < " << lim.min_safe_z_m << "m";
              res->success = false;
              res->message = oss.str();
              return;
            }
          }
        }
      }

      // Expand real screw_hole steps into fixed-sequence micro-steps per jetson_screw_proto.md §3 & §6.4:
      // 1) Move above hole (joint_scurve)
      // 2) Send (screwdriver, feed) -> ESP32 NEXT (GPIO27 LOW, phase=WAIT_ROTATE, bit stationary)
      // 3) Straight linear descent (bit NOT spinning; spring handles axial compliance; ensure min feed delay)
      // 4) Send (screwdriver, rotate) at hole bottom -> ESP32 ROTATE (GPIO27 HIGH, phase=RUNNING)
      // 5) WAIT_TORQUE until GPIO2 latches HIGH (timeout -> safe STOP when torque==false)
      // 6) Straight linear vertical retract (keeps GPIO27 HIGH in TORQUE_LATCHED)
      // 7) Optional (screwdriver, stop) at retracted safe height if stop_after=true
      std::vector<TaskStep> expanded_steps;
      expanded_steps.reserve(loaded_steps.size() * 2);
      for (std::size_t i = 0; i < loaded_steps.size(); ++i) {
        const TaskStep & st = loaded_steps[i];
        const bool is_real_screw_hole =
          (st.skill == "screw_hole" && !st.placeholder &&
           st.tool_action != "mount_auto" && st.tool_action != "unmount");
        if (!is_real_screw_hole) {
          expanded_steps.push_back(st);
          continue;
        }
        if (!st.has_pose) {
          res->success = false;
          res->message = "Screw hole step '" + st.name + "' has no taught pose";
          return;
        }
        const double approach_mm =
          (st.approach_offset_mm > 0.0) ? std::clamp(st.approach_offset_mm, 10.0, 200.0) : 50.0;
        const double torque_timeout_s =
          std::clamp(get_tp_num(st, "torque_timeout_s", 8.0), 1.0, 60.0);
        const bool stop_after = get_tp_bool(st, "stop_after", false);

        std::array<double, 6> q_approach{};
        std::string ik_err;
        bool ik_ok = false;
        {
          std::lock_guard<std::mutex> plock(planner_mutex_);
          ik_ok = planner_.solve_vertical_offset_pose(st.q, approach_mm / 1000.0, q_approach, ik_err);
        }
        if (!ik_ok) {
          res->success = false;
          res->message = "Screw hole '" + st.name + "' approach pose IK failed: " + ik_err;
          return;
        }

        TaskStep s_above;
        s_above.step_id = st.step_id;
        s_above.name = st.name + " · 移至孔上方";
        s_above.role = "checkpoint";
        s_above.skill = "screw_hole";
        s_above.has_pose = true;
        s_above.q = q_approach;
        s_above.motion_type = "joint_scurve";
        s_above.stop_at_point = true;
        s_above.tool = "screwdriver";
        s_above.tool_action = "none";
        s_above.on_fail = st.on_fail;
        expanded_steps.push_back(s_above);

        TaskStep s_feed;
        s_feed.step_id = st.step_id;
        s_feed.name = st.name + " · 孔上方送钉";
        s_feed.role = "action";
        s_feed.skill = "screw_hole";
        s_feed.has_pose = false;
        s_feed.stop_at_point = true;
        s_feed.tool = "screwdriver";
        s_feed.tool_action = "feed";
        s_feed.on_fail = st.on_fail;
        expanded_steps.push_back(s_feed);

        TaskStep s_descend;
        s_descend.step_id = st.step_id;
        s_descend.name = st.name + " · 直线下探";
        s_descend.role = "checkpoint";
        s_descend.skill = "screw_hole";
        s_descend.has_pose = true;
        s_descend.q = st.q;
        s_descend.motion_type = "linear_scurve";
        s_descend.stop_at_point = true;
        s_descend.tool = "screwdriver";
        s_descend.tool_action = "none";
        s_descend.early_stop_on_torque = false;
        s_descend.check_screwdriver_fault_while_moving = true;
        s_descend.ensure_feed_delay = true;
        s_descend.on_fail = st.on_fail;
        expanded_steps.push_back(s_descend);

        TaskStep s_rotate;
        s_rotate.step_id = st.step_id;
        s_rotate.name = st.name + " · 孔底起转";
        s_rotate.role = "action";
        s_rotate.skill = "screw_hole";
        s_rotate.has_pose = false;
        s_rotate.stop_at_point = true;
        s_rotate.tool = "screwdriver";
        s_rotate.tool_action = "rotate";
        s_rotate.on_fail = st.on_fail;
        expanded_steps.push_back(s_rotate);

        TaskStep s_wait;
        s_wait.step_id = st.step_id;
        s_wait.name = st.name + " · 等待扭力到位";
        s_wait.role = "action";
        s_wait.skill = "screw_hole";
        s_wait.has_pose = false;
        s_wait.stop_at_point = true;
        s_wait.tool = "screwdriver";
        s_wait.tool_action = "wait_torque";
        s_wait.tool_params_num["torque_timeout_s"] = torque_timeout_s;
        s_wait.on_fail = st.on_fail;
        expanded_steps.push_back(s_wait);

        TaskStep s_retract;
        s_retract.step_id = st.step_id;
        s_retract.name = st.name + " · 垂直抬升";
        s_retract.role = "checkpoint";
        s_retract.skill = "screw_hole";
        s_retract.has_pose = true;
        s_retract.q = q_approach;
        s_retract.motion_type = "linear_scurve";
        s_retract.stop_at_point = true;
        s_retract.tool = "screwdriver";
        s_retract.tool_action = "none";
        s_retract.on_fail = st.on_fail;
        expanded_steps.push_back(s_retract);

        if (stop_after) {
          TaskStep s_stop;
          s_stop.step_id = st.step_id;
          s_stop.name = st.name + " · 安全停机";
          s_stop.role = "action";
          s_stop.skill = "screwdriver_stop";
          s_stop.has_pose = false;
          s_stop.stop_at_point = true;
          s_stop.tool = "screwdriver";
          s_stop.tool_action = "stop";
          s_stop.on_fail = st.on_fail;
          expanded_steps.push_back(s_stop);
        }
      }
      loaded_steps = std::move(expanded_steps);

      const std::size_t n_steps_loaded = loaded_steps.size();
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        steps_ = std::move(loaded_steps);
        csv_replay_mode_ = false;
        current_traj_dir_ = resolved_dir;
        speed_scale_ = speed;
        step_index_ = 0;
        batch_end_idx_ = 0;
        total_steps_ = n_steps_loaded;
        step_once_mode_ = step_once;
        active_hold_monitor_ = "none";
        hold_drop_streak_ = 0;
        dwell_elapsed_s_ = 0.0;
        dwell_total_s_ = 0.0;
        tool_call_in_flight_ = false;
        tool_future_ = {};
        mount_retry_wait_active_ = false;
        replay_samples_.clear();
        replay_idx_ = 0;
        abort_after_return_ = false;
        last_feed_done_mono_ns_ = 0;
        need_step_kickoff_ = true;

        // Do NOT overwrite explicit set_start!
        if (!has_explicit_start_q_) {
          bool found_pose = false;
          for (const auto & s : steps_) {
            if (s.has_pose) {
              start_q_ = s.q;
              found_pose = true;
              break;
            }
          }
          if (!found_pose) {
            start_q_ = q_cur;
          }
          has_start_q_ = true;
        }
        active_step_id_ = steps_[0].step_id;
        active_step_name_ = steps_[0].name;
        update_status_locked(
          RunnerState::RUNNING, RunnerPhase::IDLE,
          step_once ? "Segment runner started (single-step)" : "Segment runner started");
      }
      publish_status_now();
      std::ostringstream oss;
      oss << std::fixed << std::setprecision(2)
          << "Segment task started (" << n_steps_loaded << " steps @ " << speed << "x)";
      res->success = true;
      res->message = oss.str();
      RCLCPP_INFO(this->get_logger(), "Segment Task Runner STARTED: dir=%s, steps=%zu, speed=%.2fx",
        resolved_dir.c_str(), n_steps_loaded, speed);
      return;
    }

    // Mode 2: Fallback to planned_trajectory_data.csv (with full re-validation!).
    if (step_once) {
      res->success = false;
      res->message = "Single-step mode requires taught_waypoints.json";
      return;
    }

    PlannedTrajectory loaded;
    std::string err;
    if (!SCurveTrajectoryPlanner::load_flat_trajectory_folder(resolved_dir, loaded, err)) {
      res->success = false;
      res->message = err;
      return;
    }

    // Re-validate joint limits AND link/tool clearance on loaded CSV!
    bool valid_csv = false;
    {
      std::lock_guard<std::mutex> plock(planner_mutex_);
      valid_csv = planner_.validate_trajectory_limits(loaded, err);
    }
    if (!valid_csv) {
      res->success = false;
      res->message = "Loaded CSV failed safety validation: " + err;
      return;
    }

    std::vector<std::array<double, 6>> queue;
    double max_start_diff = 0.0;
    for (std::size_t j = 0; j < 6; ++j) {
      max_start_diff = std::max(max_start_diff, std::abs(q_cur[j] - loaded.samples[0].q[j]));
    }
    if (max_start_diff > 0.005) {
      PlannedTrajectory lead_in;
      bool ok_lead = false;
      {
        std::lock_guard<std::mutex> plock(planner_mutex_);
        ok_lead = planner_.plan_point_to_point(
          q_cur, loaded.samples[0].q, 1.0 / control_rate_hz_, speed, lead_in, err);
      }
      if (!ok_lead) {
        res->success = false;
        res->message = "Lead-in planning failed: " + err;
        return;
      }
      // Skip duplicate boundary sample at lead-in junction!
      for (std::size_t i = 0; i + 1 < lead_in.samples.size(); ++i) {
        queue.push_back(lead_in.samples[i].q);
      }
    }

    const auto scaled_main = SCurveTrajectoryPlanner::resample_for_speed_scale(
      loaded.samples, 1.0 / control_rate_hz_, speed);
    for (const auto & q : scaled_main) {
      queue.push_back(q);
    }

    const std::size_t total_ticks = queue.size();
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      steps_.clear();
      csv_replay_mode_ = true;
      current_traj_dir_ = resolved_dir;
      speed_scale_ = speed;
      step_index_ = 0;
      batch_end_idx_ = 0;
      total_steps_ = 1;
      active_step_id_ = "csv";
      active_step_name_ = "csv_replay";
      active_hold_monitor_ = "none";
      hold_drop_streak_ = 0;
      dwell_elapsed_s_ = 0.0;
      dwell_total_s_ = 0.0;
      tool_call_in_flight_ = false;
      tool_future_ = {};
      abort_after_return_ = false;
      need_step_kickoff_ = false;

      // Do NOT overwrite explicit set_start!
      if (!has_explicit_start_q_) {
        start_q_ = loaded.samples[0].q;
        has_start_q_ = true;
      }
      target_q_ = loaded.samples.back().q;
      replay_samples_ = std::move(queue);
      replay_idx_ = 0;
      update_status_locked(RunnerState::RUNNING, RunnerPhase::MOVING, "CSV replay started");
    }
    publish_status_now();

    const double total_dur_s = static_cast<double>(total_ticks) / control_rate_hz_;
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(1)
        << "Replay started (" << total_ticks << " ticks, "
        << total_dur_s << "s @ " << std::setprecision(2) << speed << "x)";
    res->success = true;
    res->message = oss.str();
    RCLCPP_INFO(
      this->get_logger(),
      "CSV Trajectory replay STARTED: dir=%s, ticks=%zu, dur=%.1fs, speed_scale=%.2fx",
      resolved_dir.c_str(), total_ticks, total_dur_s, speed);
  }

  void kickoff_next_segment()
  {
    std::size_t cursor = 0;
    std::size_t total = 0;
    bool step_once = false;
    std::array<double, 6> q_cur{};
    double speed = 1.0;
    std::vector<TaskStep> steps_snap;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      need_step_kickoff_ = false;
      if (state_ != RunnerState::RUNNING || csv_replay_mode_) {
        return;
      }
      cursor = step_index_;
      total = steps_.size();
      step_once = step_once_mode_;
      q_cur = q_actual_;
      speed = speed_scale_;
      steps_snap = steps_;
    }

    if (cursor >= total) {
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        active_hold_monitor_ = "none";
        hold_drop_streak_ = 0;
        update_status_locked(RunnerState::COMPLETED, RunnerPhase::DONE, "Task completed");
      }
      publish_status_now();
      RCLCPP_INFO(this->get_logger(), "Segment Task Runner COMPLETED cleanly");
      return;
    }

    // If current step has no pose, skip MOVING & SETTLING and go straight to TOOL_ACTION.
    if (!steps_snap[cursor].has_pose) {
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        batch_end_idx_ = cursor;
        active_step_id_ = steps_snap[cursor].step_id;
        active_step_name_ = steps_snap[cursor].name;
        dwell_elapsed_s_ = 0.0;
        dwell_total_s_ = steps_snap[cursor].dwell_s;
        update_status_locked(
          RunnerState::RUNNING, RunnerPhase::TOOL_ACTION,
          "Executing tool action on '" + steps_snap[cursor].name + "'");
      }
      publish_status_now();
      begin_tool_action(cursor);
      return;
    }

    // Batch consecutive pure-transit posed steps into one smooth S-curve.
    std::size_t batch_end = cursor;
    if (!step_once) {
      while (batch_end + 1 < total &&
             !must_stop_at_step(steps_snap[batch_end], batch_end, total) &&
             steps_snap[batch_end + 1].has_pose)
      {
        ++batch_end;
      }
    }

    std::vector<TaughtWaypoint> wps;
    double max_start_diff = 0.0;
    for (std::size_t j = 0; j < 6; ++j) {
      max_start_diff = std::max(max_start_diff, std::abs(q_cur[j] - steps_snap[cursor].q[j]));
    }
    if (batch_end == cursor && max_start_diff <= 0.005) {
      // Already at target pose -> go straight to SETTLING / TOOL_ACTION.
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        batch_end_idx_ = batch_end;
        step_index_ = batch_end;
        active_step_id_ = steps_snap[batch_end].step_id;
        active_step_name_ = steps_snap[batch_end].name;
        target_q_ = steps_snap[batch_end].q;
        settle_start_mono_ns_ = mono_now_ns();
        dwell_elapsed_s_ = 0.0;
        dwell_total_s_ = steps_snap[batch_end].dwell_s;
        update_status_locked(
          RunnerState::RUNNING, RunnerPhase::SETTLING,
          "Already at '" + steps_snap[batch_end].name + "', settling");
      }
      publish_status_now();
      RCLCPP_INFO(
        this->get_logger(),
        "Segment [%zu] '%s' already at target (max_diff=%.4f rad), settling",
        batch_end, steps_snap[batch_end].name.c_str(), max_start_diff);
      return;
    }

    // Prepend q_actual_ so segment always starts smoothly from where the arm actually is.
    TaughtWaypoint wp_start;
    wp_start.name = "actual_start";
    wp_start.role = "start";
    wp_start.motion_type = "joint_scurve";
    wp_start.stop_at_point = true;
    wp_start.q = q_cur;
    wps.push_back(wp_start);

    const std::size_t first_wp_idx = (max_start_diff <= 0.005) ? (cursor + 1) : cursor;
    for (std::size_t k = first_wp_idx; k <= batch_end; ++k) {
      TaughtWaypoint wp;
      wp.name = steps_snap[k].name;
      wp.role = (k == batch_end) ? "end" : "checkpoint";
      wp.motion_type = steps_snap[k].motion_type;
      wp.stop_at_point = (k == batch_end) ? true : steps_snap[k].stop_at_point;
      wp.q = steps_snap[k].q;
      wp.tool_action = steps_snap[k].tool_action;
      wps.push_back(wp);
    }

    PlannedTrajectory planned;
    std::string err;
    bool ok = false;
    const int64_t plan_t0_ns = mono_now_ns();
    {
      std::lock_guard<std::mutex> plock(planner_mutex_);
      ok = planner_.plan_trajectory(wps, 1.0 / control_rate_hz_, speed, planned, err);
    }
    const double plan_ms = static_cast<double>(mono_now_ns() - plan_t0_ns) * 1e-6;
    if (!ok) {
      RCLCPP_ERROR(
        this->get_logger(), "Segment planning failed (%zu..%zu): %s",
        cursor, batch_end, err.c_str());
      apply_fault_policy(
        "Segment plan failed: " + err, steps_snap[batch_end].on_fail);
      return;
    }

    std::vector<std::array<double, 6>> queue;
    queue.reserve(planned.samples.size());
    for (const auto & s : planned.samples) {
      queue.push_back(s.q);
    }
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (state_ != RunnerState::RUNNING) {
        return;
      }
      batch_end_idx_ = batch_end;
      step_index_ = batch_end;
      active_step_id_ = steps_snap[batch_end].step_id;
      active_step_name_ = steps_snap[batch_end].name;
      target_q_ = steps_snap[batch_end].q;
      replay_samples_ = std::move(queue);
      replay_idx_ = 0;
      dwell_elapsed_s_ = 0.0;
      dwell_total_s_ = steps_snap[batch_end].dwell_s;
      update_status_locked(
        RunnerState::RUNNING, RunnerPhase::MOVING,
        "Moving to '" + steps_snap[batch_end].name + "' (" +
          std::to_string(replay_samples_.size()) + " ticks)");
    }
    RCLCPP_INFO(
      this->get_logger(),
      "Segment kickoff [%zu..%zu] '%s' (%s): %zu ticks planned in %.1f ms (speed=%.2fx)",
      cursor, batch_end, steps_snap[batch_end].name.c_str(),
      steps_snap[batch_end].motion_type.c_str(), planned.samples.size(), plan_ms, speed);
    publish_status_now();
  }

  void send_safe_screwdriver_stop_async()
  {
    if (!tool_client_ || !tool_client_->service_is_ready()) {
      RCLCPP_WARN(
        this->get_logger(),
        "Cannot send safe screwdriver STOP: /tool_manager/control service not ready");
      return;
    }
    auto stop_req = std::make_shared<rm_screw_interfaces::srv::ToolControl::Request>();
    stop_req->target = "screwdriver";
    stop_req->action = "stop";
    stop_req->wait_done = true;
    tool_client_->async_send_request(stop_req);
    RCLCPP_WARN(
      this->get_logger(), "Sent safe async /tool_manager/control screwdriver.stop (torque==false)");
  }

  void begin_timeout_screwdriver_stop_and_continue(
    const std::string & step_name,
    double timeout_s)
  {
    if (!tool_client_ || !tool_client_->service_is_ready()) {
      const std::string msg =
        "Tool service /tool_manager/control not available for torque-timeout STOP on '" +
        step_name + "'";
      RCLCPP_ERROR(this->get_logger(), "%s", msg.c_str());
      apply_fault_policy(msg, "pause");
      return;
    }

    auto stop_req = std::make_shared<rm_screw_interfaces::srv::ToolControl::Request>();
    stop_req->target = "screwdriver";
    stop_req->action = "stop";
    stop_req->wait_done = true;

    auto fut_and_id = tool_client_->async_send_request(stop_req);
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (state_ != RunnerState::RUNNING) {
        return;
      }
      tool_future_ = fut_and_id.share();
      tool_request_id_ = fut_and_id.request_id;
      tool_call_in_flight_ = true;
      tool_call_start_mono_ns_ = mono_now_ns();
      tool_call_timeout_s_ = 5.0;
      dwell_elapsed_s_ = 0.0;
      dwell_total_s_ = 0.0;
      std::ostringstream oss;
      oss << std::fixed << std::setprecision(1)
          << "WARN: Torque timeout (" << timeout_s << "s) on '" << step_name
          << "' -> safe STOP, continuing remaining holes";
      update_status_locked(RunnerState::RUNNING, RunnerPhase::TOOL_ACTION, oss.str());
    }
    RCLCPP_WARN(
      this->get_logger(),
      "Screwdriver torque timeout (%.1fs) on '%s' -> sent tracked safe STOP; will retract and continue remaining steps",
      timeout_s, step_name.c_str());
    publish_status_now();
  }

  void begin_tool_action(std::size_t step_idx)
  {
    TaskStep st;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (state_ != RunnerState::RUNNING || step_idx >= steps_.size()) {
        return;
      }
      st = steps_[step_idx];
    }

    if (st.tool_action == "wait_torque") {
      const double timeout_s =
        std::clamp(get_tp_num(st, "torque_timeout_s", 8.0), 0.5, 60.0);
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        torque_wait_timeout_s_ = timeout_s;
        torque_wait_elapsed_s_ = 0.0;
        torque_wait_start_mono_ns_ = mono_now_ns();
        dwell_elapsed_s_ = 0.0;
        dwell_total_s_ = timeout_s;
        std::ostringstream oss;
        oss << std::fixed << std::setprecision(1)
            << "Waiting for screwdriver torque (timeout " << timeout_s << "s)";
        update_status_locked(RunnerState::RUNNING, RunnerPhase::WAIT_TORQUE, oss.str());
      }
      RCLCPP_INFO(
        this->get_logger(), "Entering WAIT_TORQUE on '%s' (timeout=%.1fs)",
        st.name.c_str(), timeout_s);
      publish_status_now();
      return;
    }

    std::shared_ptr<rm_screw_interfaces::srv::ToolControl::Request> req;
    double dyn_timeout_s = 12.0;
    bool skip_action = false;
    std::string skip_reason;
    std::string err;
    if (!build_tool_control_request(st, req, dyn_timeout_s, skip_action, skip_reason, err)) {
      RCLCPP_ERROR(this->get_logger(), "Tool action mapping error: %s", err.c_str());
      apply_fault_policy(err, st.on_fail);
      return;
    }

    if (skip_action) {
      if (!skip_reason.empty()) {
        RCLCPP_INFO(this->get_logger(), "%s", skip_reason.c_str());
      }
      transition_to_dwell(st);
      return;
    }

    if (!tool_client_->service_is_ready()) {
      const std::string msg = "Tool service /tool_manager/control not available for step '" + st.name + "'";
      RCLCPP_ERROR(this->get_logger(), "%s", msg.c_str());
      apply_fault_policy(msg, st.on_fail);
      return;
    }

    // Disarm active hold_monitor before executing releasing actions.
    if (is_releasing_action(st.tool_action)) {
      std::lock_guard<std::mutex> lock(state_mutex_);
      active_hold_monitor_ = "none";
      hold_drop_streak_ = 0;
    }

    auto fut_and_id = tool_client_->async_send_request(req);
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      tool_future_ = fut_and_id.share();
      tool_request_id_ = fut_and_id.request_id;
      tool_call_in_flight_ = true;
      tool_call_start_mono_ns_ = mono_now_ns();
      tool_call_timeout_s_ = dyn_timeout_s;
      update_status_locked(
        RunnerState::RUNNING, RunnerPhase::TOOL_ACTION,
        "Calling /tool_manager/control: " + req->target + "." + req->action);
    }
    publish_status_now();
  }

  void transition_to_dwell(const TaskStep & st)
  {
    const int64_t now_ns = mono_now_ns();
    double effective_dwell_s = st.dwell_s;
    bool waited_feed_settle = false;
    double since_feed_s = 0.0;
    double rem_feed_s = 0.0;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (state_ != RunnerState::RUNNING) {
        return;
      }
      // Update active hold_monitor after step tool action succeeds (or on pure dwell/transit).
      if (is_releasing_action(st.tool_action)) {
        active_hold_monitor_ = "none";
        hold_drop_streak_ = 0;
      } else if (st.hold_monitor != "none") {
        active_hold_monitor_ = st.hold_monitor;
        hold_drop_streak_ = 0;
      }
      if (st.ensure_feed_delay && last_feed_done_mono_ns_ > 0 &&
          screwdriver_min_feed_to_rotate_delay_s_ > 0.0)
      {
        since_feed_s = static_cast<double>(now_ns - last_feed_done_mono_ns_) * 1e-9;
        rem_feed_s = screwdriver_min_feed_to_rotate_delay_s_ - since_feed_s;
        if (rem_feed_s > 0.01) {
          effective_dwell_s = std::max(effective_dwell_s, rem_feed_s);
          waited_feed_settle = true;
        }
      }
      dwell_total_s_ = effective_dwell_s;
      dwell_elapsed_s_ = 0.0;
      dwell_start_mono_ns_ = now_ns;
      if (effective_dwell_s > 0.0) {
        std::ostringstream oss;
        oss << std::fixed << std::setprecision(2);
        if (waited_feed_settle) {
          oss << "Waiting remaining feed settle (" << effective_dwell_s
              << "s) before ROTATE at '" << st.name << "'";
        } else {
          oss << "Dwelling " << effective_dwell_s << "s at '" << st.name << "'";
        }
        update_status_locked(RunnerState::RUNNING, RunnerPhase::DWELL, oss.str());
      }
    }
    if (waited_feed_settle) {
      RCLCPP_INFO(
        this->get_logger(),
        "Screwdriver arrived at '%s' %.2fs after FEED; waiting remaining %.2fs before ROTATE",
        st.name.c_str(), since_feed_s, rem_feed_s);
    }
    if (effective_dwell_s > 0.0) {
      publish_status_now();
    } else {
      complete_current_step();
    }
  }

  void complete_current_step()
  {
    bool finished_all = false;
    bool paused_step = false;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (state_ != RunnerState::RUNNING) {
        return;
      }
      dwell_elapsed_s_ = 0.0;
      dwell_total_s_ = 0.0;
      step_index_ = batch_end_idx_ + 1;
      if (step_index_ >= steps_.size()) {
        active_hold_monitor_ = "none";
        hold_drop_streak_ = 0;
        update_status_locked(RunnerState::COMPLETED, RunnerPhase::DONE, "Task completed");
        finished_all = true;
      } else if (step_once_mode_) {
        step_once_mode_ = false;
        active_step_id_ = steps_[step_index_].step_id;
        active_step_name_ = steps_[step_index_].name;
        update_status_locked(
          RunnerState::PAUSED, RunnerPhase::IDLE,
          "Single-step complete; paused at step " + std::to_string(step_index_));
        paused_step = true;
      } else {
        need_step_kickoff_ = true;
      }
    }
    if (finished_all) {
      publish_status_now();
      RCLCPP_INFO(this->get_logger(), "Segment Task Runner COMPLETED cleanly");
    } else if (paused_step) {
      publish_status_now();
    }
  }

  void on_replay_tick()
  {
    const int64_t now_ns = mono_now_ns();

    bool do_kickoff = false;
    bool should_pub_movej = false;
    std::array<double, 6> q_cmd{};
    bool do_begin_tool = false;
    std::size_t tool_step_idx = 0;
    bool do_complete_step = false;
    bool do_transition_dwell = false;
    TaskStep dwell_step_copy;
    bool do_fault = false;
    bool do_safe_screwdriver_stop = false;
    bool do_timeout_stop_continue = false;
    std::string timeout_step_name;
    double timeout_limit_s = 0.0;
    std::string fault_reason;
    std::string fault_policy = "pause";
    bool finished_csv = false;
    bool finished_return = false;
    bool was_abort_return = false;
    bool should_pub_status = false;

    {
      std::lock_guard<std::mutex> lock(state_mutex_);

      if (state_ == RunnerState::RUNNING && need_step_kickoff_) {
        do_kickoff = true;
      } else if (state_ == RunnerState::RUNNING || state_ == RunnerState::RETURNING) {
        // Freshness check whenever moving
        if (phase_ == RunnerPhase::MOVING && !is_joint_state_fresh_locked(now_ns)) {
          do_fault = true;
          const double age_ms = has_joint_state_
            ? (static_cast<double>(now_ns - last_joint_state_mono_ns_) * 1e-6)
            : -1.0;
          std::ostringstream oss;
          oss << std::fixed << std::setprecision(0)
              << "/joint_states stale during motion (age=" << age_ms
              << "ms > limit=" << joint_state_timeout_ms_ << "ms)";
          fault_reason = oss.str();
          fault_policy = "pause";
          if (!csv_replay_mode_ && batch_end_idx_ < steps_.size()) {
            fault_policy = steps_[batch_end_idx_].on_fail;
          }
        } else if (phase_ == RunnerPhase::MOVING) {
          bool early_torque_stop = false;
          if (state_ == RunnerState::RUNNING && !csv_replay_mode_ && batch_end_idx_ < steps_.size()) {
            const auto & cur_st = steps_[batch_end_idx_];
            if (cur_st.check_screwdriver_fault_while_moving && has_tool_state_) {
              if (!last_tool_state_.screwdriver_link_ok ||
                  last_tool_state_.screwdriver_phase == "OFFLINE" ||
                  last_tool_state_.screwdriver_phase == "FAULT")
              {
                do_fault = true;
                fault_reason =
                  "Screwdriver fault/offline during descent (phase=" +
                  last_tool_state_.screwdriver_phase + ")";
                fault_policy = cur_st.on_fail;
              }
            }
            if (!do_fault && cur_st.early_stop_on_torque && has_tool_state_ &&
                last_tool_state_mono_ns_ >= torque_arm_mono_ns_ &&
                last_tool_state_.screwdriver_torque)
            {
              early_torque_stop = true;
              replay_idx_ = replay_samples_.size();
              target_q_ = q_actual_;
              settle_start_mono_ns_ = now_ns;
              update_status_locked(
                RunnerState::RUNNING, RunnerPhase::SETTLING,
                "Torque reached during descent, stopping smoothly to retract");
            }
          }
          if (!do_fault && !early_torque_stop && replay_idx_ < replay_samples_.size()) {
            q_cmd = replay_samples_[replay_idx_];
            // Following-error watchdog
            double max_fe = 0.0;
            for (std::size_t j = 0; j < 6; ++j) {
              max_fe = std::max(max_fe, std::abs(q_cmd[j] - q_actual_[j]));
            }
            if (max_fe > max_following_error_rad_) {
              do_fault = true;
              std::ostringstream oss;
              oss << std::fixed << std::setprecision(3)
                  << "Following-error watchdog tripped: " << max_fe
                  << " rad > " << max_following_error_rad_ << " rad";
              fault_reason = oss.str();
              fault_policy = "pause";
              if (state_ == RunnerState::RUNNING && !csv_replay_mode_ && batch_end_idx_ < steps_.size()) {
                fault_policy = steps_[batch_end_idx_].on_fail;
              }
            } else {
              ++replay_idx_;
              should_pub_movej = true;
            }
          }
          if (!do_fault && !early_torque_stop && replay_idx_ >= replay_samples_.size()) {
            if (state_ == RunnerState::RETURNING) {
              finished_return = true;
              was_abort_return = abort_after_return_;
              abort_after_return_ = false;
              active_hold_monitor_ = "none";
              hold_drop_streak_ = 0;
              update_status_locked(
                was_abort_return ? RunnerState::ERROR : RunnerState::IDLE,
                was_abort_return ? RunnerPhase::ABORT : RunnerPhase::DONE,
                was_abort_return ? "Returned to start after abort" : "Returned to start");
            } else if (csv_replay_mode_) {
              finished_csv = true;
              active_hold_monitor_ = "none";
              hold_drop_streak_ = 0;
              update_status_locked(RunnerState::COMPLETED, RunnerPhase::DONE, "CSV replay finished");
            } else {
              settle_start_mono_ns_ = now_ns;
              update_status_locked(
                RunnerState::RUNNING, RunnerPhase::SETTLING,
                "Settling at '" + active_step_name_ + "'");
            }
          }
        } else if (phase_ == RunnerPhase::SETTLING) {
          double max_err = 0.0;
          for (std::size_t j = 0; j < 6; ++j) {
            max_err = std::max(max_err, std::abs(target_q_[j] - q_actual_[j]));
          }
          const double elapsed_s = static_cast<double>(now_ns - settle_start_mono_ns_) * 1e-9;
          if (max_err < 0.015 || elapsed_s >= 0.6) {
            if (max_err >= 0.015) {
              RCLCPP_WARN(
                this->get_logger(),
                "Settle timeout (%.2fs) at '%s' with residual error %.4f rad",
                elapsed_s, active_step_name_.c_str(), max_err);
            }
            if (batch_end_idx_ < steps_.size()) {
              do_begin_tool = true;
              tool_step_idx = batch_end_idx_;
            } else {
              do_complete_step = true;
            }
          }
        } else if (phase_ == RunnerPhase::TOOL_ACTION) {
          if (tool_call_in_flight_) {
            const double elapsed_s = static_cast<double>(now_ns - tool_call_start_mono_ns_) * 1e-9;
            if (tool_future_.valid() &&
                tool_future_.wait_for(std::chrono::seconds(0)) == std::future_status::ready)
            {
              const auto resp = tool_future_.get();
              tool_call_in_flight_ = false;
              tool_future_ = {};
              const TaskStep st_copy = (batch_end_idx_ < steps_.size()) ? steps_[batch_end_idx_] : TaskStep{};
              if (resp && resp->success) {
                if (st_copy.tool == "screwdriver" && st_copy.tool_action == "feed") {
                  last_feed_done_mono_ns_ = now_ns;
                  last_tool_state_ = resp->state;
                  has_tool_state_ = true;
                  last_tool_state_mono_ns_ = now_ns;
                  RCLCPP_INFO(
                    this->get_logger(),
                    "Screwdriver FEED completed on '%s' (phase=%s, bit stationary; descending next)",
                    st_copy.name.c_str(), resp->state.screwdriver_phase.c_str());
                } else if (st_copy.tool == "screwdriver" &&
                           (st_copy.tool_action == "rotate" || st_copy.tool_action == "next"))
                {
                  torque_arm_mono_ns_ = now_ns;
                  const double since_feed_s =
                    (last_feed_done_mono_ns_ > 0)
                      ? (static_cast<double>(now_ns - last_feed_done_mono_ns_) * 1e-9)
                      : -1.0;
                  last_tool_state_ = resp->state;
                  has_tool_state_ = true;
                  last_tool_state_mono_ns_ = now_ns;
                  RCLCPP_INFO(
                    this->get_logger(),
                    "Screwdriver %s started on '%s' (phase=%s, since_feed=%.2fs)",
                    st_copy.tool_action == "rotate" ? "ROTATE" : "NEXT+ROTATE",
                    st_copy.name.c_str(), resp->state.screwdriver_phase.c_str(), since_feed_s);
                } else if (st_copy.tool == "screwdriver" && st_copy.tool_action == "wait_torque") {
                  last_tool_state_ = resp->state;
                  has_tool_state_ = true;
                  last_tool_state_mono_ns_ = now_ns;
                  RCLCPP_WARN(
                    this->get_logger(),
                    "Screwdriver timeout STOP confirmed on '%s' (phase=%s); retracting and continuing remaining task",
                    st_copy.name.c_str(), resp->state.screwdriver_phase.c_str());
                }
                RCLCPP_INFO(
                  this->get_logger(), "Tool action succeeded on '%s': %s",
                  st_copy.name.c_str(), resp->message.c_str());
                do_transition_dwell = true;
                dwell_step_copy = st_copy;
              } else {
                const bool is_mount_step =
                  (st_copy.tool_action == "mount_auto" || st_copy.tool_action == "mount" ||
                   (st_copy.skill == "tool_change" && st_copy.tool_action != "unmount"));
                if (is_mount_step && resp &&
                    resp->message.find("retrying in ") != std::string::npos)
                {
                  const std::string def_prof =
                    (!st_copy.tool.empty() && st_copy.tool != "any") ? st_copy.tool : "auto";
                  mount_retry_wait_active_ = true;
                  mount_retry_start_mono_ns_ = now_ns;
                  mount_retry_deadline_mono_ns_ = now_ns + static_cast<int64_t>(12.0 * 1e9);
                  mount_retry_expected_tool_ = get_tp_str(st_copy, "tool_profile", def_prof);
                  mount_retry_initial_msg_ = resp->message;
                  dwell_elapsed_s_ = 0.0;
                  dwell_total_s_ = 12.0;
                  update_status_locked(
                    RunnerState::RUNNING, RunnerPhase::TOOL_ACTION,
                    "Waiting for 2nd tool mount scan (5s retry) on '" + st_copy.name + "'");
                  RCLCPP_INFO(
                    this->get_logger(),
                    "Mount 1st scan failed on '%s' (expected='%s'); waiting for tool_manager 2nd scan",
                    st_copy.name.c_str(), mount_retry_expected_tool_.c_str());
                } else {
                  do_fault = true;
                  fault_reason = "Tool action failed on '" + st_copy.name + "': " +
                                 (resp ? resp->message : "null response");
                  fault_policy = st_copy.on_fail;
                }
              }
            } else if (elapsed_s >= tool_call_timeout_s_) {
              const int64_t timed_out_id = tool_request_id_;
              tool_call_in_flight_ = false;
              tool_future_ = {};
              tool_client_->remove_pending_request(timed_out_id);
              const TaskStep st_copy = (batch_end_idx_ < steps_.size()) ? steps_[batch_end_idx_] : TaskStep{};
              do_fault = true;
              fault_reason = "Tool action timeout (" + std::to_string(tool_call_timeout_s_) +
                             "s) on '" + st_copy.name + "'";
              fault_policy = st_copy.on_fail;
            }
          } else if (mount_retry_wait_active_) {
            const TaskStep st_copy = (batch_end_idx_ < steps_.size()) ? steps_[batch_end_idx_] : TaskStep{};
            const double waited_s = static_cast<double>(now_ns - mount_retry_start_mono_ns_) * 1e-9;
            dwell_elapsed_s_ = waited_s;
            dwell_total_s_ = 12.0;
            const bool fresh_state =
              has_tool_state_ && last_tool_state_mono_ns_ >= mount_retry_start_mono_ns_;
            const std::string & active_id = last_tool_state_.active_tool_id;
            const bool any_tool =
              mount_retry_expected_tool_.empty() ||
              mount_retry_expected_tool_ == "auto" ||
              mount_retry_expected_tool_ == "any";
            const bool matched =
              !active_id.empty() && active_id != "empty_quicklink" && active_id != "unknown" &&
              (any_tool || active_id == mount_retry_expected_tool_);
            if (fresh_state && last_tool_state_.state_valid &&
                last_tool_state_.quicklink_locked && last_tool_state_.quicklink_power_on &&
                matched)
            {
              mount_retry_wait_active_ = false;
              dwell_elapsed_s_ = 0.0;
              dwell_total_s_ = 0.0;
              RCLCPP_INFO(
                this->get_logger(),
                "Tool mount 2nd scan succeeded on '%s': active_tool_id=%s after %.2fs",
                st_copy.name.c_str(), active_id.c_str(), waited_s);
              do_transition_dwell = true;
              dwell_step_copy = st_copy;
            } else if (waited_s >= 2.0 && fresh_state && last_tool_state_.state_valid &&
                       !last_tool_state_.quicklink_power_on)
            {
              mount_retry_wait_active_ = false;
              dwell_elapsed_s_ = 0.0;
              dwell_total_s_ = 0.0;
              do_fault = true;
              fault_reason = "Tool mount 2nd scan failed (power OFF) on '" + st_copy.name + "': " +
                             mount_retry_initial_msg_;
              fault_policy = st_copy.on_fail;
            } else if (now_ns >= mount_retry_deadline_mono_ns_) {
              mount_retry_wait_active_ = false;
              dwell_elapsed_s_ = 0.0;
              dwell_total_s_ = 0.0;
              do_fault = true;
              fault_reason = "Tool mount 2nd scan timeout (12s) on '" + st_copy.name + "': " +
                             mount_retry_initial_msg_;
              fault_policy = st_copy.on_fail;
            }
          }
        } else if (phase_ == RunnerPhase::WAIT_TORQUE) {
          torque_wait_elapsed_s_ = static_cast<double>(now_ns - torque_wait_start_mono_ns_) * 1e-9;
          dwell_elapsed_s_ = torque_wait_elapsed_s_;
          dwell_total_s_ = torque_wait_timeout_s_;
          const TaskStep st_copy = (batch_end_idx_ < steps_.size()) ? steps_[batch_end_idx_] : TaskStep{};
          const double age_s = has_tool_state_
                                 ? (static_cast<double>(now_ns - last_tool_state_mono_ns_) * 1e-9)
                                 : 999.0;
          if (age_s > 2.5) {
            do_fault = true;
            fault_reason = "Tool state telemetry stale during screwdriver torque wait";
            fault_policy = st_copy.on_fail;
          } else if (!last_tool_state_.screwdriver_link_ok ||
                     last_tool_state_.screwdriver_phase == "OFFLINE" ||
                     last_tool_state_.screwdriver_phase == "FAULT")
          {
            do_fault = true;
            fault_reason =
              "Screwdriver fault/offline while waiting torque (phase=" +
              last_tool_state_.screwdriver_phase + ")";
            fault_policy = st_copy.on_fail;
          } else if (last_tool_state_mono_ns_ >= torque_arm_mono_ns_ &&
                     last_tool_state_.screwdriver_torque)
          {
            RCLCPP_INFO(
              this->get_logger(),
              "Screwdriver torque reached on '%s' after %.2fs; retracting with GPIO27 HIGH",
              st_copy.name.c_str(), torque_wait_elapsed_s_);
            dwell_elapsed_s_ = 0.0;
            dwell_total_s_ = 0.0;
            do_complete_step = true;
          } else if (torque_wait_elapsed_s_ >= torque_wait_timeout_s_) {
            do_timeout_stop_continue = true;
            timeout_step_name = st_copy.name;
            timeout_limit_s = torque_wait_timeout_s_;
            dwell_elapsed_s_ = 0.0;
            dwell_total_s_ = 0.0;
            phase_ = RunnerPhase::TOOL_ACTION;
          }
        } else if (phase_ == RunnerPhase::DWELL) {
          dwell_elapsed_s_ = static_cast<double>(now_ns - dwell_start_mono_ns_) * 1e-9;
          if (dwell_elapsed_s_ >= dwell_total_s_) {
            dwell_elapsed_s_ = dwell_total_s_;
            do_complete_step = true;
          }
        }
      }

      // Publish status immediately on change, or at ~5 Hz (every 200 ms) while active.
      const bool active = (state_ == RunnerState::RUNNING || state_ == RunnerState::RETURNING);
      const double since_pub_ms = static_cast<double>(now_ns - last_status_pub_ns_) * 1e-6;
      if (status_dirty_ || (active && since_pub_ms >= 200.0)) {
        should_pub_status = true;
        status_dirty_ = false;
      }
    }

    if (should_pub_movej) {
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

    if (should_pub_status) {
      publish_status_now();
    }

    if (do_fault) {
      RCLCPP_ERROR(this->get_logger(), "REPLAY FAULT: %s (policy=%s)",
        fault_reason.c_str(), fault_policy.c_str());
      apply_fault_policy(fault_reason, fault_policy, do_safe_screwdriver_stop);
      return;
    }
    if (do_safe_screwdriver_stop) {
      send_safe_screwdriver_stop_async();
    }
    if (do_timeout_stop_continue) {
      begin_timeout_screwdriver_stop_and_continue(timeout_step_name, timeout_limit_s);
      return;
    }

    if (do_kickoff) {
      kickoff_next_segment();
      return;
    }
    if (do_begin_tool) {
      begin_tool_action(tool_step_idx);
      return;
    }
    if (do_transition_dwell) {
      transition_to_dwell(dwell_step_copy);
      return;
    }
    if (do_complete_step) {
      complete_current_step();
      return;
    }
    if (finished_csv) {
      RCLCPP_INFO(this->get_logger(), "CSV trajectory replay FINISHED cleanly");
      return;
    }
    if (finished_return) {
      if (was_abort_return) {
        RCLCPP_ERROR(
          this->get_logger(),
          "Returned to start after abort; program ABORTED%s",
          exit_on_empty_grasp_abort_ ? " (shutting down)" : "");
        if (exit_on_empty_grasp_abort_) {
          rclcpp::shutdown();
        }
      } else {
        RCLCPP_INFO(this->get_logger(), "Manual return_start FINISHED cleanly");
      }
    }
  }

  std::string output_root_dir_;
  double control_rate_hz_{50.0};
  bool canfd_follow_{false};

  std::mutex planner_mutex_;
  SCurveTrajectoryPlanner planner_;

  std::mutex state_mutex_;
  std::array<double, 6> q_actual_{};
  bool has_joint_state_{false};
  int64_t last_joint_state_mono_ns_{0};
  geometry_msgs::msg::Pose pose_actual_;
  bool has_arm_pose_{false};

  bool recording_active_{false};
  std::string rec_session_name_;
  std::vector<TaughtWaypoint> rec_waypoints_;

  // Segment Task Runner state
  RunnerState state_{RunnerState::IDLE};
  RunnerPhase phase_{RunnerPhase::IDLE};
  std::string current_traj_dir_;
  std::string active_step_id_;
  std::string active_step_name_;
  std::size_t step_index_{0};
  std::size_t batch_end_idx_{0};
  std::size_t total_steps_{0};
  std::string status_message_{"Idle"};
  bool status_dirty_{false};
  int64_t last_status_pub_ns_{0};

  bool csv_replay_mode_{false};
  bool step_once_mode_{false};
  bool need_step_kickoff_{false};
  double speed_scale_{1.0};
  std::vector<TaskStep> steps_;

  std::string active_hold_monitor_{"none"};
  int hold_drop_streak_{0};
  int64_t settle_start_mono_ns_{0};
  int64_t dwell_start_mono_ns_{0};
  double dwell_elapsed_s_{0.0};
  double dwell_total_s_{0.0};
  std::array<double, 6> target_q_{};

  bool tool_call_in_flight_{false};
  int64_t tool_request_id_{0};
  std::shared_future<rm_screw_interfaces::srv::ToolControl::Response::SharedPtr> tool_future_;
  int64_t tool_call_start_mono_ns_{0};
  double tool_call_timeout_s_{12.0};
  bool mount_retry_wait_active_{false};
  int64_t mount_retry_start_mono_ns_{0};
  int64_t mount_retry_deadline_mono_ns_{0};
  std::string mount_retry_expected_tool_;
  std::string mount_retry_initial_msg_;

  rm_screw_interfaces::msg::ToolSystemState last_tool_state_{};
  bool has_tool_state_{false};
  int64_t last_tool_state_mono_ns_{0};
  int64_t last_feed_done_mono_ns_{0};
  double screwdriver_min_feed_to_rotate_delay_s_{1.0};
  int64_t torque_arm_mono_ns_{0};
  int64_t torque_wait_start_mono_ns_{0};
  double torque_wait_elapsed_s_{0.0};
  double torque_wait_timeout_s_{8.0};

  bool abort_after_return_{false};
  bool aborted_{false};
  bool has_start_q_{false};
  bool has_explicit_start_q_{false};
  std::array<double, 6> start_q_{};
  bool monitor_gripper_grasp_{false};
  int empty_grasp_debounce_count_{3};
  double return_to_start_speed_scale_{0.35};
  bool exit_on_empty_grasp_abort_{false};
  double max_following_error_rad_{0.35};
  double joint_state_timeout_ms_{500.0};

  std::vector<std::array<double, 6>> replay_samples_;
  std::size_t replay_idx_{0};

  rclcpp::CallbackGroup::SharedPtr tool_cb_group_;
  rclcpp::CallbackGroup::SharedPtr telemetry_cb_group_;
  rclcpp::CallbackGroup::SharedPtr service_cb_group_;
  rclcpp::CallbackGroup::SharedPtr timer_cb_group_;
  rclcpp::Client<rm_screw_interfaces::srv::ToolControl>::SharedPtr tool_client_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_joint_states_;
  rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr sub_arm_pose_;
  rclcpp::Subscription<rm_screw_interfaces::msg::ToolSystemState>::SharedPtr sub_tool_state_;
  rclcpp::Publisher<rm_ros_interfaces::msg::Jointpos>::SharedPtr pub_movej_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr pub_stop_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_status_;
  rclcpp::Service<rm_task_orchestrator::srv::TrajectoryRecordControl>::SharedPtr record_srv_;
  rclcpp::Service<rm_task_orchestrator::srv::TrajectoryReplayControl>::SharedPtr replay_srv_;
  rclcpp::TimerBase::SharedPtr replay_timer_;
};

}  // namespace rm_task_orchestrator

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rm_task_orchestrator::TrajectoryRecorderReplayerNode>();
  rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 4);
  exec.add_node(node);
  exec.spin();
  rclcpp::shutdown();
  return 0;
}
