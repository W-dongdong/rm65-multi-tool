#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "rm_task_orchestrator/scurve_trajectory_planner.hpp"

namespace fs = std::filesystem;

namespace
{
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
          oss << "\\u" << std::hex << std::setw(4) << std::setfill('0') << static_cast<int>(c);
        } else {
          oss << static_cast<char>(c);
        }
    }
  }
  return oss.str();
}

void print_error_json(const std::string & msg)
{
  std::cout << "{\"ok\":false,\"message\":\"" << json_escape(msg) << "\"}\n";
}

bool parse_tcp_offset_arg(const std::string & s, Eigen::Vector3d & out)
{
  std::stringstream ss(s);
  std::string tok;
  std::vector<double> vals;
  while (std::getline(ss, tok, ',')) {
    try {
      std::size_t idx = 0;
      const double v = std::stod(tok, &idx);
      if (idx == 0 || !std::isfinite(v)) {
        return false;
      }
      vals.push_back(v);
    } catch (const std::exception &) {
      return false;
    }
  }
  if (vals.size() != 3) {
    return false;
  }
  out = Eigen::Vector3d(vals[0], vals[1], vals[2]);
  return true;
}

bool read_q6_node(const YAML::Node & node, std::array<double, 6> & q_out)
{
  YAML::Node arr;
  if (node["joints_rad"] && node["joints_rad"].IsSequence()) {
    arr = node["joints_rad"];
  } else if (node["q"] && node["q"].IsSequence()) {
    arr = node["q"];
  } else if (node["joint_positions_rad"] && node["joint_positions_rad"].IsSequence()) {
    arr = node["joint_positions_rad"];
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

bool parse_waypoint(
  const YAML::Node & n,
  const std::string & default_name,
  const std::string & default_role,
  rm_task_orchestrator::TaughtWaypoint & wp)
{
  if (!n || !n.IsMap()) {
    return false;
  }
  if (!read_q6_node(n, wp.q)) {
    return false;
  }
  wp.name = (n["name"] && n["name"].IsScalar()) ? n["name"].as<std::string>() : default_name;
  wp.role = (n["role"] && n["role"].IsScalar()) ? n["role"].as<std::string>() : default_role;
  wp.motion_type =
    (n["motion_type"] && n["motion_type"].IsScalar())
      ? n["motion_type"].as<std::string>()
      : "joint_scurve";
  if (wp.motion_type != "joint_scurve" && wp.motion_type != "linear_scurve") {
    wp.motion_type = "joint_scurve";
  }
  wp.stop_at_point =
    (n["stop_at_point"] && n["stop_at_point"].IsScalar())
      ? n["stop_at_point"].as<bool>()
      : (wp.role == "start" || wp.role == "end");
  wp.tool_action =
    (n["tool_action"] && n["tool_action"].IsScalar())
      ? n["tool_action"].as<std::string>()
      : "none";
  return true;
}

void apply_yaml_limits(
  const std::string & cfg_path,
  rm_task_orchestrator::PlannerLimits & limits,
  double & control_rate_hz)
{
  if (cfg_path.empty() || !fs::is_regular_file(cfg_path)) {
    return;
  }
  const YAML::Node root = YAML::LoadFile(cfg_path);
  const YAML::Node p = root["trajectory_recorder_replayer_node"]["ros__parameters"];
  if (!p || !p.IsMap()) {
    return;
  }
  if (p["control_rate_hz"]) {
    const double hz = p["control_rate_hz"].as<double>();
    if (std::isfinite(hz) && hz >= 10.0 && hz <= 200.0) {
      control_rate_hz = hz;
    }
  }
  auto load_arr6 = [&](const char * key, std::array<double, 6> & dst) {
    if (p[key] && p[key].IsSequence() && p[key].size() == 6) {
      for (std::size_t i = 0; i < 6; ++i) {
        const double v = p[key][i].as<double>();
        if (std::isfinite(v) && v > 0.0) {
          dst[i] = v;
        }
      }
    }
  };
  load_arr6("max_joint_vel_rad_s", limits.max_joint_vel);
  load_arr6("max_joint_acc_rad_s2", limits.max_joint_acc);
  load_arr6("max_joint_jerk_rad_s3", limits.max_joint_jerk);

  auto load_pos_double = [&](const char * key, double & dst) {
    if (p[key] && p[key].IsScalar()) {
      const double v = p[key].as<double>();
      if (std::isfinite(v) && v > 0.0) {
        dst = v;
      }
    }
  };
  load_pos_double("max_linear_vel_m_s", limits.max_linear_vel_m_s);
  load_pos_double("max_linear_acc_m_s2", limits.max_linear_acc_m_s2);
  load_pos_double("max_linear_jerk_m_s3", limits.max_linear_jerk_m_s3);

  if (p["tool_profile"] && p["tool_profile"].IsScalar()) {
    limits.tool_profile = p["tool_profile"].as<std::string>();
  }
  if (p["tcp_offset_xyz"] && p["tcp_offset_xyz"].IsSequence() && p["tcp_offset_xyz"].size() == 3) {
    const double x = p["tcp_offset_xyz"][0].as<double>();
    const double y = p["tcp_offset_xyz"][1].as<double>();
    const double z = p["tcp_offset_xyz"][2].as<double>();
    if (std::isfinite(x) && std::isfinite(y) && std::isfinite(z)) {
      limits.tcp_offset_xyz = Eigen::Vector3d(x, y, z);
    }
  }
  if (p["enable_safety_height_guard"] && p["enable_safety_height_guard"].IsScalar()) {
    limits.enable_safety_height_guard = p["enable_safety_height_guard"].as<bool>();
  }
  if (p["enable_auto_arch_replan"] && p["enable_auto_arch_replan"].IsScalar()) {
    limits.enable_auto_arch_replan = p["enable_auto_arch_replan"].as<bool>();
  }
  if (p["min_safe_z_m"] && p["min_safe_z_m"].IsScalar()) {
    const double v = p["min_safe_z_m"].as<double>();
    if (std::isfinite(v) && v >= -0.2 && v <= 1.0) {
      limits.min_safe_z_m = v;
    }
  }
  if (p["safe_arch_z_m"] && p["safe_arch_z_m"].IsScalar()) {
    const double v = p["safe_arch_z_m"].as<double>();
    if (std::isfinite(v) && v >= -0.2 && v <= 1.2) {
      limits.safe_arch_z_m = v;
    }
  }
  if (limits.safe_arch_z_m < limits.min_safe_z_m) {
    limits.safe_arch_z_m = limits.min_safe_z_m;
  }
}
}  // namespace

int main(int argc, char ** argv)
{
  try {
    std::vector<std::string> positional;
    bool has_cli_tool_profile = false;
    std::string cli_tool_profile;
    bool has_cli_tcp_offset = false;
    Eigen::Vector3d cli_tcp_offset = Eigen::Vector3d::Zero();

    for (int i = 1; i < argc; ++i) {
      const std::string arg = argv[i];
      if (arg == "--tool-profile") {
        if (i + 1 >= argc) {
          print_error_json("Missing value for --tool-profile");
          return 1;
        }
        has_cli_tool_profile = true;
        cli_tool_profile = argv[++i];
      } else if (arg == "--tcp-offset") {
        if (i + 1 >= argc) {
          print_error_json("Missing value for --tcp-offset");
          return 1;
        }
        if (!parse_tcp_offset_arg(argv[++i], cli_tcp_offset)) {
          print_error_json("Invalid --tcp-offset format; expected x,y,z finite floats");
          return 1;
        }
        has_cli_tcp_offset = true;
      } else {
        positional.push_back(arg);
      }
    }

    if (positional.size() < 4 || positional.size() > 5) {
      print_error_json(
        "Usage: plan_waypoints_cli <input_json_or_yaml> <out_dir> <session_name> <urdf_path> [config_yaml_path] "
        "[--tool-profile <name>] [--tcp-offset <x,y,z>]");
      return 1;
    }

    const std::string input_path = positional[0];
    const std::string out_dir = positional[1];
    const std::string session_name = positional[2];
    const std::string urdf_path = positional[3];
    const std::string cfg_path = (positional.size() == 5) ? positional[4] : "";

    rm_task_orchestrator::PlannerLimits limits;
    double control_rate_hz = 50.0;
    apply_yaml_limits(cfg_path, limits, control_rate_hz);

    if (has_cli_tool_profile) {
      limits.tool_profile = cli_tool_profile;
      // When CLI overrides tool_profile without explicit --tcp-offset, use the profile default.
      if (!has_cli_tcp_offset) {
        limits.tcp_offset_xyz =
          rm_task_orchestrator::SCurveTrajectoryPlanner::default_tcp_offset_for_profile(
            limits.tool_profile);
      }
    }
    if (has_cli_tcp_offset) {
      limits.tcp_offset_xyz = cli_tcp_offset;
    }
    if (!limits.tool_profile.empty() && limits.tool_profile != "none" &&
        limits.tcp_offset_xyz.norm() < 1e-9)
    {
      limits.tcp_offset_xyz =
        rm_task_orchestrator::SCurveTrajectoryPlanner::default_tcp_offset_for_profile(
          limits.tool_profile);
    }

    const double dt_s = 1.0 / control_rate_hz;

    rm_task_orchestrator::SCurveTrajectoryPlanner planner(limits);
    std::string err;
    if (!planner.load_urdf_file(urdf_path, err)) {
      print_error_json("URDF load failed: " + err);
      return 1;
    }

    const YAML::Node doc = YAML::LoadFile(input_path);
    std::vector<rm_task_orchestrator::TaughtWaypoint> waypoints;

    if (doc["steps"] && doc["steps"].IsSequence()) {
      std::size_t idx = 0;
      for (const auto & item : doc["steps"]) {
        ++idx;
        if (!item || !item.IsMap()) {
          continue;
        }
        const bool has_pose =
          (item["has_pose"] && item["has_pose"].IsScalar())
            ? item["has_pose"].as<bool>()
            : true;
        if (!has_pose) {
          continue;
        }
        rm_task_orchestrator::TaughtWaypoint wp;
        if (!parse_waypoint(item, "STEP" + std::to_string(idx), "checkpoint", wp)) {
          print_error_json("Invalid posed step entry at index " + std::to_string(idx - 1));
          return 1;
        }
        const std::string skill =
          (item["skill"] && item["skill"].IsScalar()) ? item["skill"].as<std::string>() : "";
        const std::string kind =
          (item["kind"] && item["kind"].IsScalar()) ? item["kind"].as<std::string>() : "";
        const bool is_placeholder =
          (item["placeholder"] && item["placeholder"].IsScalar()) && item["placeholder"].as<bool>();
        if ((skill == "screw_hole" || kind == "screw_hole") && !is_placeholder) {
          double approach_mm = 50.0;
          if (item["approach_offset_mm"] && item["approach_offset_mm"].IsScalar()) {
            const double v = item["approach_offset_mm"].as<double>();
            if (std::isfinite(v) && v > 0.0) {
              approach_mm = v;
            }
          } else if (item["tool_params"] && item["tool_params"].IsMap() &&
                     item["tool_params"]["approach_offset_mm"] &&
                     item["tool_params"]["approach_offset_mm"].IsScalar())
          {
            const double v = item["tool_params"]["approach_offset_mm"].as<double>();
            if (std::isfinite(v) && v > 0.0) {
              approach_mm = v;
            }
          }
          approach_mm = std::clamp(approach_mm, 10.0, 200.0);
          std::array<double, 6> q_approach{};
          if (!planner.solve_vertical_offset_pose(wp.q, approach_mm / 1000.0, q_approach, err)) {
            print_error_json(
              "Screw hole '" + wp.name + "' approach pose IK failed: " + err);
            return 1;
          }
          rm_task_orchestrator::TaughtWaypoint wp_above;
          wp_above.name = wp.name + "_上方";
          wp_above.role = "checkpoint";
          wp_above.motion_type = "joint_scurve";
          wp_above.stop_at_point = true;
          wp_above.q = q_approach;
          wp_above.tool_action = "feed";
          waypoints.push_back(wp_above);

          rm_task_orchestrator::TaughtWaypoint wp_hole;
          wp_hole.name = wp.name + "_下探";
          wp_hole.role = "checkpoint";
          wp_hole.motion_type = "linear_scurve";
          wp_hole.stop_at_point = true;
          wp_hole.q = wp.q;
          wp_hole.tool_action = "rotate";
          waypoints.push_back(wp_hole);

          rm_task_orchestrator::TaughtWaypoint wp_retract;
          wp_retract.name = wp.name + "_抬升";
          wp_retract.role = "checkpoint";
          wp_retract.motion_type = "linear_scurve";
          wp_retract.stop_at_point = true;
          wp_retract.q = q_approach;
          wp_retract.tool_action = "none";
          waypoints.push_back(wp_retract);
        } else {
          waypoints.push_back(wp);
        }
      }
    } else if (doc["checkpoints"] && doc["checkpoints"].IsSequence()) {
      std::size_t idx = 0;
      for (const auto & item : doc["checkpoints"]) {
        rm_task_orchestrator::TaughtWaypoint wp;
        ++idx;
        if (!parse_waypoint(item, "CP" + std::to_string(idx), "checkpoint", wp)) {
          print_error_json("Invalid checkpoint entry at index " + std::to_string(idx - 1));
          return 1;
        }
        waypoints.push_back(wp);
      }
      if (doc["endpoint"] && doc["endpoint"].IsMap()) {
        rm_task_orchestrator::TaughtWaypoint ep;
        if (!parse_waypoint(doc["endpoint"], "终点", "end", ep)) {
          print_error_json("Invalid endpoint entry");
          return 1;
        }
        waypoints.push_back(ep);
      }
    } else if (doc["waypoints"] && doc["waypoints"].IsSequence()) {
      std::size_t idx = 0;
      for (const auto & item : doc["waypoints"]) {
        rm_task_orchestrator::TaughtWaypoint wp;
        ++idx;
        if (!parse_waypoint(item, "wp" + std::to_string(idx), "checkpoint", wp)) {
          print_error_json("Invalid waypoint entry at index " + std::to_string(idx - 1));
          return 1;
        }
        waypoints.push_back(wp);
      }
    } else {
      print_error_json("Input file must contain steps[], checkpoints/endpoint, or waypoints");
      return 1;
    }

    if (waypoints.size() < 2) {
      print_error_json("Need at least 2 waypoints to plan S-curve trajectory");
      return 1;
    }

    waypoints.front().role = "start";
    waypoints.front().stop_at_point = true;
    waypoints.back().role = "end";
    waypoints.back().stop_at_point = true;

    for (auto & wp : waypoints) {
      if (!planner.compute_fk(wp.q, wp.pos, wp.quat)) {
        print_error_json("FK computation failed for waypoint " + wp.name);
        return 1;
      }
      wp.quat.normalize();
    }

    rm_task_orchestrator::PlannedTrajectory traj;
    if (!planner.plan_trajectory(waypoints, dt_s, 1.0, traj, err)) {
      print_error_json("S-curve planning failed: " + err);
      return 1;
    }

    fs::create_directories(out_dir);
    if (!rm_task_orchestrator::SCurveTrajectoryPlanner::save_flat_trajectory_folder(
          out_dir, session_name, traj, err))
    {
      print_error_json("Failed to save trajectory folder: " + err);
      return 1;
    }

    const auto & m = traj.metrics;
    const double rad2deg = 180.0 / M_PI;
    std::ostringstream oss;
    oss << std::fixed;
    oss << "{\"ok\":true"
        << ",\"num_samples\":" << m.num_samples
        << ",\"waypoint_count\":" << traj.waypoints.size()
        << ",\"duration_sec\":" << std::setprecision(4) << m.duration_sec
        << ",\"min_z_m\":" << std::setprecision(4) << m.min_arm_and_tool_z_m
        << ",\"auto_arch_replans\":" << m.auto_arch_replans
        << ",\"linear_time_scales\":" << m.linear_time_scales
        << ",\"max_linear_lateral_err_mm\":" << std::setprecision(6) << m.max_linear_lateral_err_mm
        << ",\"max_linear_rot_err_deg\":" << std::setprecision(6) << m.max_linear_rot_err_deg
        << ",\"final_pos_err_rad\":" << std::setprecision(8) << m.final_pos_err_rad
        << ",\"max_abs_vel_deg_s\":[";
    for (std::size_t j = 0; j < 6; ++j) {
      if (j > 0) oss << ',';
      oss << std::setprecision(3) << (m.max_abs_vel[j] * rad2deg);
    }
    oss << "]}\n";
    std::cout << oss.str();
    return 0;
  } catch (const std::exception & exc) {
    print_error_json(std::string("Exception: ") + exc.what());
    return 1;
  }
}
