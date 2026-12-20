#include <cmath>
#include <cstdio>
#include <fstream>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <gtest/gtest.h>

#include "rm_data_recorder/gravity_compensator.hpp"
#include "rm_data_recorder/state_aggregator.hpp"

using rm_data_recorder::AggregatorConfig;
using rm_data_recorder::GravityCompensator;
using rm_data_recorder::StateAggregator;

namespace
{

std::string write_temp_gravity_yaml()
{
  const std::string path = "/tmp/test_gravity_comp_params.yaml";
  std::ofstream ofs(path);
  ofs << "profiles:\n"
      << "  uncal:\n"
      << "    calibrated: false\n"
      << "  test_tool:\n"
      << "    calibrated: true\n"
      << "    force_bias: [1.2, -0.8, 2.5]\n"
      << "    gravity_base: [0.05, -0.02, -9.80665]\n"
      << "    com_sensor: [0.01, -0.02, 0.08]\n"
      << "    torque_bias: [0.03, -0.04, 0.02]\n"
      << "    residual_force_rms: 0.05\n"
      << "    residual_torque_rms: 0.002\n"
      << "    calibrated_at: '2026-12-08T00:00:00'\n";
  ofs.close();
  return path;
}

void feed_full_round(
  StateAggregator & agg,
  int64_t base_ns,
  int64_t step_ns,
  double j1_pos,
  double j1_deg_s,
  const Eigen::Quaterniond & q,
  const std::array<double, 6> & raw_force,
  std::optional<rm_screw_interfaces::msg::SyncedRobotState> & out_msg)
{
  sensor_msgs::msg::JointState js;
  js.name = {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};
  js.position = {j1_pos, 0.2, 0.3, 0.4, 0.5, 0.6};
  EXPECT_FALSE(agg.on_joint_states(js, base_ns).has_value());

  rm_ros_interfaces::msg::Jointspeed spd;
  spd.joint_speed = {static_cast<float>(j1_deg_s), 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
  EXPECT_FALSE(agg.on_joint_speed(spd, base_ns + step_ns).has_value());

  rm_ros_interfaces::msg::Jointcurrent cur;
  cur.joint_current = {100.0f, 200.0f, 300.0f, 400.0f, 500.0f, 600.0f};
  EXPECT_FALSE(agg.on_joint_current(cur, base_ns + 2 * step_ns).has_value());

  rm_ros_interfaces::msg::Jointvoltage vol;
  vol.joint_voltage = {48.0f, 48.0f, 48.0f, 48.0f, 48.0f, 48.0f};
  EXPECT_FALSE(agg.on_joint_voltage(vol, base_ns + 3 * step_ns).has_value());

  rm_ros_interfaces::msg::Jointtemperature tmp;
  tmp.joint_temperature = {35.0f, 36.0f, 37.0f, 38.0f, 39.0f, 40.0f};
  EXPECT_FALSE(agg.on_joint_temperature(tmp, base_ns + 4 * step_ns).has_value());

  rm_ros_interfaces::msg::Jointenflag enf;
  enf.joint_en_flag = {true, true, true, true, true, true};
  EXPECT_FALSE(agg.on_joint_en_flag(enf, base_ns + 5 * step_ns).has_value());

  rm_ros_interfaces::msg::Jointerrorcode err;
  err.joint_error = {0, 0, 0, 0, 0, 0};
  err.dof = 6;
  EXPECT_FALSE(agg.on_joint_error_code(err, base_ns + 6 * step_ns).has_value());

  geometry_msgs::msg::Pose pose;
  pose.position.x = 0.3;
  pose.position.y = -0.1;
  pose.position.z = 0.4;
  pose.orientation.x = q.x();
  pose.orientation.y = q.y();
  pose.orientation.z = q.z();
  pose.orientation.w = q.w();
  EXPECT_FALSE(agg.on_arm_position(pose, base_ns + 7 * step_ns).has_value());

  rm_ros_interfaces::msg::Sixforce sf;
  sf.force_fx = static_cast<float>(raw_force[0]);
  sf.force_fy = static_cast<float>(raw_force[1]);
  sf.force_fz = static_cast<float>(raw_force[2]);
  sf.force_mx = static_cast<float>(raw_force[3]);
  sf.force_my = static_cast<float>(raw_force[4]);
  sf.force_mz = static_cast<float>(raw_force[5]);
  EXPECT_FALSE(agg.on_six_force(sf, base_ns + 8 * step_ns).has_value());

  rm_ros_interfaces::msg::Sixforce zf;
  zf.force_fx = 0.1f;
  EXPECT_FALSE(agg.on_six_zero_force(zf, base_ns + 9 * step_ns).has_value());

  std_msgs::msg::UInt16 coord;
  coord.data = 2;
  EXPECT_FALSE(agg.on_arm_coordinate(coord, base_ns + 10 * step_ns).has_value());

  rm_ros_interfaces::msg::Armcurrentstatus st;
  st.arm_current_status = 3;
  out_msg = agg.on_arm_current_status(st, base_ns + 11 * step_ns);
}

}  // namespace

TEST(GravityCompensatorTest, ArbitraryPoseExactCompensationAndUncalibratedNaN)
{
  const std::string yaml_path = write_temp_gravity_yaml();
  GravityCompensator comp;
  std::string msg;
  ASSERT_TRUE(comp.load_from_yaml(yaml_path, msg)) << msg;

  std::array<double, 6> out{};
  const std::array<double, 4> q_id{0.0, 0.0, 0.0, 1.0};
  const std::array<double, 6> dummy_wrench{1.0, 2.0, 3.0, 0.1, 0.2, 0.3};

  EXPECT_FALSE(comp.compensate(q_id, dummy_wrench, out));
  for (double v : out) {
    EXPECT_TRUE(std::isnan(v));
  }

  EXPECT_TRUE(comp.set_active_profile("uncal", msg));
  EXPECT_FALSE(comp.is_active_valid());
  EXPECT_FALSE(comp.compensate(q_id, dummy_wrench, out));

  EXPECT_TRUE(comp.set_active_profile("test_tool", msg));
  EXPECT_TRUE(comp.is_active_valid());

  const Eigen::Vector3d F_0(1.2, -0.8, 2.5);
  const Eigen::Vector3d G_b(0.05, -0.02, -9.80665);
  const Eigen::Vector3d com(0.01, -0.02, 0.08);
  const Eigen::Vector3d M_0(0.03, -0.04, 0.02);
  const Eigen::Vector3d F_ext_true(0.0, 0.0, -5.0);
  const Eigen::Vector3d M_ext_true(0.15, -0.05, 0.42);

  std::vector<Eigen::Quaterniond> quats = {
    Eigen::Quaterniond::Identity(),
    Eigen::Quaterniond(Eigen::AngleAxisd(0.7, Eigen::Vector3d(1.0, 2.0, -0.5).normalized())),
    Eigen::Quaterniond(Eigen::AngleAxisd(2.1, Eigen::Vector3d(-1.0, 0.3, 1.5).normalized())),
    Eigen::Quaterniond(Eigen::AngleAxisd(3.14159, Eigen::Vector3d(1.0, 0.0, 0.0)))
  };

  for (const auto & q : quats) {
    const Eigen::Matrix3d R_bs = q.toRotationMatrix();
    const Eigen::Vector3d F_g = R_bs.transpose() * G_b;
    const Eigen::Vector3d F_raw = F_0 + F_g + F_ext_true;
    const Eigen::Vector3d M_raw = M_0 + com.cross(F_g) + M_ext_true;

    std::array<double, 4> q_arr{q.x(), q.y(), q.z(), q.w()};
    std::array<double, 6> raw_arr{F_raw.x(), F_raw.y(), F_raw.z(), M_raw.x(), M_raw.y(), M_raw.z()};
    ASSERT_TRUE(comp.compensate(q_arr, raw_arr, out));
    EXPECT_NEAR(out[0], F_ext_true.x(), 1e-9);
    EXPECT_NEAR(out[1], F_ext_true.y(), 1e-9);
    EXPECT_NEAR(out[2], F_ext_true.z(), 1e-9);
    EXPECT_NEAR(out[3], M_ext_true.x(), 1e-9);
    EXPECT_NEAR(out[4], M_ext_true.y(), 1e-9);
    EXPECT_NEAR(out[5], M_ext_true.z(), 1e-9);
  }

  EXPECT_FALSE(comp.compensate({0.0, 0.0, 0.0, 0.0}, dummy_wrench, out));
  for (double v : out) {
    EXPECT_TRUE(std::isnan(v));
  }

  // Unknown profile MUST return false and preserve the prior active profile.
  EXPECT_EQ(comp.active_profile_name(), "test_tool");
  EXPECT_FALSE(comp.set_active_profile("nonexistent_tool", msg));
  EXPECT_EQ(comp.active_profile_name(), "test_tool");
  EXPECT_TRUE(comp.is_active_valid());
  std::remove(yaml_path.c_str());
}

TEST(StateAggregatorTest, Clean200HzAndUncalibratedDoesNotTaintTimingTag)
{
  const std::string yaml_path = write_temp_gravity_yaml();
  GravityCompensator comp;
  std::string msg;
  ASSERT_TRUE(comp.load_from_yaml(yaml_path, msg));

  AggregatorConfig cfg;
  cfg.expected_driver_period_ms = 5.0;
  cfg.robot_record_rate_hz = 0.0;
  cfg.max_frame_span_ms = 2.0;
  cfg.max_period_jitter_ratio = 0.20;
  StateAggregator agg(cfg, &comp);

  const Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
  std::optional<rm_screw_interfaces::msg::SyncedRobotState> m1, m2;

  // Uncalibrated gravity comp MUST NOT cause timing_over_threshold=true
  feed_full_round(agg, 1000000000LL, 20000LL, 0.1, 180.0, q, {0, 0, 0, 0, 0, 0}, m1);
  ASSERT_TRUE(m1.has_value());
  EXPECT_FALSE(m1->gravity_comp_valid);
  EXPECT_TRUE(std::isnan(m1->compensated_six_force[0]));
  EXPECT_FALSE(m1->timing_over_threshold);
  EXPECT_NEAR(m1->frame_span_ms, 0.22, 1e-3);
  EXPECT_DOUBLE_EQ(m1->period_jitter_ms, 0.0);
  EXPECT_DOUBLE_EQ(m1->sample_error_ms, 0.0);

  // Second clean frame 5.0 ms later -> period_jitter_ms = 0.0 -> timing_over_threshold = false
  feed_full_round(agg, 1005000000LL, 20000LL, 0.2, 180.0, q, {0, 0, 0, 0, 0, 0}, m2);
  ASSERT_TRUE(m2.has_value());
  EXPECT_FALSE(m2->timing_over_threshold);
  EXPECT_NEAR(m2->period_jitter_ms, 0.0, 1e-6);
  EXPECT_NEAR(m2->joint_velocities[0], M_PI, 1e-5);
  EXPECT_EQ(agg.over_threshold_count(), 0u);

  std::remove(yaml_path.c_str());
}

TEST(StateAggregatorTest, NeverDropsOverThresholdFramesAndFlagsAllFaultModes)
{
  AggregatorConfig cfg;
  cfg.expected_driver_period_ms = 5.0;
  cfg.robot_record_rate_hz = 0.0;
  cfg.max_frame_span_ms = 2.0;
  cfg.max_period_jitter_ratio = 0.20;  // 1.0 ms @ 200Hz
  cfg.partial_frame_timeout_ms = 15.0;
  StateAggregator agg(cfg, nullptr);

  const Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
  std::optional<rm_screw_interfaces::msg::SyncedRobotState> m1, m_span, m_jit;

  // Baseline frame at t=1.000s (step=10us -> span=0.11ms)
  feed_full_round(agg, 1000000000LL, 10000LL, 0.1, 0.0, q, {0, 0, 0, 0, 0, 0}, m1);
  ASSERT_TRUE(m1.has_value());
  EXPECT_FALSE(m1->timing_over_threshold);

  // Fault 1: stretched intra-frame span (11 * 250us = 2.75ms > 2.0ms), emitted at t=1.005s
  feed_full_round(agg, 1002360000LL, 250000LL, 0.2, 0.0, q, {0, 0, 0, 0, 0, 0}, m_span);
  ASSERT_TRUE(m_span.has_value());  // NOT dropped!
  EXPECT_NEAR(m_span->frame_span_ms, 2.75, 1e-3);
  EXPECT_TRUE(m_span->timing_over_threshold);

  // Normal non-RT 200Hz jitter (6.5ms later -> jitter=1.5ms <= 2.0ms floor) passes cleanly
  std::optional<rm_screw_interfaces::msg::SyncedRobotState> m_ok_jit;
  feed_full_round(agg, 1011500000LL, 10000LL, 0.25, 0.0, q, {0, 0, 0, 0, 0, 0}, m_ok_jit);
  ASSERT_TRUE(m_ok_jit.has_value());
  EXPECT_NEAR(m_ok_jit->period_jitter_ms, 1.5, 0.1);
  EXPECT_FALSE(m_ok_jit->timing_over_threshold);

  // Fault 2: true period jitter spike (7.5ms later -> jitter=2.5ms > 2.0ms floor)
  feed_full_round(agg, 1019000000LL, 10000LL, 0.3, 0.0, q, {0, 0, 0, 0, 0, 0}, m_jit);
  ASSERT_TRUE(m_jit.has_value());  // NOT dropped!
  EXPECT_NEAR(m_jit->period_jitter_ms, 2.5, 0.1);
  EXPECT_TRUE(m_jit->timing_over_threshold);

  // Fault 3: partial frame missing topics -> emitted once with NaN + timing_over_threshold=true
  sensor_msgs::msg::JointState js;
  js.position = {1.1, 0.0, 0.0, 0.0, 0.0, 0.0};
  EXPECT_FALSE(agg.on_joint_states(js, 1020000000LL).has_value());
  EXPECT_FALSE(agg.check_partial_timeout(1030000000LL).has_value());
  auto partial = agg.check_partial_timeout(1036000000LL);
  ASSERT_TRUE(partial.has_value());
  EXPECT_TRUE(partial->joint_positions_valid);
  EXPECT_FALSE(partial->raw_six_force_valid);
  EXPECT_FALSE(partial->arm_current_status_valid);
  EXPECT_EQ(partial->arm_current_status, 65535);
  EXPECT_TRUE(std::isnan(partial->raw_six_force[0]));
  EXPECT_TRUE(partial->timing_over_threshold);

  // Driver silent -> ZERO fake frames
  EXPECT_FALSE(agg.check_partial_timeout(2000000000LL).has_value());
  EXPECT_FALSE(agg.check_partial_timeout(3000000000LL).has_value());
  EXPECT_EQ(agg.over_threshold_count(), 3u);
}

TEST(StateAggregatorTest, ExpectedPeriod100HzAndNearestSampleDecimation50Hz)
{
  // 100Hz expected period (10ms) with 20% ratio -> 2.0ms jitter allowed
  AggregatorConfig cfg100;
  cfg100.expected_driver_period_ms = 10.0;
  cfg100.robot_record_rate_hz = 0.0;
  cfg100.max_period_jitter_ratio = 0.20;
  StateAggregator agg100(cfg100, nullptr);

  const Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
  std::optional<rm_screw_interfaces::msg::SyncedRobotState> a1, a2, a3;
  feed_full_round(agg100, 1000000000LL, 10000LL, 0.1, 0.0, q, {0, 0, 0, 0, 0, 0}, a1);
  EXPECT_FALSE(a1->timing_over_threshold);
  // 11.5 ms -> 1.5ms jitter < 2.0ms -> PASS
  feed_full_round(agg100, 1011500000LL, 10000LL, 0.2, 0.0, q, {0, 0, 0, 0, 0, 0}, a2);
  EXPECT_FALSE(a2->timing_over_threshold);
  // +12.5 ms -> 2.5ms jitter > 2.0ms -> FLAG
  feed_full_round(agg100, 1024000000LL, 10000LL, 0.3, 0.0, q, {0, 0, 0, 0, 0, 0}, a3);
  EXPECT_TRUE(a3->timing_over_threshold);

  // Nearest-sample decimation 200Hz -> 50Hz: 19.8ms arrival (-0.2ms early) MUST be accepted!
  AggregatorConfig cfg50;
  cfg50.expected_driver_period_ms = 5.0;
  cfg50.robot_record_rate_hz = 50.0;
  cfg50.max_sample_error_ms = 1.5;
  cfg50.max_period_jitter_ratio = 0.20;  // 4.0ms @ 50Hz
  StateAggregator agg50(cfg50, nullptr);

  std::optional<rm_screw_interfaces::msg::SyncedRobotState> d0, d1, d2, d3, d4, d_bad;
  feed_full_round(agg50, 1000000000LL, 10000LL, 0.0, 0.0, q, {0, 0, 0, 0, 0, 0}, d0);
  ASSERT_TRUE(d0.has_value());
  feed_full_round(agg50, 1005000000LL, 10000LL, 0.1, 0.0, q, {0, 0, 0, 0, 0, 0}, d1);
  EXPECT_FALSE(d1.has_value());
  feed_full_round(agg50, 1010000000LL, 10000LL, 0.2, 0.0, q, {0, 0, 0, 0, 0, 0}, d2);
  EXPECT_FALSE(d2.has_value());
  feed_full_round(agg50, 1015000000LL, 10000LL, 0.3, 0.0, q, {0, 0, 0, 0, 0, 0}, d3);
  EXPECT_FALSE(d3.has_value());
  // Arrives at +19.8ms (0.2ms early) -> within half-input tolerance (2.5ms), accepted cleanly!
  feed_full_round(agg50, 1019800000LL, 10000LL, 0.4, 0.0, q, {0, 0, 0, 0, 0, 0}, d4);
  ASSERT_TRUE(d4.has_value());
  EXPECT_NEAR(d4->sample_error_ms, 0.2, 0.05);
  EXPECT_FALSE(d4->timing_over_threshold);

  // Large sample miss (22.0ms after previous target -> sample_error = 2.0ms > 1.5ms) -> kept & flagged
  feed_full_round(agg50, 1042000000LL, 10000LL, 0.5, 0.0, q, {0, 0, 0, 0, 0, 0}, d_bad);
  ASSERT_TRUE(d_bad.has_value());
  EXPECT_NEAR(d_bad->sample_error_ms, 2.0, 0.05);
  EXPECT_TRUE(d_bad->timing_over_threshold);
}

TEST(StateAggregatorTest, OutOfOrderArrivalDoesNotSplitHealthyRound)
{
  AggregatorConfig cfg;
  cfg.expected_driver_period_ms = 5.0;
  cfg.robot_record_rate_hz = 0.0;
  cfg.max_frame_span_ms = 2.0;
  StateAggregator agg(cfg, nullptr);

  const int64_t base_ns = 1000000000LL;
  const int64_t step_ns = 20000LL;

  // Deliberately send other topics BEFORE JointState in the same round.
  rm_ros_interfaces::msg::Jointspeed spd;
  spd.joint_speed = {90.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
  EXPECT_FALSE(agg.on_joint_speed(spd, base_ns).has_value());

  rm_ros_interfaces::msg::Jointcurrent cur;
  cur.joint_current = {1.0f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f};
  EXPECT_FALSE(agg.on_joint_current(cur, base_ns + step_ns).has_value());

  rm_ros_interfaces::msg::Jointvoltage vol;
  vol.joint_voltage = {48.0f, 48.0f, 48.0f, 48.0f, 48.0f, 48.0f};
  EXPECT_FALSE(agg.on_joint_voltage(vol, base_ns + 2 * step_ns).has_value());

  // JointState arrives mid-round with reordered names + extra gripper joint.
  sensor_msgs::msg::JointState js;
  js.name = {"gripper", "joint6", "joint5", "joint4", "joint3", "joint2", "joint1"};
  js.position = {99.0, 0.6, 0.5, 0.4, 0.3, 0.2, 0.1};
  EXPECT_FALSE(agg.on_joint_states(js, base_ns + 3 * step_ns).has_value());

  rm_ros_interfaces::msg::Jointtemperature tmp;
  tmp.joint_temperature = {35.0f, 36.0f, 37.0f, 38.0f, 39.0f, 40.0f};
  EXPECT_FALSE(agg.on_joint_temperature(tmp, base_ns + 4 * step_ns).has_value());

  rm_ros_interfaces::msg::Jointenflag enf;
  enf.joint_en_flag = {true, true, true, true, true, true};
  EXPECT_FALSE(agg.on_joint_en_flag(enf, base_ns + 5 * step_ns).has_value());

  rm_ros_interfaces::msg::Jointerrorcode err;
  err.joint_error = {0, 0, 0, 0, 0, 0};
  EXPECT_FALSE(agg.on_joint_error_code(err, base_ns + 6 * step_ns).has_value());

  geometry_msgs::msg::Pose pose;
  pose.position.x = 0.3;
  pose.position.y = -0.1;
  pose.position.z = 0.4;
  pose.orientation.w = 1.0;
  EXPECT_FALSE(agg.on_arm_position(pose, base_ns + 7 * step_ns).has_value());

  rm_ros_interfaces::msg::Sixforce sf;
  sf.force_fz = -5.0f;
  EXPECT_FALSE(agg.on_six_force(sf, base_ns + 8 * step_ns).has_value());

  rm_ros_interfaces::msg::Sixforce zf;
  EXPECT_FALSE(agg.on_six_zero_force(zf, base_ns + 9 * step_ns).has_value());

  std_msgs::msg::UInt16 coord;
  coord.data = 2;
  EXPECT_FALSE(agg.on_arm_coordinate(coord, base_ns + 10 * step_ns).has_value());

  rm_ros_interfaces::msg::Armcurrentstatus st;
  st.arm_current_status = 3;
  auto out = agg.on_arm_current_status(st, base_ns + 11 * step_ns);
  ASSERT_TRUE(out.has_value());
  EXPECT_EQ(agg.partial_flush_count(), 0u);
  EXPECT_FALSE(out->timing_over_threshold);
  EXPECT_TRUE(out->joint_positions_valid);
  EXPECT_DOUBLE_EQ(out->joint_positions[0], 0.1);
  EXPECT_DOUBLE_EQ(out->joint_positions[5], 0.6);

  // Duplicate slot arrival starts a new round by flushing the prior incomplete frame once.
  EXPECT_FALSE(agg.on_joint_speed(spd, base_ns + 5000000LL).has_value());
  auto flushed = agg.on_joint_speed(spd, base_ns + 10000000LL);
  ASSERT_TRUE(flushed.has_value());
  EXPECT_EQ(agg.partial_flush_count(), 1u);
  EXPECT_TRUE(flushed->timing_over_threshold);
}

TEST(StateAggregatorTest, MonotonicClockImmuneToNtpJumpAndDecimationNoBurst)
{
  AggregatorConfig cfg;
  cfg.expected_driver_period_ms = 5.0;
  cfg.robot_record_rate_hz = 50.0;  // 20ms period
  cfg.max_sample_error_ms = 1.5;
  StateAggregator agg(cfg, nullptr);

  auto send_round_dual = [&](int64_t ros_ns, int64_t mono_ns) {
    sensor_msgs::msg::JointState js;
    js.name = {"joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};
    js.position = {0.1, 0.2, 0.3, 0.4, 0.5, 0.6};
    agg.on_joint_states(js, ros_ns, mono_ns);
    rm_ros_interfaces::msg::Jointspeed spd;
    spd.joint_speed = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
    agg.on_joint_speed(spd, ros_ns, mono_ns + 10000LL);
    rm_ros_interfaces::msg::Jointcurrent cur;
    cur.joint_current = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
    agg.on_joint_current(cur, ros_ns, mono_ns + 20000LL);
    rm_ros_interfaces::msg::Jointvoltage vol;
    vol.joint_voltage = {48.0f, 48.0f, 48.0f, 48.0f, 48.0f, 48.0f};
    agg.on_joint_voltage(vol, ros_ns, mono_ns + 30000LL);
    rm_ros_interfaces::msg::Jointtemperature tmp;
    tmp.joint_temperature = {30.0f, 30.0f, 30.0f, 30.0f, 30.0f, 30.0f};
    agg.on_joint_temperature(tmp, ros_ns, mono_ns + 40000LL);
    rm_ros_interfaces::msg::Jointenflag enf;
    enf.joint_en_flag = {true, true, true, true, true, true};
    agg.on_joint_en_flag(enf, ros_ns, mono_ns + 50000LL);
    rm_ros_interfaces::msg::Jointerrorcode err;
    err.joint_error = {0, 0, 0, 0, 0, 0};
    agg.on_joint_error_code(err, ros_ns, mono_ns + 60000LL);
    geometry_msgs::msg::Pose pose;
    pose.orientation.w = 1.0;
    agg.on_arm_position(pose, ros_ns, mono_ns + 70000LL);
    rm_ros_interfaces::msg::Sixforce sf;
    agg.on_six_force(sf, ros_ns, mono_ns + 80000LL);
    rm_ros_interfaces::msg::Sixforce zf;
    agg.on_six_zero_force(zf, ros_ns, mono_ns + 90000LL);
    std_msgs::msg::UInt16 coord;
    coord.data = 2;
    agg.on_arm_coordinate(coord, ros_ns, mono_ns + 100000LL);
    rm_ros_interfaces::msg::Armcurrentstatus st;
    st.arm_current_status = 1;
    return agg.on_arm_current_status(st, ros_ns, mono_ns + 110000LL);
  };

  // Frame 0 at mono=1000ms, ros=5000ms
  auto f0 = send_round_dual(5000000000LL, 1000000000LL);
  ASSERT_TRUE(f0.has_value());

  // NTP jumps wall clock BACK by 2 seconds (ros=3020ms), while mono advances cleanly by 20ms.
  auto f1 = send_round_dual(3020000000LL, 1020000000LL);
  ASSERT_TRUE(f1.has_value());
  EXPECT_FALSE(f1->timing_over_threshold);
  EXPECT_NEAR(f1->period_jitter_ms, 0.0, 0.2);
  const int64_t s0 = static_cast<int64_t>(f0->header.stamp.sec) * 1000000000LL + f0->header.stamp.nanosec;
  const int64_t s1 = static_cast<int64_t>(f1->header.stamp.sec) * 1000000000LL + f1->header.stamp.nanosec;
  EXPECT_GT(s1, s0);

  // Late frame misses >1 period (target was 1040ms, arrives at 1062ms). Must emit once and NOT burst at 1067ms.
  auto f2 = send_round_dual(3062000000LL, 1062000000LL);
  ASSERT_TRUE(f2.has_value());
  EXPECT_TRUE(f2->timing_over_threshold);
  auto f_no_burst = send_round_dual(3067000000LL, 1067000000LL);
  EXPECT_FALSE(f_no_burst.has_value());
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
