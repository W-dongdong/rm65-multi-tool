# Synchronized 6-DOF robot arm state with unified host ROS timestamp.
# Strict zero-fake-data rule: any unreceived/stale/uncalibrated float field is NaN
# and its corresponding *_valid flag is false.
# Real frames are NEVER dropped on timing jitter; instead timing errors are measured
# and flagged via timing_over_threshold.

std_msgs/Header header
uint64 seq_id

# Kinematics (joint_velocities converted from rm_driver deg/s to rad/s)
string[6] joint_names
float64[6] joint_positions        # rad
float64[6] joint_velocities       # rad/s
geometry_msgs/Pose end_effector_pose  # m + quaternion (x, y, z, w)

# Motor electrical & health telemetry
float64[6] joint_currents         # mA
float64[6] joint_voltages         # V
float64[6] joint_temperatures     # degC
bool[6] joint_en_flags
uint16[6] joint_error_codes       # 65535 when invalid
uint16 arm_current_status         # robot arm status enum (65535 when invalid)

# Six-axis force/torque triplet + coordinate frame
# Note: raw_six_force & zero_six_force retain rm_driver scaling; verify N/Nm vs 0.001N on real robot.
float64[6] raw_six_force          # [Fx, Fy, Fz, Mx, My, Mz] sensor raw wrench
float64[6] zero_six_force         # [Fx, Fy, Fz, Mx, My, Mz] controller zeroed wrench
uint16 force_coordinate           # 0=sensor, 1=work, 2=tool, 65535=invalid
float64[6] compensated_six_force  # [Fx, Fy, Fz, Mx, My, Mz] host arbitrary-pose gravity-compensated wrench
string active_tool_profile        # active tool profile name for gravity compensation

# Timing quality & error-tagging telemetry (ms)
float64 frame_span_ms             # time from 1st to last topic arrival in this 12-topic round
float64 period_jitter_ms          # |dt_ms - expected_out_period_ms| vs previous emitted frame
float64 sample_error_ms           # |t_now - t_target| in optional decimation mode (0.0 in pass-through)
bool timing_over_threshold        # true if any timing metric exceeds threshold or any core field is invalid

# Per-field validity flags (false = data missing in this round, float values set to NaN)
bool joint_positions_valid
bool joint_velocities_valid
bool joint_currents_valid
bool joint_voltages_valid
bool joint_temperatures_valid
bool joint_en_flags_valid
bool joint_error_codes_valid
bool end_effector_pose_valid
bool raw_six_force_valid
bool zero_six_force_valid
bool force_coordinate_valid
bool arm_current_status_valid
bool gravity_comp_valid
