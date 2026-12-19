# Tool system telemetry message published by rm_tool_manager on /tool_manager/state.
std_msgs/Header header

string active_tool_id
bool quicklink_locked
bool quicklink_power_on
float64 suction_vacuum_kpa
bool suction_attached
float64 gripper_position
bool gripper_grasped
bool screwdriver_running
string screwdriver_phase           # WAIT_NEXT / WAIT_ROTATE / RUNNING / TORQUE_LATCHED / OFFLINE ...
bool screwdriver_torque            # latched torque-reached signal from ESP32 GPIO2
bool screwdriver_link_ok           # ESP32 USB serial link is alive
bool state_valid
