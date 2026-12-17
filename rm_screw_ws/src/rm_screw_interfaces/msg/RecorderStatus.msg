# Periodic status telemetry from bag_recorder_node (1 Hz).
std_msgs/Header header

bool is_recording
string session_name
string bag_path
float64 duration_sec
float64 free_disk_gb
bool include_depth
bool robot_state_online
float64 robot_state_hz
string[] online_camera_topics
string[] warnings
