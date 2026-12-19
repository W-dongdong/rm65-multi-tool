# rm_tool_manager

ROS 2 Humble C++17 RS485 Modbus-RTU multi-tool & quick-change manager for RM65-6F.

- Unified ROS 2 Service: `/tool_manager/control` (`rm_screw_interfaces/srv/ToolControl`)
- Telemetry Topic: `/tool_manager/state` (`rm_screw_interfaces/msg/ToolSystemState`)

See `docs/rm_tool_manager_and_hardware_guide.md` for full wiring, Modbus protocol tables, and safety rules.

Screwdriver Jetson ↔ ESP32 two-side control protocol and timing: [jetson_screw_proto.md](./jetson_screw_proto.md).
ESP32 firmware (USB serial + relay/torque control): [esp32/esp32.ino](./esp32/esp32.ino).
