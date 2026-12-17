# rm_data_recorder

RM65-6F 与双 Intel RealSense（D435i + D455）的多模态无损同步数据记录与任意姿态六维力重力补偿功能包。

## 核心组件

- `robot_state_aggregator_node`（C++）：订阅 `rm_driver` 12 个 UDP 状态话题，通过帧屏障拼装 `/synced_robot_state`，严格不造假数据、不丢弃超差帧并自动打标，支持实时任意姿态重力补偿。
- `bag_recorder_node.py`（Python）：管理 `ros2 bag record -s mcap`（默认 `fastwrite` + `1024 MB` 自动分卷），提供 `/data_recorder/control` 服务与 `/data_recorder/status` 监控，自动生成 `session_meta.yaml`。
- `rm_data_recorder.recorder_client.DataRecorderClient`：供主流程调用的 Python 客户端封装（支持 `with record_session(...)` 异常安全停录）。
- `gravity_calibration`：手动离线多姿态六维力重力辨识工具（两步最小二乘，跑完即停）。
- `rm_data_recorder.exporters.BaseBagExporter`：预留离线线性 + 四元数 SLERP 对齐导出抽象基类。

## 常用启动与测试

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/robot_arm/rm_screw_ws/install/setup.bash

# 运行 C++ GTest + Python Pytest
cd ~/Desktop/robot_arm/rm_screw_ws
colcon test --packages-select rm_data_recorder --event-handlers console_direct+

# 运行 10 工况集成测试
python3 ~/Desktop/robot_arm/rm_screw_ws/src/rm_data_recorder/test/test_integration_mock_record.py

# 启动记录栈（完整参数说明见 docs/rm_data_recorder_dev_guide.md）
ros2 launch rm_data_recorder data_recorder.launch.py
```
