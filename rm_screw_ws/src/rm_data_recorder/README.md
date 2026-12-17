# rm_data_recorder

RM65-6F 与双 Intel RealSense（D435i + D455）的多模态数据记录与任意姿态六维力重力补偿功能包。

## 核心组件

- **`folder_recorder_node`（C++，当前默认 `recorder_mode:=folder`）**：完全独立订阅机械臂 12 路原生话题、可选工具/SpaceMouse 话题与双相机图像，在回调入口统一打上 Jetson 主机时间戳（`recv_wall_ns` + `recv_mono_ns` + 原生 `header_stamp_ns`），异步直写进 `recordings/YYYY/MM/YYYY-MM-DD_HH-MM-SS[_session_name]/` 下的各模态分类文件夹（数值为 `.csv`，RGB 为 JPEG 95，可选深度为 16-bit 无损 PNG），不作在线二次同步，避免引入额外同步误差，更适合模型训练数据采集。
- `robot_state_aggregator_node`（C++）+ `bag_recorder_node.py`（Python）：保留 `recorder_mode:=mcap` 备选模式（12 路帧屏障汇聚 `/synced_robot_state` + MCAP 打包，GitHub 基线标签 `v0.1.0-mcap-baseline`）。
- `rm_data_recorder.recorder_client.DataRecorderClient`：供主流程调用的 Python 客户端封装（支持 `with record_session(...)` 异常安全停录，两种模式通用）。
- `gravity_calibration`：手动离线多姿态六维力重力辨识工具（两步最小二乘，跑完即停；`folder` 模式会在 `session_meta.yaml` 中自动记录当前工具标定快照）。
- `rm_data_recorder.exporters.BaseBagExporter`：预留 MCAP 离线线性 + 四元数 SLERP 对齐导出抽象基类。

## 常用启动与测试

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/robot_arm/rm_screw_ws/install/setup.bash

# 运行 C++ GTest + Python Pytest（含 test_folder_recorder）
cd ~/Desktop/robot_arm/rm_screw_ws
colcon test --packages-select rm_data_recorder --event-handlers console_direct+

# 运行默认分类文件夹直写模式集成测试（200Hz x 12 路 + 双相机 30Hz）
python3 ~/Desktop/robot_arm/rm_screw_ws/src/rm_data_recorder/test/test_integration_folder_record.py

# 启动记录栈（默认 recorder_mode:=folder；切回旧版可传 recorder_mode:=mcap）
ros2 launch rm_data_recorder data_recorder.launch.py
```
