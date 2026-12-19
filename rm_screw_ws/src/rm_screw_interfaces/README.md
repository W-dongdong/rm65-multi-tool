# rm_screw_interfaces

RM65-6F 打螺丝与多末端热切换项目的自定义 ROS 2 接口功能包，独立封装消息与服务定义以解耦各模块。

## 包含接口

- `msg/SyncedRobotState.msg`：统一主机 ROS 时间戳的 6 轴机械臂同步状态，包含关节位置/速度（`rad`、`rad/s`）、末端位姿（原生四元数）、电机电流/电压/温度/使能/错误码、机械臂状态枚举、`raw_six_force`/`zero_six_force`/`compensated_six_force` 三元组、4 项时间误差质量字段（`frame_span_ms`、`period_jitter_ms`、`sample_error_ms`、`timing_over_threshold`）及 13 个 `*_valid` 标志。
- `msg/ToolSystemState.msg`：`rm_tool_manager` 发布的末端工具状态消息，含快换状态、各工具遥测与螺丝刀 `screwdriver_phase` / `screwdriver_torque` / `screwdriver_link_ok`。
- `msg/RecorderStatus.msg`：录包节点 1 Hz 健康监控消息。
- `srv/RecordControl.srv`：控制开始/停止 MCAP 同步录制。
- `srv/SetToolProfile.srv`：运行时零动作切换任意姿态重力补偿工具参数。

详见工作区文档：`~/Desktop/robot_arm/docs/rm_data_recorder_dev_guide.md`。
