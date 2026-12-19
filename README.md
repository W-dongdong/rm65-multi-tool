# RM65-6F 自动打螺丝与多末端热切换项目（Jetson 工作区）

本目录为项目唯一允许操作的工作根目录（`~/Desktop/robot_arm`），运行环境为 **Jetson Orin Nano Super（ARM64 / Ubuntu 22.04 / ROS 2 Humble）**。

## 目录结构

```text
~/Desktop/robot_arm/
├── README.md                              # 本入口文件
├── docs/
│   ├── HANDOVER_GUIDE.md                        # ★ 交接总手册（全貌、方案理由、实测状态、下一步）
│   ├── PROJECT_SPEC_AND_RULES.md                # 原始交付要求、硬件约束、安全红线与官方链接
│   ├── rm_tool_manager_and_hardware_guide.md    # ★ 末端组合、电气线序、Modbus-RTU 协议与工具管理架构
│   ├── rm_data_recorder_dev_guide.md            # 数据同步记录与重力补偿开发者手册
│   └── community_audit_and_reuse_plan.md        # 社区源码级审计与未开发模块复用清单
└── rm_screw_ws/                                 # ROS 2 Humble 工作区
    └── src/
        ├── ros2_rm_robot/                       # 睿尔曼官方 ROS 2 驱动（humble 分支，零代码修改）
        ├── rm_screw_interfaces/                 # 已完成：自定义消息与服务包
        ├── rm_data_recorder/                    # 已完成：独立订阅扁平目录直写（保留 MCAP 备选）与重力补偿
        ├── rm_spacemouse_teleop/                # 已完成：KDL 雅可比 SpaceMouse 6DoF 遥操作（严格保轴+无万向锁）
        └── rm_task_orchestrator/                # 已完成核心：S曲线/直线轨迹规划、安全高度避障与轨迹重播
```

## 交接阅读顺序

1. 先读 **[docs/HANDOVER_GUIDE.md](./docs/HANDOVER_GUIDE.md)**（了解背景、为什么这样设计、当前实测进度与交接任务）。
2. 必读 **[docs/PROJECT_SPEC_AND_RULES.md](./docs/PROJECT_SPEC_AND_RULES.md)**（严禁违背的硬件安全红线与环境边界）。
3. 末端接线、RS485 Modbus 协议与 `rm_tool_manager` 设计参考 **[docs/rm_tool_manager_and_hardware_guide.md](./docs/rm_tool_manager_and_hardware_guide.md)**。
4. 数据记录开发与真机调试参考 **[docs/rm_data_recorder_dev_guide.md](./docs/rm_data_recorder_dev_guide.md)**。
5. 后续开发新模块前参考 **[docs/community_audit_and_reuse_plan.md](./docs/community_audit_and_reuse_plan.md)**。

## 快速上手

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/robot_arm/rm_screw_ws/install/setup.bash

# 运行单元测试（C++ GTest + Python Pytest）
cd ~/Desktop/robot_arm/rm_screw_ws
colcon test --packages-select rm_data_recorder --event-handlers console_direct+
colcon test-result --verbose

# 运行 10 工况无硬件集成测试
python3 ~/Desktop/robot_arm/rm_screw_ws/src/rm_data_recorder/test/test_integration_mock_record.py
```

## 核心环境提醒

- **不要**在未向项目负责人确认前安装 Gazebo Fortress 包（宿主机保留了 PX4 的 `gz-harmonic`）。
- **不要**运行 `ros2_rm_robot` 内的 `lib_install.sh` 或 `moveit2_install.sh`（ARM64 动态库已在工作区内就地配好，且 `moveit2_install.sh` 会改 `/etc/hosts`）。
- `spacenavd` 默认关闭开机自启；`spacemouse_teleop.launch.py` 会自动拉起（需一次性按 `rm_spacemouse_teleop/README.md` 配置免密启动），也可手动 `sudo systemctl start spacenavd`。
