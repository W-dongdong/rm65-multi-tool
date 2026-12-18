# RM65-6F 多模态数据同步记录与任意姿态重力补偿开发者手册（方案 A 定稿版）

> **适用环境**：NVIDIA Jetson Orin Nano Super（ARM64 / Ubuntu 22.04 LTS / ROS 2 Humble）  
> **工作区路径**：`~/Desktop/robot_arm/rm_screw_ws`  
> **涉及功能包**：`rm_screw_interfaces`、`rm_data_recorder`（零入侵式依赖 `ros2_rm_robot` 与 `realsense2_camera`）

---

## 0. 默认采集模式说明：`recorder_mode:=folder`（独立订阅 + 分类文件夹直写，面向训练数据）

自基线版本 `v0.1.0-mcap-baseline` 之后，`data_recorder.launch.py` 默认启用 **`recorder_mode:=folder`**（由 C++ 节点 `folder_recorder_node` 与异步写盘库 `folder_session_writer` 实现），保留原生数据与真实接收时间戳，不做在线二次同步与重打包；如需 Foxglove Studio 同步回放，可随时传入 `recorder_mode:=mcap` 切回下述方案 A。

- **独立订阅与统一时间戳**：分别订阅 `rm_driver` 12 路话题、`/tool_manager/state`、`/spacenav/twist`、`/spacenav/joy` 及双相机 `color`/`aligned_depth_to_color`/`camera_info`；每条回调入口立即记录 `recv_wall_ns`（系统挂钟 ns）和 `recv_mono_ns`（单调时钟 ns），自带 `header` 的话题同时保留 `header_stamp_ns`。
- **按年/月/24小时制目录 + 惰性分类子文件夹**：
  - 会话目录：`~/Desktop/robot_arm/data_recording/YYYY-MM-DD_HH-MM-SS[_session_name]/`
  - 仅对实际收到消息的话题扁平创建 `*_data.csv`（仅图像序列建子目录）：
    - `joint_states_data.csv`、`joint_speed_data.csv`、`end_effector_pose_data.csv`
    - `six_force_raw_data.csv`、`six_force_zero_data.csv`、`force_coordinate_data.csv`
    - `joint_current_data.csv`、`joint_voltage_data.csv`、`joint_temperature_data.csv`、`joint_en_flag_data.csv`、`joint_error_code_data.csv`、`arm_status_data.csv`
    - `tool_state_data.csv`、`spacemouse_twist_data.csv`、`spacemouse_joy_data.csv`
    - `<cam_name>_rgb/*.jpg` + `<cam_name>_rgb_timestamps.csv` + `<cam_name>_rgb_camera_info.yaml`（默认 JPEG 质量 95）
    - `<cam_name>_depth/*.png` + `<cam_name>_depth_timestamps.csv` + `<cam_name>_depth_camera_info.yaml`（仅 `include_depth=true` 时录制，16-bit 无损 PNG 压缩级别 1）
    - 根目录 `session_meta.yaml`：记录起止时间、工具重力补偿参数快照（不改写原始力数据）及各流实收/丢弃统计。
- **验收测试**：`test_folder_recorder`（3/3 C++ GTest）与 `test_integration_folder_record.py`（200Hz × 12 路 300/300 零丢帧 + 2×30Hz 640×480 零丢帧 + 深度 16-bit 无损校验 + 静默 0 假数据）全部通过。

---

## 1. 整体软件架构与封装设计

本模块采用 **方案 A（实时全量无损录 MCAP + 实时误差打标 + 离线 SLERP 对齐导出）**，将架构收口为 **“自定义接口包 + C++ 高频汇聚与重力补偿核心 + Python 生命周期与离线工具层”**：

```mermaid
flowchart LR
    subgraph Hardware ["底层驱动与传感器层 (官方包, 零修改)"]
        RM["rm_driver\n(默认 udp_cycle=5ms / 200Hz\n12 个状态话题)"]
        CAM1["cam_wrist (D435i)\n640x480 @ 30Hz"]
        CAM2["cam_overhead (D455)\n640x480 @ 30Hz"]
    end

    subgraph CppCore ["C++ 高频处理层 (rm_data_recorder)"]
        AGG["robot_state_aggregator_node\n• 12 路帧屏障 (Frame Barrier)\n• 无新数据绝不发帧 / 缺项填 NaN\n• 绝不丢弃超差帧，打上 4 项误差标签\n• deg/s → rad/s 换算"]
        GCOMP["GravityCompensator\n(Eigen3 + yaml-cpp)\n• 任意姿态四元数旋转补偿\n• 按 tool_profile 毫秒级切换"]
        AGG <--> GCOMP
    end

    subgraph PyLayer ["Python 控制、录包与离线工具层 (rm_data_recorder)"]
        BAG["bag_recorder_node.py\n• ros2 bag record -s mcap 子进程管理\n• fastwrite/zstd_fast 预设 + 1GB 自动分卷\n• /data_recorder/control & /status\n• session_meta.yaml (含超差帧统计)"]
        CLI["DataRecorderClient\n(recorder_client.py)\n• start / stop / with record_session"]
        CAL["gravity_calibration\n(手动离线安全标定 CLI\n两步最小二乘 LLS)"]
        EXP["BaseBagExporter\n(预留离线线性+SLERP 对齐基类)"]
    end

    RM -->|"12 个 UDP 话题"| AGG
    AGG -->|"/synced_robot_state\n(200Hz 原速 + 误差标签)"| BAG
    CAM1 -->|"color (+可选 depth)"| BAG
    CAM2 -->|"color (+可选 depth)"| BAG
    CLI -.->|"/data_recorder/control"| BAG
    CAL -.->|"MoveJ + 采样 /synced_robot_state\n合格后写 YAML"| GCOMP
    BAG -->|"原始 .mcap + session_meta.yaml"| EXP
```

### 1.1 目录与源码结构

```text
~/Desktop/robot_arm/rm_screw_ws/src/
├── rm_screw_interfaces/                  # 自定义接口包（与业务解耦）
│   ├── msg/
│   │   ├── SyncedRobotState.msg          # 机械臂全量同步状态 + 4 项时间误差标签 + 13 个 valid 标志
│   │   ├── ToolSystemState.msg           # 预留：未来 rm_tool_manager 状态话题
│   │   └── RecorderStatus.msg            # 1 Hz 录包健康状态（在线状态、Hz、磁盘、告警）
│   └── srv/
│       ├── RecordControl.srv             # 开始/停止录包服务
│       └── SetToolProfile.srv            # 切换当前重力补偿工具参数（零动作热切换）
│
└── rm_data_recorder/                     # 混合 C++/Python 核心功能包
    ├── include/rm_data_recorder/
    │   ├── gravity_compensator.hpp       # 纯 C++ 任意姿态重力补偿器（无 ROS 依赖）
    │   └── state_aggregator.hpp          # 纯 C++ 12 路帧屏障、误差打标与可选就近抽帧核心
    ├── src/
    │   ├── gravity_compensator.cpp
    │   ├── state_aggregator.cpp
    │   └── robot_state_aggregator_node.cpp
    ├── rm_data_recorder/
    │   ├── recorder_client.py            # Python 调用封装与异常安全 with 上下文管理器
    │   ├── gravity_calibrator.py         # 两步线性最小二乘 (LLS) 求解器与原子 YAML 读写
    │   └── exporters/
    │       └── base_exporter.py          # 预留离线线性 + SLERP 对齐抽象基类
    ├── scripts/
    │   ├── bag_recorder_node.py          # MCAP 录包管理、分卷预设、超差统计与时钟监控
    │   └── gravity_calibration_node.py   # 手动离线重力标定 CLI（安装为 gravity_calibration）
    ├── config/
    │   ├── rm_65_driver_config.yaml      # 项目专属 rm_driver 参数（默认 200Hz + 开启状态枚举）
    │   ├── recorder_config.yaml          # 录包目录、磁盘保护、MCAP 预设与分卷、双相机配置
    │   ├── gravity_comp_params.yaml      # 4 种工具状态的重力补偿参数库
    │   └── gravity_calib_poses.yaml      # 8 个手动标定安全关节角模板（弧度）
    ├── launch/
    │   ├── cameras.launch.py             # 双 RealSense 相机统一启动入口
    │   └── data_recorder.launch.py       # 总控 Launch 入口
    └── test/
        ├── test_cpp_core.cpp             # C++ GTest（重力补偿 + 帧屏障 + 误差标签 + NaN）
        ├── test_gravity_calibrator.py    # Python Pytest（无噪/含噪辨识 + 病态拒绝 + YAML 读写）
        └── test_integration_mock_record.py # 10 种工况与多频率端到端集成验收测试
```

### 1.2 核心封装与工程原则

1. **绝不丢弃真实帧，改为「全量保留 + 实测误差打标」**：
   - 上位机收到数据即刻打上统一 ROS 时间戳 `header.stamp`，遇到系统调度抖动、12 路拼包偏慢或偶发丢子话题时，**绝不丢帧挖空时间线**，而是如实记录误差数值并置位 `timing_over_threshold = true`。
2. **「绝不产生假数据」的 4 道硬防护**：
   - **纯事件驱动，无独立刷帧定时器**：底层驱动断流时 `/synced_robot_state` 立刻停止发布（超时定时器仅将已起头但未齐的残缺轮次刷出一次，随后永久静默）。
   - **按轮次严格帧屏障（Frame Barrier）**：12 路话题在同轮内收齐才完整发布并立刻清空槽位；新一轮提前到达时先冲刷上一残缺轮，绝不新旧混拼。
   - **缺失 / 未标定一律填 `NaN` + `valid = false`**：未收到或 `NaN` 的浮点字段一律填 IEEE `NaN`（`uint16` 枚举/错误码填 `65535`），绝不用 `0.0` 或上一帧旧值充数。
   - **降频只抽真帧、不插值补帧**：开启可选降频时若底层输入低于目标频率，按实际到达频率发布，绝不复制旧帧。

---

## 2. 采集数据清单、单位与时间误差标签标准

### 2.1 机械臂汇聚状态话题：`/synced_robot_state`（`rm_screw_interfaces/msg/SyncedRobotState`）

| 字段 | 类型 | 单位 / 定义 | 来源 / 说明 |
| :--- | :--- | :--- | :--- |
| `header.stamp` | `builtin_interfaces/Time` | 上位机统一 ROS 时钟时间戳（单调递增） | 汇聚节点在收齐/冲刷帧时打标 |
| `seq_id` | `uint64` | 连续帧序号（从 1 自增） | 汇聚节点生成 |
| `joint_names[6]` | `string[6]` | `joint1` ~ `joint6` | `/joint_states` |
| `joint_positions[6]` | `float64[6]` | 关节角度，**`rad`** | `/joint_states` (`joint_positions_valid`) |
| `joint_velocities[6]` | `float64[6]` | 关节角速度，**`rad/s`**（已将 `°/s` 换算为 `rad/s`） | `/rm_driver/udp_joint_speed` (`joint_velocities_valid`) |
| `end_effector_pose` | `geometry_msgs/Pose` | 位置 **`m`** + **控制器原生四元数 `(x,y,z,w)`** | `/rm_driver/udp_arm_position` (`end_effector_pose_valid`) |
| `joint_currents[6]` | `float64[6]` | 电机电流，**`mA`** | `/rm_driver/udp_joint_current` (`joint_currents_valid`) |
| `joint_voltages[6]` | `float64[6]` | 关节电压，**`V`** | `/rm_driver/udp_joint_voltage` (`joint_voltages_valid`) |
| `joint_temperatures[6]` | `float64[6]` | 关节温度，**`℃`** | `/rm_driver/udp_joint_temperature` (`joint_temperatures_valid`) |
| `joint_en_flags[6]` | `bool[6]` | 使能状态 | `/rm_driver/udp_joint_en_flag` (`joint_en_flags_valid`) |
| `joint_error_codes[6]` | `uint16[6]` | 关节错误码（`65535`=无效） | `/rm_driver/udp_joint_error_code` (`joint_error_codes_valid`) |
| `arm_current_status` | `uint16` | **机械臂状态枚举**（`65535`=无效） | `/rm_driver/udp_arm_current_status` (`arm_current_status_valid`) |
| `raw_six_force[6]` | `float64[6]` | **传感器原始六维力/力矩** `[Fx..Mz]` | `/rm_driver/udp_six_force` (`raw_six_force_valid`) |
| `zero_six_force[6]` | `float64[6]` | **控制器清零后六维力/力矩** | `/rm_driver/udp_six_zero_force` (`zero_six_force_valid`) |
| `force_coordinate` | `uint16` | 控制器清零力坐标系（`0`=传感器、`1`=工作、`2`=工具、`65535`=无效） | `/rm_driver/udp_arm_coordinate` (`force_coordinate_valid`) |
| `compensated_six_force[6]` | `float64[6]` | **上位机任意姿态重力补偿后外力**（未标定为 `NaN`） | `GravityCompensator` (`gravity_comp_valid`) |
| `active_tool_profile` | `string` | 当前生效重力补偿配置名 | 默认 `"uncalibrated"` |

### 2.2 时间误差质量字段与额定阈值定义

| 误差字段 | 物理含义 | 默认额定阈值（超过即标 `timing_over_threshold=true`） |
| :--- | :--- | :--- |
| **`frame_span_ms`** | **帧内 12 路拼包耗时**：本轮第 1 个话题到第 12 个话题收齐的时间跨度 | **`> 2.0 ms`**（`max_frame_span_ms`） |
| **`period_jitter_ms`** | **帧间周期抖动**：$\|\Delta t_{\text{out}} - T_{\text{exp}}\|$（首帧为 `0.0`） | **`> max(2.0 ms, 20% × T_exp)`**（`min_period_jitter_ms` + `max_period_jitter_ratio`） |
| **`sample_error_ms`** | **可选降频节拍偏差**：$\|t_{\text{now}} - t_{\text{target}}\|$（200Hz 原速透传恒为 `0.0`） | **`> 1.5 ms`**（`max_sample_error_ms`，仅降频时生效） |
| **`timing_over_threshold`** | **整帧超差警示标签**：以上 3 项任一超限，或 12 项底层遥测任一缺失，即置 `true` | 注意：重力补偿未标定（`gravity_comp_valid=false`）**不会**污染此标签 |

> [!NOTE]
> **为什么 `period_jitter_ms` 设置 `2.0 ms` 最低下限（`min_period_jitter_ms`）？**  
> 在 Jetson Orin Nano（Ubuntu 22.04 非实时内核）实测 400 轮 200Hz 12 路 DDS 消息发现：健康帧的 `frame_span_ms` 为 p50=`0.73ms`/p99=`1.04ms`；`period_jitter_ms` 为 p50=`0.11ms`/p95=`1.26ms`/p99=`1.45ms`。若机械沿用 `20% × 5ms = 1.0ms`，约 10% 的健康帧会被误报警；引入 `2.0ms` 下限后，200Hz/100Hz 下健康帧误报率 $< 0.5\%$，同时能精准抓出 $> 2.0\text{ ms}$ 的真实卡顿异常（50Hz 时阈值按比例放宽至 `4.0ms`）。

> [!IMPORTANT]
> **阶段 B 真机首测必查项（六维力量纲）**：连上 RM65-6F 后需实测静止与轻压下 `raw_six_force` 的数值量纲，确认控制器实际输出是 `N / N·m` 还是 `0.001 N / 0.001 N·m`。

### 2.3 双目深度相机与录包话题清单

两台 RealSense（`/cam_wrist` D435i 与 `/cam_overhead` D455）默认配置为 **`640×480 @ 30Hz`**、关闭点云（`pointcloud.enable:=false`），并由 `bag_recorder_node.py` 实时监控图像时间戳与 Jetson 系统时钟偏移（$> 0.5\text{ s}$ 告警）。

| 类别 | 话题名 | 录制条件 |
| :--- | :--- | :--- |
| 机械臂同步状态 | `/synced_robot_state` | 始终录制 |
| 坐标变换 | `/tf`、`/tf_static` | 始终录制 |
| 相机 RGB | `/cam_wrist/color/image_raw` & `camera_info`<br>`/cam_overhead/color/image_raw` & `camera_info` | 对应相机启用时录制 |
| 对齐深度图（含时间戳） | `/<cam>/aligned_depth_to_color/image_raw` & `camera_info` | **默认关闭**；仅当 `enable_depth:=true` 且服务请求 `include_depth: true` 时录制 |
| 未来模块预留槽位 | `/tool_manager/state`、`/spacenav/twist` | 已加入录制名单（当前未启动节点也不报错） |

---

## 3. 频率与 MCAP 存储参数配置

| 参数名 | 默认值 | 说明与切换方式 |
| :--- | :---: | :--- |
| `udp_cycle_ms` | **`5`** (**200 Hz**) | 底层 `rm_driver` 推送周期（必须为 5 的倍数），同时自动同步为汇聚节点的 `expected_driver_period_ms`。若 Jetson 负载过高，启动时传入 **`udp_cycle_ms:=10`** 即可一键切换至 **100 Hz** |
| `robot_record_rate_hz` | **`0.0`** (**200Hz 原速**) | 方案 A 默认 `0.0` 全量无损录；若显式传入正数（如 `50.0`），则启用基于平滑输入周期半帧容差的**就近抽帧**，并记录 `sample_error_ms` |
| `max_frame_span_ms` | **`2.0`** | 帧内 12 路拼包耗时阈值（ms） |
| `max_period_jitter_ratio` | **`0.20`** | 周期相对抖动阈值比例（20%） |
| `min_period_jitter_ms` | **`2.0`** | 周期绝对抖动下限（ms） |
| `max_sample_error_ms` | **`1.5`** | 降频模式目标节拍偏差阈值（ms） |
| `mcap_preset_profile` | **`"fastwrite"`** | MCAP 存储预设：`fastwrite`（最低 CPU 开销，适合 Orin Nano）；需要省磁盘时可改传 `zstd_fast`（Chunk 级快速压缩） |
| `max_bag_size_mb` | **`1024`** | 单卷 MCAP 上限（MB），默认每 **1 GB** 自动分卷（传 `0` 关闭分卷） |

---

## 4. 启动与调用指南

使用前加载工作区环境：
```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/robot_arm/rm_screw_ws/install/setup.bash
```

### 4.1 第一步：Launch 启动待机（通电待命）

```bash
# 示例 A：真机标准启动（200Hz 驱动 + 双相机 RGB + MCAP fastwrite + 1GB 分卷，等待服务触发录制）
ros2 launch rm_data_recorder data_recorder.launch.py \
  enable_driver:=true \
  udp_cycle_ms:=5 \
  enable_cameras:=true \
  enable_depth:=false \
  cam_wrist_serial:=<D435i序列号> \
  cam_overhead_serial:=<D455序列号> \
  tool_profile:=empty_quicklink

# 示例 B：切 100Hz + 开启深度图（带时间戳）+ 开启 zstd_fast 压缩 + 启动自动开录
ros2 launch rm_data_recorder data_recorder.launch.py \
  enable_driver:=true \
  udp_cycle_ms:=10 \
  enable_cameras:=true \
  enable_depth:=true \
  mcap_preset_profile:=zstd_fast \
  auto_start:=true \
  auto_session_name:=bench_test
```

### 4.2 第二步：服务接口 / Python Client 控制录包

```bash
# 开始录制
ros2 service call /data_recorder/control rm_screw_interfaces/srv/RecordControl \
  "{start: true, session_name: 'screw_demo_01', include_depth: false}"

# 停止录制并完整落盘
ros2 service call /data_recorder/control rm_screw_interfaces/srv/RecordControl \
  "{start: false, session_name: '', include_depth: false}"

# 查看 1 Hz 健康监控（含超差告警、相机在线状态与时钟偏移）
ros2 topic echo /data_recorder/status
```

Python 主流程调用（`rm_data_recorder.recorder_client.DataRecorderClient`）：
```python
from rm_data_recorder.recorder_client import DataRecorderClient

recorder = DataRecorderClient(node)
with recorder.record_session("screw_task_01", include_depth=False) as bag_path:
    # 执行机械臂取放、换工具、打螺丝；即使中途抛异常也会安全停止并写完 MCAP 索引
    pass
```

---

## 5. 任意姿态六维力重力补偿与手动标定指南

- **物理模型**：对安装在六维力传感器法兰下方的**朝闻道快换 + 转接座 + 当前工具头**（以及处于传感器下方的附件）做整体刚体辨识，运行时由四元数实时计算重力分量并扣除：
  $$\mathbf{F}_{\text{ext}} = \mathbf{F}_{\text{raw}} - \mathbf{F}_0 - R_{bs}^T \mathbf{G}_b, \qquad \mathbf{M}_{\text{ext}} = \mathbf{M}_{\text{raw}} - \mathbf{M}_0 - \mathbf{c} \times (R_{bs}^T \mathbf{G}_b)$$
- **手动离线标定（仅在人工确认安全后手动执行，跑完自动退出；切换工具头绝不自动动作）**：
  1. 核对 `config/gravity_calib_poses.yaml` 的 8 个悬空安全关节角（**弧度**）。
  2. 拉起驱动与汇聚节点后运行：
     ```bash
     ros2 run rm_data_recorder gravity_calibration --ros-args -p tool_profile:=screwdriver
     ```
  3. 输入 `YES` 确认安全后自动采点、两步 LLS 求解并校核残差，合格后原子写入 `gravity_comp_params.yaml` 并退出。
- **运行时零动作切换工具参数**：
  ```bash
  ros2 service call /robot_state_aggregator/set_tool_profile \
    rm_screw_interfaces/srv/SetToolProfile "{tool_profile: 'screwdriver', reload_yaml: false}"
  ```

---

## 6. 录包存储结构与离线 SLERP 对齐接口规范

每次录制生成独立文件夹（默认位于 `~/Desktop/robot_arm/data_recording/`）：
```text
~/Desktop/robot_arm/data_recording/20261208_034118_screw_demo_01/
├── session_meta.yaml   # 起止时间、时长、总帧数、timing_over_threshold 帧数、MCAP 预设与分卷大小、话题清单
└── mcap_bag/
    ├── metadata.yaml
    └── mcap_bag_0.mcap # 可直接拖入 Foxglove Studio 零等待回放
```

在 `rm_data_recorder/exporters/base_exporter.py` 中已预留 `BaseBagExporter.export(bag_dir, output_dir, reference_topic, interpolation_mode="linear_slerp", max_gap_ms=10.0, skip_over_threshold=False)` 抽象基类，明确规定了社区标准的离线对齐契约：**以参考相机时间戳为锚点，连续关节与六维力做线性插值、四元数姿态在 $SO(3)$ 上做球面线性插值（SLERP）、离散状态枚举取最近邻、跨度超过 `max_gap_ms` 或超差帧按参数过滤/打标**。

---

## 7. 全工况与多频率验收测试报告（Jetson 实测）

全部测试已在目标主机 **Jetson Orin Nano (`aarch64`, ROS 2 Humble)** 编译并实跑通过（`ros2_rm_robot` 零改动，无临时残留文件）：

### 7.1 单元测试（`colcon test --packages-select rm_data_recorder`：100% 通过）
- **C++ GTest（`test_cpp_core`，4/4 通过）**：任意姿态四元数旋转补偿（误差 `< 1e-9`）、未标定/非法四元数 `NaN`（且不污染 `timing_over_threshold`）、200Hz 洁净帧、100Hz 周期抖动阈值、帧内延迟与突发抖动不丢帧打标、缺子话题冲刷与静默 0 帧、50Hz 就近选帧容差。
- **Python Pytest（`test_gravity_calibrator.py`，4/4 通过）**：8 姿态无噪精确辨识（`< 1e-6`）、含噪辨识、病态同姿态拒绝、原子 YAML 读写往返校验。

### 7.2 10 种工况与多频率集成测试（`test_integration_mock_record.py`：10/10 全部通过）

| 编号 | 测试工况 | 实测结果 | 结论 |
| :---: | :--- | :--- | :---: |
| **Cond 1** | **200Hz 原速透传**（`udp_cycle_ms=5`, 2.0s） | `sent=400, rx=400`（**0 丢帧**），单调时间戳，`max_span=2.010ms`，`over_threshold=1/400` | **通过** |
| **Cond 2** | **100Hz 原速透传**（`udp_cycle_ms=10`, 2.0s） | `sent=200, rx=200`（**0 丢帧**），`over_threshold=1/200` | **通过** |
| **Cond 3** | **50Hz 原速透传**（`udp_cycle_ms=20`, 2.0s） | `sent=100, rx=100`（**0 丢帧**），`over_threshold=0/100` | **通过** |
| **Cond 4** | **200Hz → 50Hz 就近抽帧**（`rate_hz=50.0`, 2.0s） | `sent=400, rx=100`（精准稳定在 50Hz，彻底消除 45Hz 掉帧） | **通过** |
| **Cond 5** | **低频输入不假补帧**（`rate_hz=50.0`, 输入 20Hz） | `sent=30, rx=30`（绝不复制旧帧假插值） | **通过** |
| **Cond 6** | **故障注入：帧内拼包偏慢**（人为延迟 3.5ms） | **未丢帧**，`frame_span_ms=4.376`，`timing_over_threshold=True` | **通过** |
| **Cond 7** | **故障注入：帧间周期突跳**（间隔 +9ms） | **未丢帧**，`period_jitter_ms=5.068`，`timing_over_threshold=True` | **通过** |
| **Cond 8** | **故障注入：丢子话题 + 驱动完全静默** | 残缺帧仅发出 1 次（缺失项 `NaN`/`valid=False`/`over_threshold=True`）；静默 0.4s 发出 **0 帧** | **通过** |
| **Cond 9** | **运行时工具参数热切换** | 切换 `test_tool` 补偿误差 `< 1e-3`；切回 `uncalibrated` 回退 `NaN` | **通过** |
| **Cond 10** | **MCAP 预设 (`fastwrite` & `zstd_fast`)、深度开关、`DataRecorderClient` 异常退出** | `include_depth=false` 无深度话题；`include_depth=true` + 模拟异常退出仍完整落盘 464 条消息（含双相机对齐深度话题）及 `session_meta.yaml` | **通过** |

### 7.3 阶段 B 接入真实机械臂与相机前核对清单
1. 核实 `rm_65_driver_config.yaml` 中 `arm_ip`（`192.168.1.18`）与 `udp_ip`（Jetson 本机网卡 IP）；
2. 实测真实 RM65-6F 上报 `raw_six_force` 的物理单位（`N / N·m` vs `0.001 N / 0.001 N·m`）；
3. 通过 `rs-enumerate-devices | grep -E "Name|Serial Number"` 获取 D435i 与 D455 序列号并确认走 USB 3.x；
4. 实机运行 3 分钟连续录制，检查 `/data_recorder/status` 无掉线或时钟偏移告警；若 CPU 负荷偏高，启动时直接传 `udp_cycle_ms:=10` 切至 100Hz。

