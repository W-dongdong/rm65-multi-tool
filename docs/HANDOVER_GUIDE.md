# RM65-6F 自动打螺丝与多末端热切换项目 — 工程交接手册（HANDOVER_GUIDE）

> **交接定位**：本文档面向接手本项目的软件工程师，完整汇总了项目需求、Jetson 环境与隔离边界、已完成模块与实测状态、所有关键技术方案的**设计理由与取舍依据**，以及下一步真机联调与剩余模块开发清单。  
> **目标主机**：`ssh dong@jetson`（ARM64 / NVIDIA Jetson Orin Nano Super / Ubuntu 22.04.5 LTS / ROS 2 Humble）  
> **项目根目录**：`~/Desktop/robot_arm`（所有文件均严格隔离在此目录下）

---

## 1. 项目全貌与交付要求

### 1.1 硬件清单与通信拓扑

以 **睿尔曼 RM65-6F**（6 轴协作机械臂，带末端六维力传感器）为核心，配合 **朝闻道 QuickLink L2** 电动快换模组热切换 3 种末端执行器，辅以 **3Dconnexion SpaceMouse Compact** 6DoF 遥操作与双目 **Intel RealSense（D435i + D455）** 同步数据采集：

| 设备 | 物理接口 | 通信协议 / 驱动 | 规划配置与关键注意事项 |
| :--- | :--- | :--- | :--- |
| **睿尔曼 RM65-6F** | 以太网直连 Jetson | TCP/UDP（`rm_driver` 接管） | 默认臂 IP `192.168.1.18:8080`；UDP 主动上报至 `udp_ip`（默认 `192.168.1.10:8089`）；真机需确认 `arm_type` 为 `65-6f` 还是 `65-6fb` |
| **朝闻道 QuickLink L2** | 机械臂末端 RS485 | Modbus-RTU | 真机实测 **Slave ID `83`**（固件 `0x010B` / V1.11），`115200, 8N1`；控制机械锁紧/解锁与工具侧 24V 电源开关 |
| **钧舵 JODELLEVS01 吸盘** | 经快换直通 RS485 | Modbus-RTU | 真机实测 **Slave ID `9`**（固件 `0x0101` / V1.1），24V 供电；控制抽气/破真空，读取真空度与吸附状态 |
| **知行 CTAG2F90-D 夹爪** | 经快换直通 RS485 | Modbus-RTU | 规划 Slave ID `3`；24V 供电（最大 1A）；控制开合位置/力控，读取行程与夹持状态 |
| **定制电动螺丝刀** | **Jetson USB 串口 → ESP32** | ASCII 串口协议（`115200 8N1`） | 见 `jetson_screw_proto.md` & `esp32/esp32.ino`（`GPIO27` 继电器 / `GPIO2` 扭力锁存，不再占用 RS485 ID `4`）；**红线：动力电走独立外部电源** |
| **SpaceMouse Compact** | Jetson USB | `spacenavd` → `spacenav` 节点 | 6DoF 速度话题 `/spacenav/twist` + 2 个物理按键 `/spacenav/joy` |
| **Intel D435i + D455** | Jetson USB 3.0 | `realsense2_camera` | 通过 `serial_no` 区分（D435i 装机械臂端 `/cam_wrist`，D455 俯视 `/cam_overhead`）；默认 `640×480 @ 30Hz` 保护 USB 3.0 带宽 |

### 1.2 核心交付目标

1. **轨迹重播主流程**：① 挂载吸盘取放摆放工件 1 → ② 回支架热切换夹爪摆放工件 2 → ③ 回支架热切换电动螺丝刀依次拧紧阵列钻孔板上的 12 个螺丝孔；
2. **多模态同步记录**：视觉（双相机）与各末端、机械臂运动/六维力状态带统一时间戳同步记录；
3. **SpaceMouse 遥操作**：支持 6 自由度末端遥操作与安全采点；
4. **ROS 2 源代码与环境文档**：提供完整可二次开发的 ROS 2 功能包、Gazebo 仿真演示，以及开发环境/依赖库/版本配置文档；
5. **三维几何模型**：提供机械臂、末端执行器、视觉设备、实验台架、工装及装配工件的三维几何模型。

---

## 2. Jetson 环境现状与严格工程边界

### 2.1 硬件与系统实况
- **机型**：NVIDIA Jetson Orin Nano Engineering Reference Developer Kit Super（`aarch64`）
- **系统**：Ubuntu 22.04.5 LTS（Jammy），L4T `R36.4.7`，内核 `5.15.148-tegra`
- **资源**：内存 `7.4 GiB` + Swap `3.7 GiB`，NVMe 剩余约 `179 GiB`
- **基础工具**：ROS 2 Humble（`/opt/ros/humble`）、`colcon`、`rosdep`、`git`、`cmake 3.22.1`、`g++`、`Python 3.10.12`（`numpy 1.21.5`、`pyyaml`、`pytest 6.2.5`）、`libeigen3-dev`、`libyaml-cpp-dev`

### 2.2 已批准安装的全局 ROS 2 依赖（112 个新增包，0 升级，0 卸载）
- RealSense：`ros-humble-realsense2-camera`（含 `ros-humble-librealsense2`）
- SpaceMouse：`spacenavd`、`ros-humble-spacenav`
- MCAP 存储：`ros-humble-rosbag2-storage-mcap`
- 规划与控制：`ros-humble-moveit`、`ros-humble-moveit-servo`、`ros-humble-ros2-control`、`ros-humble-ros2-controllers`、`ros-humble-xacro`、`ros-humble-joint-state-publisher`、`ros-humble-joint-state-publisher-gui`

### 2.3 必须严守的隔离与系统边界
1. **保护宿主机现有 PX4 + Gazebo Harmonic 环境**：宿主机已安装 `gz-harmonic`（用于桌面已有 PX4 项目）。经用户确认，**当前刻意未安装 Gazebo Fortress 相关包**（`ros-humble-ros-gz-sim` / `ros-humble-ros-gz-bridge` / `ros-humble-gz-ros2-control`）。后续做 Gazebo 交付前需重新确认安装（实测 Dry-Run 确认不会卸载 `gz-harmonic`，仅升级 `libignition-math6` 与 `libignition-math6-dev`）。
2. **`spacenavd` 禁止开机自启**：按用户要求已执行 `systemctl disable --now spacenavd`（当前 `disabled` / `inactive`）。后续使用 SpaceMouse 时，`spacemouse_teleop.launch.py` 会先自动拉起（需一次性按 `rm_spacemouse_teleop/README.md` 配置免密 `systemctl start`），也可手动执行 `sudo systemctl start spacenavd`，用完可 `stop`。
3. **零全局污染的 ARM64 SDK 配置**：未运行睿尔曼官方的 `lib_install.sh`（会写入 `/usr/local/lib` 和 `/etc/ld.so.conf`）和 `moveit2_install.sh`（会修改 `/etc/hosts`）。而是直接利用 `rm_driver/CMakeLists.txt` 自带的 `INSTALL_RPATH "$ORIGIN/.."`，仅在工作区内把 `rm_driver/lib/linux_arm64_c++_v1.1.7/libapi_cpp.so` 复制覆盖为 `rm_driver/lib/libapi_cpp.so`。`ldd` 已验证 `install/rm_driver/lib/rm_driver/rm_driver` 直接链接工作区内部的 ARM64 动态库，`/usr/local/lib` 保持零污染。
4. **严格目录隔离**：未改动 `~/.bashrc` 及 `~/Desktop/robot_arm` 以外的任何文件；也未改动 `ros2_rm_robot` 源码（`git status` 仅显示 `M rm_driver/lib/libapi_cpp.so`）。

---

## 3. 当前已完成工作与验收状态

| 阶段 | 内容 | 状态与实测结果 |
| :--- | :--- | :--- |
| **Step 1** | Jetson 环境体检与 `apt` 依赖干跑校验 | **已完成**：确认 Orin Nano + Jammy 原生 Humble 可行性及无冲突依赖清单 |
| **Step 2** | 搭建 `~/Desktop/robot_arm/rm_screw_ws`，拉取 `RealManRobot/ros2_rm_robot`（`humble` 分支 `5f6c295`），修复 ARM64 动态库并首次编译 | **已完成**：全部 **21 个官方功能包**编译通过，`ldd` 链接验证通过 |
| **Step 3 (数据记录模块)** | 设计并实现 **`rm_screw_interfaces`** 与 **`rm_data_recorder`**（默认 `folder_recorder_node` 独立订阅分类文件夹直写；保留 `recorder_mode:=mcap` 及基线 Tag `v0.1.0-mcap-baseline`） | **已完成并验收**：<br>• `colcon test`：**8/8 通过**（C++ GTest 4/4 + Python Pytest 4/4）<br>• 10 工况多频率集成测试：**10/10 全通过**（200Hz 400/400 零丢帧、100Hz 200/200、50Hz 100/100、200→50Hz 就近抽帧 100/100、故障注入打标、MCAP `fastwrite`/`zstd_fast` 及深度开关全通过） |
| **Step 3 (`rm_spacemouse_teleop`)** | 基于 `rm_65_6f.urdf` + KDL 雅可比的 6DoF SpaceMouse 遥操作（`movej_canfd` 严格保轴、无万向锁、看门狗、一键采点） | **已完成并验收**：<br>• `test_teleop_kinematics` GTest 6/6 通过（纯 +X/+Y 撞限位漂移 `< 0.16 mm`、垂直朝下 RPY 零万向锁）<br>• 闭环 ROS 2 集成测试通过（`movej_canfd` + `movep_canfd` + 172ms 看门狗停机） |
| **Step 3 (其余自研包)** | `rm_tool_manager`、`rm_task_orchestrator` | **待开发**（复用/参考方案见 `docs/community_audit_and_reuse_plan.md`） |
| **Step 4** | 阶段 B 真机与相机接入实测 | **待硬件到位后执行** |

---

## 4. 核心方案说明与工程决策理由（交接必读）

这一节解释**“为什么我们现在这样写”**，避免后续交接时误改核心保护逻辑：

### 决策 1：直接使用宿主机原生 ROS 2 Humble（不套 Docker）
- **原因**：[PROJECT_SPEC_AND_RULES.md](./PROJECT_SPEC_AND_RULES.md) 明确规定仅老款 Jetson Nano（Ubuntu 18.04）才必须切 Docker；实机体检确认本机为 **Jetson Orin Nano Super + Ubuntu 22.04.5**，且原生 `/opt/ros/humble` 已就绪，直接原生开发可消除 USB 透传、显卡渲染与网络桥接复杂度。

### 决策 2：保留官方 `rm_driver` + 自研 C++ 12 路帧屏障汇聚节点（`robot_state_aggregator_node`）
- **现状问题**：官方 `rm_driver`（V1.7.1）在网口侧虽然从控制器收同一个 UDP 实时包，但在 ROS 2 侧将其拆散成 **12 个独立话题**（`/joint_states` + 11 个 `/rm_driver/udp_*` 话题），且**后面 11 个话题全部没有 `std_msgs/Header` 时间戳**，同时 `/rm_driver/udp_joint_speed` 单位是 `°/s`（与 `/joint_states` 的弧度不一致）。
- **为什么不绕过 `rm_driver` 直接用 `RM_API2` Python/C++ SDK 读整包回调？**
  1. 甲方明确要求以 ROS 2 开发，且后续 MoveIt 2、`rm_control`、末端 Modbus（`rm_driver` 暴露的 RS485 话题）都需要共用同一条机械臂连接；若再开一个进程抢占 UDP 8089 推送端口会起冲突。
  2. 为保护升级能力，我们**绝对不修改 `ros2_rm_robot` 官方源码**，而是在外部用 C++ 节点重新拼装并统一转为标准 `rad/s`、统一打上位机 ROS 时间戳，发布为 `/synced_robot_state`。
  3. **为什么核心汇聚节点必须用 C++（`rclcpp`）而不是 Python？** 200Hz × 12 话题 = **2400 条/秒 ROS 2 消息**；实测 Python GIL 会与相机发布争抢导致明显调度抖动，C++ 节点在 Orin Nano 上实现 200Hz 400/400 **0 丢帧**。
  4. **架构可替换性**：下游录包、标定和业务节点只依赖 `/synced_robot_state`；即使未来极端情况下把底层换成直连 `RM_API2` 整包回调的新驱动，上层一行代码不用改。

### 决策 3：采用「方案 A：200Hz 全量无损录 MCAP + 实时误差打标 + 离线 SLERP 对齐」
- **为什么不在运行时做“相机 ↔ 机械臂”在线降频对齐，或实时压缩成 MP4？**
  1. **磁盘与总线无压力**：`rosbag2` + MCAP 是内存 Chunk 缓冲批量顺序写，并非每秒刷盘 200 次；机械臂 200Hz 全量状态流仅约 **50 KB/s**（10 分钟仅 30 MB，不到相机的千分之一），完全没必要在线砍掉 200Hz 高频数据，且保留了拧紧瞬间几毫秒内的六维力/扭矩峰值。
  2. **Jetson Orin Nano 硬件限制**：Orin Nano **没有硬件 NVENC 视频编码器**（仅 Orin NX / AGX Orin 有），若实时压 H.264/MP4 会吃满 CPU 拖垮机械臂控制与 200Hz 采集。因此实时端采用 `mcap_preset_profile: "fastwrite"`（可选 `zstd_fast`）+ `max_bag_size_mb: 1024`（1GB 自动分卷）。
  3. **回放零等待 + 离线亚毫秒精度**：录完停机不到 1 秒 MCAP 索引落盘，直接拖进 **Foxglove Studio** 即可**零等待**同步查看双相机图像与 200Hz 曲线；需要导出数据集时，在 `BaseBagExporter` 中按相机帧时间戳对 200Hz 机械臂数据做**线性插值 + 四元数 SLERP + 枚举最近邻**，即可得到亚毫秒对齐精度。

### 决策 4：「绝不产生假数据 + 绝不丢弃超差帧，改为实测误差打标」
这是贯穿整个代码的核心工程红线，针对社区代码中常见的造假与漏帧陷阱设计了双重保障：
1. **绝不造假数据（4 道防线）**：
   - **无独立刷帧定时器**：纯事件驱动，底层停发 `/synced_robot_state` 立刻静默（实测 0.4s 输出 0 帧）。
   - **12 路帧屏障（Frame Barrier）**：同轮 12 槽位收齐即发出并**立刻清空槽位**，绝不跨轮混拼；新一轮提前到时先冲刷上一残缺轮。
   - **缺失 / 未标定填 `NaN`**：未收到的浮点字段一律填 IEEE `NaN`（`uint16` 枚举/错误码填 `65535`）并置对应 `*_valid = false`，绝不用 `0.0` 或上一帧数值充数。
   - **可选降频不假补帧**：若设置 `robot_record_rate_hz > 0`，采用平滑输入周期半帧容差就近选帧，但输入低于目标频率时只按实际到达数发出（实测 20Hz 输入在 50Hz 上限下输出 30/30，不复制旧帧）。
2. **绝不丢弃超差帧（避免时间线挖黑洞）**：
   - 遇系统调度抖动或偶发丢子话题时照常落盘真实帧，同时打上 4 个质量字段：
     - `frame_span_ms`（12 路拼包跨度，默认阈 `> 2.0 ms`）
     - `period_jitter_ms`（帧间周期偏差 `|dt - T_exp|`，默认阈 `> max(2.0 ms, 20% × T_exp)`）
     - `sample_error_ms`（可选降频模式距理想采样点偏差，默认阈 `> 1.5 ms`；透传模式恒为 `0.0`）
     - `timing_over_threshold`（总超差警示标签；注意 `gravity_comp_valid=false` **不**会触发该标签）
   - **2.0 ms 抖动下限的实测依据**：在 Jetson Orin Nano（非实时 Ubuntu 22.04）实测 400 轮干净 200Hz 数据，`frame_span_ms` p99=`1.04ms`，而 `period_jitter_ms` 为 p50=`0.11ms`、p95=`1.26ms`、p99=`1.45ms`。若硬卡 `20% × 5ms = 1.0ms`，约 10% 的健康帧会被误报；加入 `min_period_jitter_ms = 2.0ms` 下限后，健康运行误报率降到 `< 0.5%`（实测 `1/400`），且能抓出所有 `> 2.0 ms` 的真卡顿。

### 决策 5：末端姿态统一使用「控制器原生四元数」，不用欧拉角
- **原因**：`rm_driver.cpp` 直接从控制器取得原生四元数 `data.waypoint.quaternion` 发布到 `/rm_driver/udp_arm_position`。本项目吸盘、夹爪、螺丝刀大量处于垂直朝下姿态，极易落入欧拉角俯仰 $\pm 90^\circ$ 万向锁奇异区；四元数无奇异点，且可直接用于重力补偿旋转矩阵计算与离线 SLERP 插值。

### 决策 6：六维力「三元组同时记录」+ 上位机手动离线两步 LLS 重力补偿
- **原因**：
  1. 控制器自带的 `rm_set_force_sensor` 只存**一套**负载参数且未暴露 ROS 2 标定服务，无法适应 3 种重量不同的快换工具；
  2. 因此我们在 `/synced_robot_state` 同时保留 `raw_six_force`（原始）、`zero_six_force`（控制器清零）+ `force_coordinate`（0/1/2），以及上位机计算的 `compensated_six_force`；
  3. **必须手工安全触发**：每种工具（`empty_quicklink`、`suction_evs01`、`gripper_90d`、`screwdriver`）的负载不变，在确认周边安全后手动运行一次 `gravity_calibration`（8 姿态静态采样 + 两步线性最小二乘求解 12 参数 + 条件数与残差检查），合格后写入 `gravity_comp_params.yaml` 并自动退出；作业时换完工具只需调纯软件服务 `/robot_state_aggregator/set_tool_profile` 毫秒级切换参数（**绝不在换工具时自动执行大角度翻转动作**）。
  4. **硬件复核提示**：传感器法兰下方所有刚体（快换主副端 + 转接座 + 工具头）均会被一并等效补偿；接装时若将 D435i 相机支架装在六维力传感器下方，它也会被一并补偿（但需保证相机线缆拖拽力可控）。

### 决策 7：相机默认关闭深度图，开启时保留同源时间戳
- **原因**：两台 RealSense 走 `640×480 @ 30Hz` 仅 RGB 带宽约 **55 MB/s**（~3.3 GB/分钟）；若双开深度流将升至 **92 MB/s**，容易挤占 Jetson USB 3.0 带宽并迅速耗尽磁盘。因此默认 `enable_depth:=false`（同时关闭点云 `pointcloud.enable:=false`），需要深度图时在 Launch 或 `/data_recorder/control` 请求中传 `include_depth: true` 即可自动录制带同源 ROS 时间戳的 `aligned_depth_to_color`。

### 决策 8：社区开源代码审计结论（为什么不直接用现成数采库）
- 详见 [community_audit_and_reuse_plan.md](./community_audit_and_reuse_plan.md)：
  - `UCLA-Robot-Intelligence-Lab/realman-env`：存在填 `0.0` / 塞全黑假图 / 断流复写旧帧、开深度流却不用、双相机串行阻塞等工程实坑；
  - `FlagOpen/RoboCOIN`：不走 ROS 2、机械臂用阻塞 TCP 轮询（非 200Hz UDP）、用欧拉角、无六维力、且 IK 报错未拦截；
  - `Humble2Full/realman-ros2-platform`：无连续录包模块，双相机默认全开深度+对齐+点云；
  - 因此保留我们自研的 `rm_data_recorder` 为主力，未开发模块则按复用清单借力现有生态。

---

## 5. 交接后下一步行动清单

### 5.1 阶段 B：接入真实机械臂与双相机首测（优先级最高）
1. **核对网段与驱动 IP**：确认 Jetson 有线网卡 IP 与 `config/rm_65_driver_config.yaml` 中的 `udp_ip` 一致（默认 `192.168.1.10`），RM65-6F 默认 `192.168.1.18`。
2. **确认 `arm_type`**：按控制器版本确认是 `65-6f`（四代 > 1.0.5）还是 `65-6fb`（三代或旧四代）。
3. **实测六维力量纲（关键未知项）**：连机后 `ros2 topic echo /synced_robot_state --field raw_six_force`，用 1 kg 级轻压对比读数，确认底层上报的是 `N / N·m` 还是 `0.001 N / 0.001 N·m`；若为毫牛级，确定是否在协议文档或换算系数中统一。
4. **绑定双相机序列号**：插上 D435i 与 D455（确保 USB 3.0 口），运行 `rs-enumerate-devices | grep -E "Name|Serial Number"` 获取 `serial_no`，填入启动参数或 `recorder_config.yaml`。
5. **3 分钟真机联合稳定性验证**：200Hz 驱动 + 双相机 `640×480@30Hz` 连续录制 3 分钟，确认 `/data_recorder/status` 无掉线/时钟偏移告警；若 CPU 负载偏高，启动时直接传 `udp_cycle_ms:=10` 降为 100Hz。
6. **手动标定 4 套重力补偿参数**：在台面上方核实 `config/gravity_calib_poses.yaml` 的 8 个关节角无碰撞后，分别对空载快换、吸盘、夹爪、螺丝刀各跑一次 `gravity_calibration`。

### 5.2 硬件资料提取进展与剩余待核实清单（详情见 `docs/rm_tool_manager_and_hardware_guide.md`）
1. **已全部提取固化的 3 套资料**：
   - **朝闻道 QuickLink L2**：已提取 V1.0/V1.1 完整 Modbus 协议、`7pin` 航插/`XT30PB`（`3A` 额定/`3.6A` 峰值）/`10pin` 扩展 IO（`5A/pin`）线序、厚 `71mm`、重 `0.551kg`。
   - **钧舵 EVS01 电动吸盘**：已提取 V1.1 完整 Modbus 协议、`EvsClawControl_01` SDK 源码与 12 芯线序（出厂默认 `115200 8N1`、ID `9`）。
   - **知行 CTAG2F90-D 夹爪**：已提取外形尺寸（长 `205~222.5mm`、自重 `0.8kg`、`24V/1A`）、9 芯线序及 V1.1.1 通用临时区协议（`0x0100~0x0614`）；注意出厂默认 ID `1` 与快换冲突，**上机前必须单台改设为 ID `3`** 并用 1 分钟只读确认伺服版寄存器偏移。
2. **仅剩的待补/待测项**：
   - **定制电动螺丝刀（ESP32 方案已合并入 `rm_tool_manager`）**：`screw_fix` 分支已整合 `Esp32ScrewdriverDriver`、`esp32/esp32.ino` 与 Web UI 螺丝刀专页调试台；接真机前请逐项完成 `rm_screw_ws/src/rm_tool_manager/jetson_screw_proto.md` §7 的 7 项台架验证（触点极性/下拉、首颗双脉冲、扭力锁存、换孔循环、STOP/断链、挂载卸载顺序、串口参数），并核实动力电走独立电源。
   - **4 套装配体 `tcp_offset_xyz` 实测**：装好转接板、吸嘴与批头后，用游标卡尺测出真实末端长度并填入配置。

### 5.3 后续待开发的 3 个 ROS 2 功能包 + Gazebo
1. **`rm_tool_manager`（架构已定稿，待确认施工）**：按 `docs/rm_tool_manager_and_hardware_guide.md` 四层架构实现——单节点 Mutex 串口总线（`25ms` 间隔、`ParametersQoS()`、自动适配 v3/v4 多寄存器写法）+ 4 台设备真实协议/YAML 驱动 + 严禁带电热插拔状态机 + 换工具自动联动切换 `rm_data_recorder` 重力参数与 `rm_task_orchestrator` 工具长度偏置，并带 `mock` 虚拟 4 从站测试。
2. **`rm_spacemouse_teleop`**：**已完成（待真机手感微调）**——C++ KDL `rm_65_6f.urdf` 雅可比速度解算 → `/rm_driver/movej_canfd_cmd`（弧度，亦支持切 `movep_canfd`），含统一比例限位停机（不扯偏其他轴）、无万向锁、150ms 看门狗、使能键、Z 轴桌面软限位与一键采点。
3. **`rm_task_orchestrator`**：轨迹重播（`trajectory_replayer`）、示教采点与 S 曲线/直线规划（`linear_scurve` SVD-DLS）、`tcp_offset_xyz` 工具长度防撞约束 A 及自动高空门形避障约束 B 已完成并在 60 工况极压测试全过；**剩余待集成**：接入 `rm_tool_manager` 实现「吸盘取放工件 1 → 换夹爪放工件 2 → 换螺丝刀 12 孔打螺丝」全自动状态机、同步录包与 `bringup.launch.py`。
4. **Gazebo 仿真与三维模型**：汇总机械侧工装模型（如 `Master.STEP`）与 `rm_models` / `realsense2_description`；在向用户确认安装 Gazebo Fortress 依赖后，跑通仿真演示与离线 `BaseBagExporter` 实现。
5. **后期调参与服务启停 UI（新增规划需求）**：开发独立控制面板 UI，集中负责各模块服务启动/停止（`rm_data_recorder`、`rm_task_orchestrator`、`rm_spacemouse_teleop`、`rm_tool_manager`）与实时动态调参——重点包含**安全高度参数在线调节（`min_safe_z_m` 最低禁止下探高度、`safe_arch_z_m` 自动门形抬升高度）**、4 套末端工具长度 `tcp_offset_xyz` 与运动速度倍率。

---

## 6. 常用命令速查表

```bash
# 1. 加载环境（每次新开终端必须执行）
source /opt/ros/humble/setup.bash
source ~/Desktop/robot_arm/rm_screw_ws/install/setup.bash

# 2. 单独编译与单元测试
cd ~/Desktop/robot_arm/rm_screw_ws
colcon build --packages-select rm_screw_interfaces rm_data_recorder --parallel-workers 2
colcon test --packages-select rm_data_recorder --event-handlers console_direct+
colcon test-result --verbose

# 3. 无硬件运行 10 工况集成测试（使用临时目录，不污染 data_recording/）
python3 ~/Desktop/robot_arm/rm_screw_ws/src/rm_data_recorder/test/test_integration_folder_record.py
# （如需验证旧版 MCAP 模式：test_integration_mock_record.py，启动传 recorder_mode:=mcap）

# 4. 启动数据记录栈（200Hz 驱动 + 双相机 RGB + MCAP 1GB 分卷）
ros2 launch rm_data_recorder data_recorder.launch.py \
  enable_driver:=true udp_cycle_ms:=5 enable_cameras:=true enable_depth:=false

# 5. 控制录包启停与监控
ros2 service call /data_recorder/control rm_screw_interfaces/srv/RecordControl \
  "{start: true, session_name: 'test_01', include_depth: false}"
ros2 service call /data_recorder/control rm_screw_interfaces/srv/RecordControl \
  "{start: false, session_name: '', include_depth: false}"
ros2 topic echo /data_recorder/status

# 6. 运行时切换工具重力补偿参数 / 手动离线重力标定
ros2 service call /robot_state_aggregator/set_tool_profile \
  rm_screw_interfaces/srv/SetToolProfile "{tool_profile: 'screwdriver', reload_yaml: false}"
ros2 run rm_data_recorder gravity_calibration --ros-args -p tool_profile:=screwdriver

# 7. SpaceMouse 后台驱动（平时默认关闭；spacemouse launch 会自动拉起，未配免密时可手动启停）
sudo systemctl start spacenavd
sudo systemctl stop spacenavd
```

---

## 7. 工作区相关文档索引
- `~/Desktop/robot_arm_dev/README.md` — `dev` 开发分支工作区总入口导航
- `~/Desktop/robot_arm_dev/docs/PROJECT_SPEC_AND_RULES.md` — 原始项目需求、硬件安全红线与官方附件链接汇总
- `~/Desktop/robot_arm_dev/docs/rm_tool_manager_and_hardware_guide.md` — **末端机械组合、电气线序、3 款末端完整 Modbus-RTU 协议与 `rm_tool_manager` 架构设计手册**
- `~/Desktop/robot_arm_dev/docs/rm_data_recorder_dev_guide.md` — 数据记录模块详细接口、消息字段、参数与实测报告
- `~/Desktop/robot_arm_dev/docs/community_audit_and_reuse_plan.md` — 社区开源仓库源码级审计与后续复用清单
