# RM65-6F 多末端打螺丝项目 — 跨设备接续总摘要 (`conversation_summary`)

> **用途说明**：本目录用于在更换电脑/重开 AI 会话时直接恢复全部关键上下文（`conversation_summary/` **不推 GitHub**，仅保存在 Jetson 本地未跟踪目录及 Windows Google Drive 云同步目录）。新会话接手时请先通读本文件，再按需查阅同目录下的 5 份核心工程手册。

---

## 0. 接续铁律（严禁违背）

1. **双 Worktree 与分支隔离**：
   - **我们的开发目录**：`~/Desktop/robot_arm_dev`（分支 **`dev`** → 远程 `origin/dev`）—— 全部代码、编译、测试均只能在此进行。
   - **队友目录（禁区）**：`~/Desktop/robot_arm`（分支 `rs485`，停在 `f515655` 干净未动）—— **严禁**改动该目录、`main`、`rs485` 或 `ros2_rm_robot/` 官方驱动源码。
2. **先商定，再动手**：任何实质性改代码/推 Git 前，先说明方案并经用户确认；`conversation_summary/` 保持本地未跟踪，不推 GitHub。
3. **零假数据原则**：缺失或离线浮点遥测一律填 `NaN`（JSON 中序列化为 `null`）并置 `*_valid = false`，绝不用 `0.0` 冒充。
4. **Jetson 环境保护**：编译必须加 `--parallel-workers 2`（7.4 GiB 统一内存）；保护宿主机 PX4 `gz-harmonic`；`spacenavd` 默认关闭自启（用时手动启动）；C++ 节点不链接 `cv_bridge`；绝不打印密码或 SSH 私钥。
5. **1:1 仿真与时钟解耦**：任何离线/浏览器演示须 1:1 复刻 Jetson C++ 算法并解耦物理时间与计算耗时；客户端演示文件上传 GitHub 时固定覆盖 `online_demo.html`。

---

## 1. 环境与 Git 状态快照（2026-12-19）

- **部署主机**：NVIDIA Jetson Orin Nano Super（`aarch64` / Ubuntu 22.04.5 LTS / 原生 ROS 2 Humble / 7.4 GiB RAM + 3.7 GiB Swap / ~171.4 GiB 可用 NVMe）。
- **免密 SSH**：`ssh -o BatchMode=yes jetson.local`（用户 `dong`）。
- **GitHub 仓库**：`git@github.com:W-dongdong/rm65-multi-tool.git`（https://github.com/W-dongdong/rm65-multi-tool）
  - **`origin/dev` 最新提交：`79e435d`**（`rm_debug_ui` + `rm_spacemouse_teleop` 实时热调）；
  - 关键里程碑：`e362a5d`（`rm_tool_manager` + 统一 `ToolControl.srv` + 硬件协议手册）、`846755f`（`online_demo.html` 解耦交互工作台）；
  - **`origin/main` 与 `rs485`**：`f515655`（队友暂无新提交或新分支）。
- **Windows 云端资料目录**：`C:/Users/Dong/Desktop/Google Drive Folder/robot arm/`（含甲方 PDF、`Master.STEP`、QuickLink L2 完整网页手册、钧舵吸盘资料/SDK、知行 3 份官方 PDF、`client_progress_demo.html` 及本 `conversation_summary/` 镜像）。

---

## 2. 已完成并验证的软件模块（48 / 48 测试全部 PASS）

> **当前整体判断**：真机联调所需的底层软件与调试台已 **100% 就绪**；全工作区累计 **48 tests, 0 errors, 0 failures, 0 skipped**。

| 功能包 | 职责与核心特性 | 测试结果 |
| :--- | :--- | :---: |
| **`rm_screw_interfaces`** | 公共接口包：`SyncedRobotState.msg`、`RecorderStatus.msg`、`ToolSystemState.msg`；**3 个扁平 `.srv`**（`RecordControl.srv` 数据录制开关、`SetToolProfile.srv` 重力补偿工具切换、合并后的统一工具服务 **`ToolControl.srv`**） | 编译 0 警告 |
| **`rm_data_recorder`** | 独立订阅 + 原生时间戳扁平直写 `data_recording/<YYYY-MM-DD_HH-MM-SS>/<stream>_data.csv` + 双相机图序列（保留 MCAP 模式）；六维力三元组记录 + 手动离线 8 点 LLS 重力补偿 | **11 / 11 PASS** |
| **`rm_spacemouse_teleop`** | C++ KDL 精确 $J^{-1}$ 雅可比解算 → `/rm_driver/movej_canfd_cmd`；6 轴等比限位缩放、位置/姿态锁、150ms 看门狗、死区+指数曲线+非对称滤波、Z 软限位；**已新增 13 项 ROS 2 实时热调参数**（`speed_scale`, `max_linear_vel_m_s`, `max_angular_vel_rad_s`, `deadzone`, `curve_exponent`, `alpha_up`, `alpha_down`, `min_z_m`, `control_frame`, `require_deadman`, `watchdog_timeout_ms`, `axis_signs`, `tcp_offset_xyz`）。*注：`sigma_min <= 0.015` 6 轴锁停按用户要求保持原样。* | **6 / 6 PASS** |
| **`rm_task_orchestrator`** | 扁平 `trajectories_recording/` 配方目录；Ruckig S 曲线 + `linear_scurve`（SVD-DLS + SLERP）；计入 `tcp_offset_xyz` 的安全高度约束 A（`min_safe_z_m`）+ 自动门形抬升约束 B（`safe_arch_z_m`）；`/trajectory_replayer/replay_control`（起点偏差 >0.005 rad 自动 S 曲线引入） | **7/7 GTest + 60 压测 + 10/10 50Hz PASS** |
| **`rm_tool_manager`** | **C++17 三层架构**：唯一 `bus_mutex_` + `≥25 ms` 帧间隔 + 300ms 超时重试 + CRC16；3 后端（`rm_driver` 兼容 v4 字数组 / v3 字节拆分 & `ParametersQoS()` + 脏回包丢弃、`serial_rtu` USB-485 备用、`mock` 虚拟 4 从站）；4 设备驱动（QuickLink V1.0/V1.1、EVS01、CTAG2F90-D、螺丝刀继电器看门狗）；**唯一调度服务 `/tool_manager/control`（`ToolControl.srv`）** + `/tool_manager/state`；防带电热插拔、仅轮询在线工具、换刀自动同步重力补偿与 `tcp_offset_xyz` | **12 / 12 PASS** |
| **`rm_debug_ui`** | **零依赖离线 Web 调试控制台**（Python 标准库 `ThreadingHTTPServer` + ~5.5Hz SSE + `rclpy`，**无 pip/apt 依赖、无外网 CDN**）：① 顶部常驻状态灯 + 红色【急停 STOP】；② 5 模块进程组一键启停与日志查看；③ SpaceMouse 手感热调（3 档预设、SVG 响应曲线、6 轴翻转、实时偏移条）+ 轨迹安全高度/TCP 热调 + 原子写回 YAML；④ `/tool_manager/control` 快换与 4 工具调试（卸载二次确认）；⑤ 轨迹示教与倍速回放；⑥ `data_recording/` 启停、4 工具重力标定表、6 关节与**原始六维力 vs 去重净力**并排对比；⑦ 底部折叠实时日志 | **4 / 4 pytest PASS**（含真实 C++ 节点全栈联调） |
| **`online_demo.html`** | 客户汇报离线交互工作台（已推 `origin/dev:online_demo.html`）：500Hz 物理 / 50Hz 算法时钟解耦，1:1 复刻 Jetson 算法 | 已交付 |

---

## 3. 硬件拓扑、RS485 协议要点与现场必带线材

### 3.1 硬件与总线结论（详见 `rm_tool_manager_and_hardware_guide.md`）
- **无需 ESP32**：统一走 **RM65-6F 控制器末端 RS485 主站**（网线连 Jetson ↔ 机械臂控制器 → 内部穿线到末端 6 芯航插 `24V + 485A/B`）。
- **QuickLink L2 接线红线**：7pin 航插走 Modbus **只接 4 根**——**红(`24V+`)、黑(`24V-`)、蓝(`485A`)、绿(`485B`)**；**白(`Mode IO`)、黄(`Ctrl IO`)、褐(`GND`) 严禁连接**。工具侧 `XT30PB` 额定 `3A`（峰值 `3.6A`）。
- **大电流螺丝刀供电**：动力电严禁直取机械臂末端 1.5A 口；接**外部独立 DC 24V（≥5A，建议 10A）电源**，推荐经快换外侧 **10pin 扩展 IO 模块（5A/针）** 透传。
- **RS485 参数**：统一 **`115200 bps, 8N1`**，最小帧间隔 **`≥25 ms`**（满足钧舵 >20ms 硬要求）。
- **站号规划**：
  - QuickLink L2 = **`1`**（默认）
  - 钧舵 EVS01 吸盘 = **`9`**（出厂默认，不冲突；每次快换上电**必须重发 `rACT=1`**；轮询周期必须 **`< 1s`** 防 `commOverTim`；压差 `kPa = gPO - 100`）
  - 知行 CTAG2F90-D 夹爪 = **`3`**（⚠️ **出厂默认 `1` 会与快换撞号，上机前必须先单独离线改为 `3`**）
  - 螺丝刀 485 继电器 = **`4`**（YAML 占位，待确认型号/线圈地址）

### 3.2 去现场上真机必带线材与小工具
1. **千兆网线（Cat5e/Cat6）** ×1（Jetson ↔ RM65 控制器）+ **建议多带 5 口小交换机或 USB 转千兆网口**（防止笔记本无法同时 SSH 连 Jetson）。
2. **USB 转 RS485 模块（必带）+ 3 芯屏蔽线 ≥2m**：离线把夹爪站号 `1→3`、继电器改站号 `4 / 115200`，以及现场切换 `serial_rtu` 排障。
3. **RM65 6 芯 ↔ QuickLink 7pin（4 线）** + **`XT30PB` 线 ×3 套** + **外置 24V ≥5A 电源及 10pin 扩展 IO 线**。
4. **USB 3.2 Type-C 转 Type-A 数据线 ×2**（D435i + D455，须 5Gbps 数据线，分插 Jetson 不同 USB 口）+ **SpaceMouse Compact** + Jetson 电源/HDMI 备用。
5. **排障 5 件套**：万用表（上电前必量极性与短路）、WAGO 端子/热缩管、精密螺丝刀、游标卡尺（量 4 套 `tcp_offset_xyz`）、120 Ω 终端电阻。

---

## 4. 剩余待办与硬件缺口

### 硬件/资料缺口（软件均已 YAML 参数化，核对后填表即可）
1. 定制螺丝刀 485 继电器具体型号、寄存器表（是否支持正反转与扭矩/电流反馈）及 10pin 独立供电核实。
2. 知行 `CTAG2F90-D` 离线改站号 `1→3`，上机 1 分钟只读核对 `0x0105 / 0x0609 / 0x0604`。
3. 装好后游标卡尺实测 4 套 `tcp_offset_xyz` 填入 `tools_modbus.yaml`，并安全执行 8 点手动重力标定。
4. 实机首测确认 RM65 六维力单位量纲（`N/Nm` vs `0.001`）与绑定 D435i + D455 序列号。

### 软件可选收尾（Gazebo 用户已确认可不做）
- 顶层 12 孔全自动工艺串联状态机 + `bringup.launch.py`（拿到真实示教点位后把 `rm_task_orchestrator` + `/tool_manager/control` + `/data_recorder/control` 串成一键流水线）。

---

## 5. 快速启动命令速查

```bash
# 启动零依赖 Web 调试控制台（浏览器打开 http://jetson.local:8088）
cd ~/Desktop/robot_arm_dev/rm_screw_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch rm_debug_ui debug_ui.launch.py
```

---

## 6. 本目录附带文件索引

| 文件名 | 内容说明 |
| :--- | :--- |
| `conversation_summary.md` | **本总摘要（跨设备/新会话首选入口，不同步到 GitHub）** |
| `HANDOVER_GUIDE.md` | 项目全貌、Jetson 环境与边界、8 项核心技术决策、真机首测清单 |
| `PROJECT_SPEC_AND_RULES.md` | 甲方原始交付要求、硬件安全红线、官方参考链接 |
| `rm_tool_manager_and_hardware_guide.md` | 末端机械组合、线序引脚、3 款设备 Modbus-RTU 协议与驱动架构 |
| `rm_data_recorder_dev_guide.md` | 扁平数据录制、`ToolSystemState` 与离线 LLS 重力补偿手册 |
| `community_audit_and_reuse_plan.md` | 社区开源仓库源码审计与模块复用清单 |
