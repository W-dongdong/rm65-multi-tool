# 项目原始需求、架构约束与硬件安全红线（汇总备忘）

> 本文档汇总自项目原始需求文档（机械臂打螺丝项目 PDF）及初始工程约束规范，确保交接后脱离本地原文档也能独立查阅全部原始要求。

---

## 1. 项目内容与交付要求

### 1.1 项目内容
以 **睿尔曼 RM65-6F** 机械臂配合 **1 个钧舵 JODELLEVS01 吸盘**、**1 个知行机器人 CTAG2F90-D 夹爪**、**1 个定制电动螺丝刀**，配合 **朝闻道 QuickLink 快拆模组头（L2）** 进行打螺丝演示操作。

### 1.2 交付要求（5 项）
1. **轨迹重播流程**：
   - 取放摆放工件 1（吸盘）；
   - 换夹爪摆放工件 2；
   - 换螺丝刀打 12 个螺丝孔（阵列钻孔板）。
2. **多模态同步记录**：视觉（Intel D435i + D455）和各末端与机械臂运动数据同步记录。
3. **遥操作控制**：机械臂末端可以通过 **3Dconnexion SpaceMouse Compact** 操控。
4. **二次开发代码**：提供 ROS 2 源代码、Gazebo 模拟机械臂及末端演示、开发环境/依赖库/版本配置说明文档。
5. **三维几何模型**：提供机械臂、末端执行器、视觉设备、实验台架、工装及装配工件等主要物件的三维几何模型。

---

## 2. 硬件与软件环境约束

1. **上位机架构**：部署主机为 **NVIDIA Jetson Orin Nano（`aarch64` / Ubuntu 22.04）**，原生使用 **ROS 2 Humble**（仅老款 Ubuntu 18.04 Jetson Nano 才需 Docker）。
2. **分布式控制**：所有 ROS 2 功能包运行在 Jetson 上，通过以太网（默认 `192.168.1.18:8080`）与 RM65-6F 通信。**绝对不要**尝试往机械臂内部控制器交叉编译或烧录程序。
3. **视觉解耦**：Intel RealSense 相机节点（D435i + D455）与 `rm_driver` 平级解耦，不要把图像数据喂给 `rm_driver`。
4. **工程隔离红线**：所有新增代码、文档、配置文件与录包数据必须放在 `~/Desktop/robot_arm/` 下，不触碰工作区以外的文件。

---

## 3. 硬件安全红线（后续开发 `rm_tool_manager` / `rm_spacemouse_teleop` 必须严格遵守）

1. **严禁带电热插拔（快换防呆时序）**：
   - 快换模块（朝闻道 QuickLink L2）负责控制下方工具侧的 24V 供电。
   - **卸载工具前**：关闭 QuickLink 工具侧 24V 电源 → 读回状态寄存器确认已断电 → 发送机械解锁指令 → 确认解锁后抬臂。
   - **挂载工具后**：发送机械锁紧指令 → 读回状态寄存器确认已锁紧 → 开启工具侧 24V 电源 → 延时 `0.5~1.5s` 后再初始化新工具。
   - **禁止断错电**：换工具期间绝对不能关闭 RM65-6F 机械臂末端法兰自带的 24V 输出，否则快换头自身会断电无法动作。
2. **RS485 总线互斥锁**：
   - 快换（真机实测 **Slave ID `83`**，固件 `0x010B`）、吸盘（出厂默认 ID `9`）、夹爪（出厂默认 `1`，**上机前必改 ID `3`**）共用机械臂末端同一条 RS485（Modbus-RTU，统一 **`115200, 8N1`**，帧间隔 **`>= 25 ms`**）总线；**定制电动螺丝刀已改走 Jetson USB 串口 → ESP32（`GPIO27`/`GPIO2`），原 Slave ID `4` 已弃用**。
   - **禁止**为不同末端启动多个独立串口驱动节点抢占总线；所有 Modbus 读写必须收口到统一节点（`tool_manager_node`），通过 `rm_driver` 的 Modbus 话题（严格使用 `rclcpp::ParametersQoS()`）串行收发并加**线程互斥锁（Mutex）**。详情见 `docs/rm_tool_manager_and_hardware_guide.md`。
3. **定制螺丝刀供电安全**：
   - 控制信号走 **Jetson USB 串口 → ESP32（`jetson_screw_proto.md`）**；**必须物理核实螺丝刀动力电走独立外部电源**，严防直接从 RM65 末端 1.5A 电源口或 ESP32/USB 取电导致烧毁（大功率动力线可经 QuickLink L2 外侧 `10pin` 扩展 IO 模块透传，单针耐流 `5A`、最高 `220V`）。
4. **SpaceMouse 遥操作防撞链**：
   - 任何映射到机械臂运动的代码必须完整包含：**看门狗超时急停（>150 ms 无消息速度归零）**、**安全使能键（Deadman Switch）**、**连续死区**、**指数微调曲线**、**非对称一阶低通滤波（加速平滑 $\alpha_{up}\approx 0.25$，松手快停 $\alpha_{down}\approx 0.7$）**、**硬速度限幅**与 **Z 轴桌面防撞软限位**。

---

## 4. 代码与数据规范

1. **绝不产生假数据**：不得用定时器重复发旧帧，不得用 `0.0` 冒充缺失传感器数据；缺失或未标定浮点值一律填 `NaN` 并标 `*_valid=false`，超差真实帧保留并打 `timing_over_threshold` 标签。
2. **寄存器占位规范**：尚未拿到真实 Modbus 寄存器表的设备，先用 `YAML` 配置或清晰标注 `TODO(register)` 占位，保证架构可编译、可单元测试。

---

## 5. 原资料附带参考链接

| 配件 | 参考链接 | 状态 |
| :--- | :--- | :--- |
| **朝闻道 QuickLink L2** | 产品选型：`https://alidocs.dingtalk.com/i/p/NE0VzgAErrZmJepPRBGvENVRJZYOWmDA`<br>网站：`https://www.taobotics.com/`<br>L2 手册：`https://alidocs.dingtalk.com/i/p/NE0VzgAErrZmJepPRBGvEOxwoORgYmDA` | **已提取 V1.0/V1.1 完整协议、7pin 航插/XT30PB/10pin 扩展 IO 线序及尺寸重量**（见 `docs/rm_tool_manager_and_hardware_guide.md`） |
| **睿尔曼 RM65-6F** | 官方参数：`https://develop.realman-robotics.com/robot/robotParameter/RM65OntologyParameters/`<br>ROS 2 驱动：`https://github.com/RealManRobot/ros2_rm_robot`（`humble` 分支） | 已拉取并编译（已核实 `rm_driver.cpp` 末端 6 芯航插与 v3/v4 Modbus 话题格式） |
| **知行 CTAG2F90-D** | 官方参数：`https://www.changingtek.com/service#pro3` | **已提取外形尺寸（205~222.5mm/0.8kg）、9 芯线序及 V1.1.1 通用协议（`0x0100~0x0614`）；上机前将 ID `1→3` 并 1 分钟只读核对伺服版寄存器** |
| **钧舵 JODELLEVS01** | 官方参数：`https://jodell.dongmao-drive.com/pdetail?id=11`<br>资料下载：`https://jodell.dongmao-drive.com/download.html` | **已提取完整协议、Python SDK（`EvsClawControl_01`）与 12 芯线序**（默认 `115200 8N1`，出厂 ID `9` 不撞号） |
| **SpaceMouse / D435i+D455 / 定制螺丝刀** | 原资料未提供链接 | 定制螺丝刀已切为 **Jetson USB ↔ ESP32** 方案（协议见 `rm_screw_ws/src/rm_tool_manager/jetson_screw_proto.md`，固件见 `esp32/esp32.ino`），仍须核查动力电走独立电源与触点极性 |
