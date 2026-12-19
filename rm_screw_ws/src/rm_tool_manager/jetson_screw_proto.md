# Jetson ↔ ESP32 螺丝刀控制协议（jetson_screw_proto）

> 适用包：`rm_tool_manager`  
> 适用分支：`screw_fix`  
> 正式固件：`esp32/esp32.ino`（由台架测试程序 `RelayBench.ino` 扩展而来）  
> 范围：**仅螺丝刀工具**。QuickLink 快换及其余工具的控制保持不变。

---

## 1. 控制边界

```text
QuickLink L2（快换）：
    Jetson ── rm_driver / 末端 RS485 Modbus-RTU ──> RM65 控制器 ──> QuickLink L2 (ID=1)
    lock / unlock / mount / unmount / power_on / power_off 完全沿用原逻辑，由 Jetson 直接控制。

螺丝刀：
    Jetson ── USB 串口（控制 + 供电）──> ESP32 ── GPIO27 继电器 ──> 螺丝刀 START
                                            └─ GPIO2 输入 <──── 螺丝刀扭力到位/蓝灯信号
```

- 螺丝刀**不再占用末端 RS485 总线**，原 Slave ID `4`（485 继电器）不再使用。
- ESP32 只负责螺丝刀 START 信号与扭力反馈，**不参与 QuickLink 快换控制**。
- 不做正反转控制：`supports_reverse = false`，`reverse` 动作返回不支持。
- ESP32 由 USB 串口线同时供电；Jetson 上电/ROS 节点重启时 ESP32 可能保持上次状态，因此 **Jetson 节点启动并连接串口后先发送 `STOP` 同步到安全状态**。

---

## 2. 硬件接口

| ESP32 引脚 | 方向 | 用途 | 说明 |
| :---: | :---: | :--- | :--- |
| `GPIO27` | 输出 | 继电器模块输入 | 高电平有效；**必须驱动继电器模块，不能直接驱动裸线圈**；建议外加下拉电阻，保证 ESP32 复位/上电时继电器断开 |
| `GPIO2` | 输入 | 扭力到位/蓝灯信号 | `INPUT_PULLDOWN`，高电平表示扭力到位；部分 DevKit V1 与板载 LED 共用，保持输入，不要配置为输出；外部信号若为 5V/24V 需电平转换 |
| `GPIO0` | 输入 | BOOT 按键 | 仅保留给台架测试模式；正式控制固件中禁止作为启动触发 |
| USB | — | 串口 + 5V 供电 | `115200 8N1`，换行分隔文本协议；Jetson 侧建议用 `/dev/serial/by-id/...` 固定设备名并配置权限/udev 规则 |

接线与上电前必须核对：

- 螺丝刀 START 两根线与继电器常开/常闭触点的关系；附件中的 “Opening START can feed a screw” 警告说明 **START 回路极性有反直觉风险**，正式接入前用万用表确认“失电/复位 = 停止”；
- 螺丝刀电机动力电仍必须走独立外部电源，不能从 RM65 末端 1.5A 电源口取电；
- ESP32 的 5V 由 USB 提供，继电器模块逻辑电源按模块规格供电；电机电源与逻辑电源/地线按电控规范处理；
- `GPIO2` 信号电平与极性以实际螺丝刀输出为准（本文按“高 = 扭力到位”编写）。

Jetson 侧环境备注（当前实机）：CH340 对应 USB `1a86:7523`；内核需要 `ch341` 模块（本机已编译安装并通过 `/etc/modules-load.d/esp32-ch341.conf` 自动加载）。同时已 mask `brltty-udev.service`/`brltty.service`，否则 braille 守护进程会占用该 USB 设备而不生成 `ttyUSB`。实际端口为 `/dev/ttyUSB0`，稳定软链接为 `/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0`，并已通过 udev 规则授予 `plugdev` 组读写权限。

---

## 3. 工具侧动作时序

### 3.1 首次上钉（每次挂载/复位后的第一颗）

```text
GPIO27:  __/‾‾\__/‾‾\________________________/‾‾‾‾‾‾‾‾‾‾‾...
           脉冲1  脉冲2     等待 Jetson 发 ROTATE     持续高，开始转动
         └── 双脉冲：螺丝刀自动上螺丝（上钉） ──┘
```

- 双脉冲默认参数为单脉冲 `35 ms`、两次脉冲之间 `100 ms`（即 `高-低-高`）；可在 YAML 的 `pulse_on_ms` / `pulse_gap_ms` 中修改，由 Jetson 在串口连接后通过 `PULSE` 命令下发给 ESP32；
- 双脉冲结束后 `GPIO27` 保持低电平，等待 Jetson 发送 `ROTATE`；
- Jetson 在 `NEXT` 完成后等待 `feed_to_rotate_delay_s`（默认 **1.0 s**，可配置），再发送 `ROTATE`；
- `ROTATE` 到达后 `GPIO27` 持续高电平，螺丝刀持续转动，机械臂此时下移开始打螺丝。

### 3.2 扭力到位与等待上移

```text
GPIO27:  ────────────────────────────────────────── 保持高电平
GPIO2:   ____________________/‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾ 扭力到位（锁存）
螺丝刀：  持续转动 ────────── 自动停止
```

- 维持 `GPIO27` 高电平期间，螺丝刀扭力达标后自动停止；
- `GPIO2` 收到高电平（对应台架 ino 中蓝灯亮）后，ESP32 **锁存**该事件；
- ESP32 **不会自动拉低** `GPIO27`，也不会做扭力超时自动释放；
- Jetson 从 `/tool_manager/state` 看到扭力到位后，控制机械臂上移，并移动到下一个孔上方；
- **移动到下一个孔上方之后**，Jetson 才发送 `NEXT`。

### 3.3 后续每颗螺丝（`NEXT` + `ROTATE`）

```text
机械臂已上移并移动到下一孔上方：
GPIO27:  ‾‾‾‾‾‾‾‾\________________________/‾‾‾‾‾‾‾‾‾‾‾‾...
           当前高   NEXT：断开信号，触发     ROTATE：持续高
                  自动上螺丝（送钉）        开始下一颗转动
          └──── 低电平保持，等待 Jetson 控制的时间 ────┘
```

- `NEXT` 在扭力已到位状态下将 `GPIO27` 拉低，触发螺丝刀自动上螺丝；
- `GPIO27` 保持低电平，直到 Jetson 等待完 `feed_to_rotate_delay_s` 后发送 `ROTATE`；
- `ROTATE` 将 `GPIO27` 再次拉高并保持，进入下一颗螺丝的转动；
- 重复：保持高 → 扭力到位 → 等待上移/移动到下一孔上方 → `NEXT` → 等待 → `ROTATE`。

### 3.4 关键安全约定

- **扭力未到位时拉低 `GPIO27` 不会送钉**，因此转动未完成时执行 `STOP` / 链路异常拉低是安全的（只停转，不送钉）。
- **扭力到位后拉低 `GPIO27` 会触发自动上钉**，所以在等待上移/换孔期间不得无故拉低；`STOP` 应在安全位置使用。
- 扭力信号无超时：`GPIO27` 维持高直到收到 `NEXT`（换孔后）或 `STOP`，不做“扭力超时自动释放”。
- `feed_to_rotate_delay_s` 完全在 **Jetson 侧** 控制，默认 `1.0 s`，可在 `tools_modbus.yaml` / ROS 参数中修改；ESP32 固件不内置上钉→转动延时。
- `START`、双脉冲、上钉等动作的“上钉与转动之间的所有等待”均由 Jetson 控制；ESP32 只执行即时的 `NEXT` / `ROTATE` / `STOP` 动作。

---

## 4. ESP32 侧状态机（约定）

```text
BOOT
 └─ GPIO27 输出低；等待扭力为低且稳定 1s → WAIT_NEXT（第一颗，待双脉冲）

WAIT_NEXT（第一颗待上钉，继电器低）
 └─ 收到 NEXT：执行双脉冲（35ms/100ms/35ms）→ 继电器回到低 → WAIT_ROTATE

WAIT_ROTATE（已完成上钉，等待转动）
 └─ 收到 ROTATE：GPIO27 持续高 → RUNNING

RUNNING（持续高，转动中）
 ├─ GPIO2 上升沿 → 锁存扭力到位 → TORQUE_LATCHED（GPIO27 保持高）
 ├─ 收到 NEXT → 拒绝（扭力未到位不得送钉）
 └─ 收到 STOP → GPIO27 低，清锁存 → WAIT_NEXT

TORQUE_LATCHED（扭力已到位，等待换孔后 NEXT）
 ├─ 收到 NEXT：GPIO27 拉低，触发自动上钉 → WAIT_ROTATE
 └─ 收到 STOP：GPIO27 低，清锁存 → WAIT_NEXT
```

- 任意状态收到 `STOP`：立即拉低 `GPIO27`，清除扭力锁存，回到 `WAIT_NEXT`（下一次 `NEXT` 重新执行首颗双脉冲）。
- `NEXT` 在 `TORQUE_LATCHED` 之后**不重复双脉冲**，只通过拉低 `GPIO27` 触发自动上钉。
- `ROTATE` 只能在 `WAIT_ROTATE` 状态接受；其他状态返回错误。
- 扭力到位后继电器保持高电平，直到 `NEXT` 或 `STOP`；ESP32 不做自动释放。
- 正式固件中禁用 BOOT 按键触发；BOOT 仅用于台架测试模式。

---

## 5. 串口协议

### 5.1 帧格式

- 物理层：USB CDC/UART，`115200 8N1`；
- 编码：ASCII，行结束符 `\n`（兼容 `\r\n`）；
- 每个命令带单调递增 `seq`，ESP32 回复对应 `ACK <seq>`；
- 超时建议 `300 ms`，重发最多 2 次；重复 `seq` 需幂等处理；
- 状态遥测建议 5 Hz 上报，或状态变化时立即上报 `STATE`/`EVT`。

### 5.2 命令（Jetson → ESP32）

```text
PING   <seq>                # 心跳/链路检测
NEXT   <seq>                # 上钉标志：首颗双脉冲；扭力到位后拉低触发自动上钉
ROTATE <seq>                # 转动标志：GPIO27 持续高电平，开始转动
STOP   <seq>                # 立即拉低 GPIO27，清除扭力锁存和首颗状态
STATUS <seq>                # 查询完整状态
PULSE  <seq> <on_ms> <gap_ms>  # 设置双脉冲单次宽度/两次间隔（5~1000ms / 10~5000ms）
```

### 5.3 应答/遥测（ESP32 → Jetson）

```text
ACK   <seq> OK  phase=<PHASE> relay=<0/1> torque=<0/1>
ACK   <seq> ERR <code> <说明>
STATE <uptime_ms> phase=<PHASE> relay=<0/1> torque=<0/1>
EVT   <kind> <detail>
```

`PHASE` 取值：`BOOT` / `WAIT_NEXT` / `WAIT_ROTATE` / `RUNNING` / `TORQUE_LATCHED` / `FAULT`。

### 5.4 语义表

| 命令 | 允许状态 | 动作 | 结果状态 |
| :--- | :--- | :--- | :--- |
| `NEXT` | `WAIT_NEXT` | 双脉冲上钉（35ms 高/100ms 低/35ms 高），继电器回低 | `WAIT_ROTATE` |
| `NEXT` | `TORQUE_LATCHED` | 拉低 GPIO27，触发自动上钉 | `WAIT_ROTATE` |
| `ROTATE` | `WAIT_ROTATE` | GPIO27 持续高 | `RUNNING` |
| `STOP` | 任意 | GPIO27 拉低，清扭力锁存和首颗状态 | `WAIT_NEXT` |
| `PULSE` | 任意 | 设置双脉冲参数；范围 `on_ms=5~1000`、`gap_ms=10~5000`，超范围返回 `E_RANGE` | 状态不变 |
| `NEXT`（其他状态） | — | 拒绝，返回 `ERR` | 不变 |
| `ROTATE`（其他状态） | — | 拒绝，返回 `ERR` | 不变 |

### 5.5 心跳与链路丢失

- Jetson 驱动以约 5~8 Hz 发送 `PING`，ESP32 回复 `STATE`；
- `RUNNING`（扭力未到位）期间链路丢失：ESP32 拉低 `GPIO27`，不送钉，只停转，并进入 `FAULT`（需要 `STOP` 复位）；
- `TORQUE_LATCHED` 期间链路丢失：保持 `GPIO27` 高电平，避免误触发自动上钉；标记链路故障，主机命令恢复后清除该标记，状态仍保持 `TORQUE_LATCHED`，按正常流程等待 `NEXT`；
- 若 USB 完全断电，ESP32 掉电，继电器由硬件下拉回到断开状态；因此硬件下拉和触点极性必须在台架上验证。

---

## 6. Jetson 侧 `rm_tool_manager` 映射（实现约定）

### 6.1 控制动作

`/tool_manager/control`（`ToolControl.srv`）的 `screwdriver` 控制建议映射：

- `action=next`：发送 `NEXT`，等待 ACK；随后 Jetson 在 `ToolManagerNode` 内部等待 `feed_to_rotate_delay_s`（默认 `1.0 s`），再自动发送 `ROTATE` 并返回；
- `action=rotate`：仅作为底层调试动作，发送 `ROTATE`（持续高，开始转动），等待 ACK；
- `action=stop`：发送 `STOP`，等待继电器断开确认；
- `action=status`：查询 ESP32 状态；
- `action=start`：ESP32 后端下作为 `next` 的兼容别名；旧 Modbus 后端保持原 `start` 语义；
- `action=reverse`：ESP32 后端不支持；旧 Modbus 后端保持原语义。

`feed_to_rotate_delay_s` 完全由 Jetson 节点消费，ESP32 固件不内置该延时。

### 6.2 配置建议

```yaml
screwdriver:
  backend: "auto"                  # auto：mock 总线用旧模拟继电器，真实总线用 ESP32
  supports_reverse: false
  serial_port: "/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0"
  baudrate: 115200
  feed_to_rotate_delay_s: 1.0      # Jetson 侧控制：上钉完成 -> ROTATE 的等待
  pulse_on_ms: 35                  # 双脉冲单次脉宽；Jetson 连接后用 PULSE 命令下发
  pulse_gap_ms: 100                # 双脉冲间隔；Jetson 连接后用 PULSE 命令下发
  heartbeat_hz: 8.0
  command_timeout_ms: 300
  command_retries: 2
  link_timeout_ms: 500
```

### 6.3 状态输出

建议在 `ToolSystemState.msg` 增加：

- `string screwdriver_phase`（`WAIT_NEXT` / `WAIT_ROTATE` / `RUNNING` / `TORQUE_LATCHED` / `OFFLINE` 等）；
- `bool screwdriver_torque`（扭力到位锁存）；
- `bool screwdriver_link_ok`（ESP32 串口链路状态）。

语义：

- `screwdriver_running`：螺丝刀正在转动（`RUNNING` 状态）；
- `screwdriver_torque`：扭力到位锁存，供机械臂流程判定“可以上移”；
- 扭力到位后到收到 `NEXT` 前，继电器仍为高，但 `screwdriver_running=false`。

### 6.4 机械臂流程接口

```text
1. 首孔：Jetson 调 /tool_manager/control (screwdriver, next)
         → 节点内部 NEXT → 等待 feed_to_rotate_delay_s → ROTATE → 返回
         → 机械臂下移打螺丝
2. 轮询 /tool_manager/state 直到 screwdriver_torque=true
3. 机械臂上移，并移动到下一个孔上方
4. Jetson 再次调用 (screwdriver, next) → 上钉 → 等待 → ROTATE → 返回
5. 重复 2~4；最后一颗完成后按安全位置 STOP / 上移
```

`next` 的调用时机是“机械臂已经移动到下一个孔上方”，而不是刚抬起时。

### 6.5 快换挂载/卸载联动

QuickLink 的锁紧、上电、断电、解锁动作仍由原来的 `QuickLinkL2Driver` / `rm_driver` 直接控制，ESP32 不参与；只增加螺丝刀安全前置条件：

- **挂载螺丝刀前**：Jetson 先发送 `STOP` 并确认继电器断开，再按原流程锁紧 QuickLink、开启工具侧电源；工具上电后重置 ESP32 为“首颗待双脉冲”状态；
- **卸载螺丝刀前**：Jetson 必须先发送 `STOP` 并收到继电器断开确认，再按原流程执行 QuickLink 断电、解锁；
- ESP32 失联或无法确认继电器断开时，建议拒绝卸载/挂载并报故障，避免带着未知继电器状态拆装；
- `quicklink power_off` / `power_on` 涉及螺丝刀时同样先确认 `STOP`。

---

## 7. 台架验证清单

1. **断电验证**：万用表确认 GPIO27 上电/复位/掉电时继电器默认断开，确认触点常开/常闭与 START 极性。
2. **首颗双脉冲**：仅发送 `NEXT` + 延时 + `ROTATE`，示波器/逻辑分析仪测量 35ms 脉宽、100ms 间隔和持续高信号。
3. **扭力反应**：转动中触发扭力，确认螺丝刀自动停止、GPIO2 锁存高、GPIO27 仍保持高。
4. **换孔循环**：模拟上位机发 `NEXT`（拉低送钉）→ 1s → `ROTATE`，连续验证 3 个循环后再接机械臂做 12 孔。
5. **STOP/断链**：扭力未到位时拉低应停转不送钉；扭力到位后拉低会送钉，确认安全位置后再执行。
6. **挂载/卸载顺序**：确认先 `STOP` 确认继电器断开，再执行原有 QuickLink 断电/解锁流程。
7. **串口参数**：`115200 8N1`、`seq` 应答、心跳、Jetson 节点重启后先 `STOP` 同步。
