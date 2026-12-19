# ESP32 螺丝刀控制器固件

`esp32.ino` 是 RM65-6F 螺丝刀下位机固件，由台架测试程序 `RelayBench.ino` 扩展而来。

## 硬件

| ESP32 引脚 | 方向 | 用途 |
| :---: | :---: | :--- |
| GPIO27 | 输出 | 继电器模块输入（高有效，不能直接驱动裸线圈），建议外加下拉电阻 |
| GPIO2 | 输入 | 螺丝刀扭力到位/蓝灯信号（高有效，`INPUT_PULLDOWN`） |
| GPIO0 | 输入 | BOOT 按键，本正式固件不响应 |

- USB 串口同时提供 5V 供电，波特率 `115200 8N1`；Jetson 连接后会发送 `STOP` 和 `PULSE` 命令同步状态与双脉冲参数（默认 35ms/100ms，命令范围 5~1000ms / 10~5000ms）
- 螺丝刀电机动力电仍使用独立外部电源，不经 ESP32/USB 取电；
- 接线前必须确认继电器触点常开/常闭与螺丝刀 START 线极性，确保复位/掉电为停止状态。

## 协议与时序

完整协议、状态机、`NEXT`/`ROTATE`/`STOP` 语义见上级目录的
[../jetson_screw_proto.md](../jetson_screw_proto.md)。

## Arduino 编译

- 开发板：ESP32 DevKit V1（经典 ESP32）
- 用 Arduino IDE 打开 `esp32.ino` 编译烧录即可；无需额外第三方库。
