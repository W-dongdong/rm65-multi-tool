/*
 * RM65-6F 螺丝刀 ESP32 下位机控制器
 *
 * 由原 RelayBench.ino 台架测试程序扩展而来，正式控制由 Jetson 通过
 * USB 串口（115200 8N1）发送行协议命令。
 *
 * 硬件：
 *   GPIO27 -> 继电器模块输入（高有效，不能直接驱动裸线圈）
 *   GPIO2  -> 螺丝刀扭力到位/蓝灯信号输入（高有效）
 *   GPIO0  -> BOOT 按键，仅台架使用；本正式固件不响应按键
 *
 * 控制要点：
 *   - GPIO27 拉低时若扭力尚未到位，不会送钉，只停转；
 *   - 首颗螺丝：NEXT 触发双脉冲上钉（35ms/100ms/35ms），随后保持低，
 *     等待 Jetson 发 ROTATE 才拉高持续转动；
 *   - 扭力到位后锁存 TORQUE_LATCHED，GPIO27 保持高电平，不自动释放；
 *   - 下一颗：Jetson 在机械臂移动到下一个孔上方后发 NEXT，
 *     GPIO27 拉低触发自动上钉；等待 Jetson 再发 ROTATE；
 *   - 上钉与转动之间的等待完全由 Jetson 控制（默认 1s），本固件不等待；
 *   - PULSE 命令可调整双脉冲宽度/间隔（默认 35ms/100ms，掉电复位后恢复默认）；
 *   - 不做扭力超时自动释放；不支持正反转。
 *
 * 协议详见上级目录的 jetson_screw_proto.md。
 */

#include <Arduino.h>
#include <stdio.h>

namespace {

constexpr uint8_t kRelayPin = 27;
constexpr uint8_t kTorquePin = 2;
constexpr uint32_t kDefaultPulseOnMs = 35;
constexpr uint32_t kDefaultPulseGapMs = 100;
constexpr uint32_t kMinPulseOnMs = 5;
constexpr uint32_t kMaxPulseOnMs = 1000;
constexpr uint32_t kMinPulseGapMs = 10;
constexpr uint32_t kMaxPulseGapMs = 5000;
constexpr uint32_t kBootGuardMs = 1000;
constexpr uint32_t kHostTimeoutMs = 1000;
constexpr uint32_t kStatePeriodMs = 200;
constexpr uint32_t kSerialBaud = 115200;
constexpr size_t kMaxLineLength = 128;

enum class Phase : uint8_t {
  BOOT_WAIT,
  WAIT_NEXT,
  WAIT_ROTATE,
  RUNNING,
  TORQUE_LATCHED,
  FAULT
};

Phase phase = Phase::BOOT_WAIT;
bool relay_on = false;
bool torque_latched = false;
bool torque_armed = false;
bool host_seen = false;
bool link_fault = false;
uint8_t fault_code = 0;
// PULSE 命令可调，复位后回到默认 35ms/100ms；Jetson 每次连接后下发 YAML 配置。
uint32_t pulse_on_ms = kDefaultPulseOnMs;
uint32_t pulse_gap_ms = kDefaultPulseGapMs;
uint32_t last_host_ms = 0;
uint32_t boot_stable_since_ms = 0;
uint32_t last_state_ms = 0;

// 重复 seq 的命令直接重发上次应答，保证串口重试幂等。
bool has_last_command = false;
uint32_t last_command_seq = 0;
String last_command_name;
String last_command_ack;

String rx_line;

const char * phaseName(Phase p)
{
  switch (p) {
    case Phase::BOOT_WAIT:
      return "BOOT_WAIT";
    case Phase::WAIT_NEXT:
      return "WAIT_NEXT";
    case Phase::WAIT_ROTATE:
      return "WAIT_ROTATE";
    case Phase::RUNNING:
      return "RUNNING";
    case Phase::TORQUE_LATCHED:
      return "TORQUE_LATCHED";
    case Phase::FAULT:
      return "FAULT";
  }
  return "FAULT";
}

void setRelay(bool on)
{
  relay_on = on;
  digitalWrite(kRelayPin, on ? HIGH : LOW);
}

bool torqueHigh()
{
  return digitalRead(kTorquePin) == HIGH;
}

String makeAckOk(uint32_t seq)
{
  String s = "ACK ";
  s += seq;
  s += " OK phase=";
  s += phaseName(phase);
  s += " relay=";
  s += relay_on ? 1 : 0;
  s += " torque=";
  s += torque_latched ? 1 : 0;
  return s;
}

String makeAckErr(uint32_t seq, const char * code, const char * message)
{
  String s = "ACK ";
  s += seq;
  s += " ERR ";
  s += code;
  s += " ";
  s += message;
  return s;
}

void sendState()
{
  String s = "STATE ";
  s += millis();
  s += " phase=";
  s += phaseName(phase);
  s += " relay=";
  s += relay_on ? 1 : 0;
  s += " torque=";
  s += torque_latched ? 1 : 0;
  s += " fault=";
  s += fault_code;
  Serial.println(s);
  last_state_ms = millis();
}

void sendEvent(const char * kind, const char * detail)
{
  String s = "EVT ";
  s += kind;
  s += " ";
  s += detail;
  Serial.println(s);
}

void clearTorqueState()
{
  torque_latched = false;
  torque_armed = false;
}

// 首颗螺丝上钉：两个短脉冲，然后继电器回低，等待 ROTATE。
void doublePulseFeed()
{
  setRelay(true);
  delay(pulse_on_ms);
  setRelay(false);
  delay(pulse_gap_ms);
  setRelay(true);
  delay(pulse_on_ms);
  setRelay(false);
  clearTorqueState();
}

String handleNext(uint32_t seq)
{
  if (phase == Phase::WAIT_NEXT) {
    if (torqueHigh()) {
      return makeAckErr(seq, "E_TORQUE_HIGH", "torque input is already high");
    }
    doublePulseFeed();
    phase = Phase::WAIT_ROTATE;
    return makeAckOk(seq);
  }

  if (phase == Phase::TORQUE_LATCHED) {
    // 扭力到位后拉低 GPIO27，螺丝刀自动上下一颗螺丝。
    setRelay(false);
    clearTorqueState();
    phase = Phase::WAIT_ROTATE;
    return makeAckOk(seq);
  }

  if (phase == Phase::RUNNING) {
    // 扭力未到位时不允许拉低触发上钉。
    return makeAckErr(seq, "E_TORQUE_NOT_REACHED", "cannot feed before torque is reached");
  }

  if (phase == Phase::WAIT_ROTATE) {
    return makeAckErr(seq, "E_BUSY", "feed already completed; waiting ROTATE");
  }
  if (phase == Phase::FAULT) {
    return makeAckErr(seq, "E_FAULT", "fault latched; send STOP first");
  }
  return makeAckErr(seq, "E_STATE", "NEXT not allowed in current state");
}

String handleRotate(uint32_t seq)
{
  if (phase != Phase::WAIT_ROTATE) {
    return makeAckErr(seq, "E_STATE", "ROTATE only allowed after NEXT/feed");
  }
  setRelay(true);
  phase = Phase::RUNNING;
  torque_latched = false;
  // 如果扭力信号已经为高，先等它回低再重新武装，避免沿用上一颗的状态。
  torque_armed = !torqueHigh();
  return makeAckOk(seq);
}

String handleStop(uint32_t seq)
{
  setRelay(false);
  clearTorqueState();
  phase = Phase::WAIT_NEXT;
  link_fault = false;
  fault_code = 0;
  return makeAckOk(seq);
}

void handleCommand(const String & line)
{
  const int sp = line.indexOf(' ');
  if (sp <= 0) {
    return;
  }
  const String cmd = line.substring(0, sp);
  const String arg = line.substring(sp + 1);
  uint32_t seq = static_cast<uint32_t>(arg.toInt());

  const bool is_ping = (cmd == "PING");
  const bool is_status = (cmd == "STATUS");
  const bool is_next = (cmd == "NEXT");
  const bool is_rotate = (cmd == "ROTATE");
  const bool is_stop = (cmd == "STOP");
  const bool is_pulse = (cmd == "PULSE");
  if (!is_ping && !is_status && !is_next && !is_rotate && !is_stop && !is_pulse) {
    return;
  }

  uint32_t new_pulse_on_ms = pulse_on_ms;
  uint32_t new_pulse_gap_ms = pulse_gap_ms;
  if (is_pulse) {
    unsigned int s = 0;
    unsigned int on_ms = 0;
    unsigned int gap_ms = 0;
    if (sscanf(line.c_str(), "PULSE %u %u %u", &s, &on_ms, &gap_ms) != 3) {
      return;
    }
    seq = static_cast<uint32_t>(s);
    new_pulse_on_ms = static_cast<uint32_t>(on_ms);
    new_pulse_gap_ms = static_cast<uint32_t>(gap_ms);
  }

  // 任意合法帧都视为主机在线，刷新链路心跳。
  host_seen = true;
  last_host_ms = millis();
  if (link_fault) {
    link_fault = false;
    if (fault_code == 2) {
      fault_code = 0;
    }
    sendEvent("LINK_RESTORED", "host command received");
  }

  if (is_ping || is_status) {
    Serial.println(makeAckOk(seq));
    return;
  }

  if (has_last_command && seq == last_command_seq && cmd == last_command_name) {
    Serial.println(last_command_ack);
    return;
  }

  String ack;
  if (is_pulse) {
    if (new_pulse_on_ms < kMinPulseOnMs || new_pulse_on_ms > kMaxPulseOnMs ||
      new_pulse_gap_ms < kMinPulseGapMs || new_pulse_gap_ms > kMaxPulseGapMs)
    {
      ack = makeAckErr(seq, "E_RANGE", "pulse_on_ms/pulse_gap_ms out of range");
    } else {
      pulse_on_ms = new_pulse_on_ms;
      pulse_gap_ms = new_pulse_gap_ms;
      ack = makeAckOk(seq);
    }
  } else if (is_next) {
    ack = handleNext(seq);
  } else if (is_rotate) {
    ack = handleRotate(seq);
  } else {
    ack = handleStop(seq);
  }

  has_last_command = true;
  last_command_seq = seq;
  last_command_name = cmd;
  last_command_ack = ack;
  Serial.println(ack);

  if (is_next || is_rotate || is_stop || is_pulse) {
    sendState();
  }
}

void pollSerial()
{
  while (Serial.available() > 0) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\r') {
      continue;
    }
    if (c == '\n') {
      if (rx_line.length() > 0) {
        handleCommand(rx_line);
        rx_line = "";
      }
      continue;
    }
    if (rx_line.length() < kMaxLineLength) {
      rx_line += c;
    }
  }
}

}  // namespace

void setup()
{
  pinMode(kRelayPin, OUTPUT);
  digitalWrite(kRelayPin, LOW);
  relay_on = false;

  pinMode(kTorquePin, INPUT_PULLDOWN);
  Serial.begin(kSerialBaud);
  Serial.setTimeout(0);

  phase = Phase::BOOT_WAIT;
  boot_stable_since_ms = millis();
  last_state_ms = millis();
}

void loop()
{
  pollSerial();

  const uint32_t now = millis();

  if (phase == Phase::BOOT_WAIT) {
    // 扭力信号必须稳定为低 1s 才允许进入首颗待上钉状态。
    if (torqueHigh()) {
      boot_stable_since_ms = now;
    } else if (now - boot_stable_since_ms >= kBootGuardMs) {
      phase = Phase::WAIT_NEXT;
      sendState();
    }
  }

  if (phase == Phase::RUNNING) {
    if (!torqueHigh()) {
      torque_armed = true;
    } else if (torque_armed) {
      torque_latched = true;
      phase = Phase::TORQUE_LATCHED;
      sendState();
    }
  }

  // 链路看门狗：扭力未到位时停转，不送钉；扭力到位后保持高电平，只锁存链路故障。
  if (host_seen && (phase == Phase::RUNNING || phase == Phase::TORQUE_LATCHED)) {
    if (now - last_host_ms > kHostTimeoutMs) {
      if (phase == Phase::RUNNING) {
        setRelay(false);
        clearTorqueState();
        phase = Phase::FAULT;
        fault_code = 1;
        sendEvent("FAULT", "host_timeout");
        sendState();
      } else if (!link_fault) {
        link_fault = true;
        fault_code = 2;
        sendEvent("LINK_LOST", "host_timeout");
        sendState();
      }
    }
  }

  if (now - last_state_ms >= kStatePeriodMs) {
    sendState();
  }

  delay(1);
}
