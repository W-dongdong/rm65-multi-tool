#include "rm_tool_manager/rm_driver_modbus_transport.hpp"

#include <algorithm>
#include <chrono>

namespace rm_tool_manager
{

RmDriverModbusTransport::RmDriverModbusTransport(
  rclcpp::Node * node,
  rclcpp::CallbackGroup::SharedPtr sub_cb_group,
  const RmDriverTransportOptions & opts)
: node_(node), opts_(opts)
{
  const auto qos = rclcpp::ParametersQoS();
  rclcpp::SubscriptionOptions sub_opts;
  sub_opts.callback_group = std::move(sub_cb_group);

  pub_set_tool_voltage_ = node_->create_publisher<std_msgs::msg::UInt16>(
    "rm_driver/set_tool_voltage_cmd", qos);
  pub_set_tool_rs485_ = node_->create_publisher<rm_ros_interfaces::msg::RS485params>(
    "rm_driver/set_tool_rs485_mode_cmd", qos);
  pub_set_ctrl_rs485_ = node_->create_publisher<rm_ros_interfaces::msg::RS485params>(
    "rm_driver/set_controller_rs485_mode_cmd", qos);

  pub_read_coils_ = node_->create_publisher<rm_ros_interfaces::msg::Modbusrtureadparams>(
    "rm_driver/read_modbus_rtu_coils_cmd", qos);
  pub_read_input_status_ = node_->create_publisher<rm_ros_interfaces::msg::Modbusrtureadparams>(
    "rm_driver/read_modbus_rtu_input_status_cmd", qos);
  pub_read_holding_ = node_->create_publisher<rm_ros_interfaces::msg::Modbusrtureadparams>(
    "rm_driver/read_modbus_rtu_holding_registers_cmd", qos);
  pub_read_input_regs_ = node_->create_publisher<rm_ros_interfaces::msg::Modbusrtureadparams>(
    "rm_driver/read_modbus_rtu_input_registers_cmd", qos);
  pub_write_coils_ = node_->create_publisher<rm_ros_interfaces::msg::Modbusrtuwriteparams>(
    "rm_driver/write_modbus_rtu_coils_cmd", qos);
  pub_write_regs_ = node_->create_publisher<rm_ros_interfaces::msg::Modbusrtuwriteparams>(
    "rm_driver/write_modbus_rtu_registers_cmd", qos);

  sub_set_tool_voltage_ = node_->create_subscription<std_msgs::msg::Bool>(
    "rm_driver/set_tool_voltage_result", qos,
    [this](const std_msgs::msg::Bool::SharedPtr msg) {
      on_bool_result(TxKind::SET_VOLTAGE, msg);
    },
    sub_opts);

  sub_set_tool_rs485_ = node_->create_subscription<std_msgs::msg::Bool>(
    "rm_driver/set_tool_rs485_mode_result", qos,
    [this](const std_msgs::msg::Bool::SharedPtr msg) {
      on_bool_result(TxKind::SET_RS485_MODE, msg);
    },
    sub_opts);

  sub_set_ctrl_rs485_ = node_->create_subscription<std_msgs::msg::Bool>(
    "rm_driver/set_controller_rs485_mode_result", qos,
    [this](const std_msgs::msg::Bool::SharedPtr msg) {
      on_bool_result(TxKind::SET_RS485_MODE, msg);
    },
    sub_opts);

  sub_read_coils_ = node_->create_subscription<rm_ros_interfaces::msg::Modbusreaddata>(
    "rm_driver/read_modbus_rtu_coils_result", qos,
    [this](const rm_ros_interfaces::msg::Modbusreaddata::SharedPtr msg) {
      on_read_result(TxKind::READ_COILS, msg);
    },
    sub_opts);

  sub_read_input_status_ = node_->create_subscription<rm_ros_interfaces::msg::Modbusreaddata>(
    "rm_driver/read_modbus_rtu_input_status_result", qos,
    [this](const rm_ros_interfaces::msg::Modbusreaddata::SharedPtr msg) {
      on_read_result(TxKind::READ_INPUT_STATUS, msg);
    },
    sub_opts);

  sub_read_holding_ = node_->create_subscription<rm_ros_interfaces::msg::Modbusreaddata>(
    "rm_driver/read_modbus_rtu_holding_registers_result", qos,
    [this](const rm_ros_interfaces::msg::Modbusreaddata::SharedPtr msg) {
      on_read_result(TxKind::READ_HOLDING_REGS, msg);
    },
    sub_opts);

  sub_read_input_regs_ = node_->create_subscription<rm_ros_interfaces::msg::Modbusreaddata>(
    "rm_driver/read_modbus_rtu_input_registers_result", qos,
    [this](const rm_ros_interfaces::msg::Modbusreaddata::SharedPtr msg) {
      on_read_result(TxKind::READ_INPUT_REGS, msg);
    },
    sub_opts);

  sub_write_coils_ = node_->create_subscription<std_msgs::msg::Bool>(
    "rm_driver/write_modbus_rtu_coils_result", qos,
    [this](const std_msgs::msg::Bool::SharedPtr msg) {
      on_bool_result(TxKind::WRITE_COILS, msg);
    },
    sub_opts);

  sub_write_regs_ = node_->create_subscription<std_msgs::msg::Bool>(
    "rm_driver/write_modbus_rtu_registers_result", qos,
    [this](const std_msgs::msg::Bool::SharedPtr msg) {
      on_bool_result(TxKind::WRITE_REGS, msg);
    },
    sub_opts);
}

void RmDriverModbusTransport::on_bool_result(
  TxKind kind, const std_msgs::msg::Bool::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(tx_mutex_);
  if (!tx_active_ || tx_kind_ != kind || tx_completed_) {
    stale_replies_discarded_.fetch_add(1);
    RCLCPP_WARN(node_->get_logger(), "Discarded stale/unmatched rm_driver bool result");
    return;
  }
  tx_result_ok_ = msg->data;
  tx_completed_ = true;
  tx_cv_.notify_one();
}

void RmDriverModbusTransport::on_read_result(
  TxKind kind, const rm_ros_interfaces::msg::Modbusreaddata::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(tx_mutex_);
  if (!tx_active_ || tx_kind_ != kind || tx_completed_) {
    stale_replies_discarded_.fetch_add(1);
    RCLCPP_WARN(node_->get_logger(), "Discarded stale/unmatched rm_driver Modbus read result");
    return;
  }
  tx_result_ok_ = msg->state;
  tx_read_data_ = msg->read_data;
  tx_completed_ = true;
  tx_cv_.notify_one();
}

BusResult RmDriverModbusTransport::run_bool_tx(
  TxKind kind, const std::function<void()> & publish_fn, int timeout_ms)
{
  std::unique_lock<std::mutex> lock(tx_mutex_);
  tx_active_ = true;
  tx_kind_ = kind;
  tx_completed_ = false;
  tx_result_ok_ = false;
  tx_read_data_.clear();

  publish_fn();

  const bool finished = tx_cv_.wait_for(
    lock, std::chrono::milliseconds(timeout_ms), [this]() { return tx_completed_; });

  const bool result_ok = tx_result_ok_;
  tx_active_ = false;
  tx_kind_ = TxKind::NONE;

  if (!finished) {
    return BusResult::failure(BusError::TIMEOUT, "rm_driver Modbus transaction timed out");
  }
  if (!result_ok) {
    return BusResult::failure(BusError::IO_ERROR, "rm_driver returned state=false");
  }
  return BusResult::success();
}

BusResult RmDriverModbusTransport::run_read_tx(
  TxKind kind,
  const std::function<void()> & publish_fn,
  int timeout_ms,
  std::vector<int32_t> & out_raw)
{
  std::unique_lock<std::mutex> lock(tx_mutex_);
  tx_active_ = true;
  tx_kind_ = kind;
  tx_completed_ = false;
  tx_result_ok_ = false;
  tx_read_data_.clear();

  publish_fn();

  const bool finished = tx_cv_.wait_for(
    lock, std::chrono::milliseconds(timeout_ms), [this]() { return tx_completed_; });

  const bool result_ok = tx_result_ok_;
  if (finished && result_ok) {
    out_raw = tx_read_data_;
  }
  tx_active_ = false;
  tx_kind_ = TxKind::NONE;

  if (!finished) {
    return BusResult::failure(BusError::TIMEOUT, "rm_driver Modbus read timed out");
  }
  if (!result_ok) {
    return BusResult::failure(BusError::IO_ERROR, "rm_driver Modbus read returned state=false");
  }
  return BusResult::success();
}

BusResult RmDriverModbusTransport::initialize_bus()
{
  if (opts_.init_tool_voltage) {
    std_msgs::msg::UInt16 v_msg;
    v_msg.data = 3;  // 24V tool flange output on RM65-6F (enabled once; never disabled on swap)
    const auto res = run_bool_tx(
      TxKind::SET_VOLTAGE,
      [&]() { pub_set_tool_voltage_->publish(v_msg); },
      opts_.init_timeout_ms);
    if (!res.ok) {
      return res;
    }
  }

  if (opts_.init_rs485_mode) {
    rm_ros_interfaces::msg::RS485params m_msg;
    m_msg.mode = 1;  // Modbus-RTU master
    m_msg.baudrate = opts_.baudrate;
    // Units of 100 ms on RealMan Gen-3: 20 = 2.0 s for QuickLink L2 post-stroke 05H reply.
    m_msg.timeout = 20;
    const auto res = run_bool_tx(
      TxKind::SET_RS485_MODE,
      [&]() {
        if (opts_.port_type == 1 && opts_.controller_type == 4) {
          pub_set_tool_rs485_->publish(m_msg);
        } else {
          pub_set_ctrl_rs485_->publish(m_msg);
        }
      },
      opts_.init_timeout_ms);
    if (!res.ok) {
      return res;
    }
  }

  return BusResult::success();
}

BusResult RmDriverModbusTransport::read_coils(
  uint8_t slave_id, uint16_t addr, uint16_t count, std::vector<uint8_t> & out_bits,
  int timeout_ms)
{
  rm_ros_interfaces::msg::Modbusrtureadparams cmd;
  cmd.address = addr;
  cmd.device = slave_id;
  cmd.type = opts_.port_type;
  cmd.num = count;

  std::vector<int32_t> raw;
  const auto res = run_read_tx(
    TxKind::READ_COILS, [&]() { pub_read_coils_->publish(cmd); }, timeout_ms, raw);
  if (!res.ok) {
    return res;
  }

  out_bits.clear();
  if (opts_.controller_type == 4 && raw.size() >= count) {
    out_bits.reserve(count);
    for (uint16_t i = 0; i < count; ++i) {
      out_bits.push_back(static_cast<uint8_t>(raw[i] ? 1 : 0));
    }
  } else {
    // Gen-3 packs coils into bytes (or 1 byte for <=8 coils)
    out_bits.reserve(count);
    for (uint16_t i = 0; i < count; ++i) {
      const size_t byte_idx = i / 8;
      if (byte_idx < raw.size()) {
        out_bits.push_back(static_cast<uint8_t>((raw[byte_idx] >> (i % 8)) & 0x01));
      } else {
        out_bits.push_back(0);
      }
    }
  }
  return BusResult::success();
}

BusResult RmDriverModbusTransport::read_discrete_inputs(
  uint8_t slave_id, uint16_t addr, uint16_t count, std::vector<uint8_t> & out_bits,
  int timeout_ms)
{
  rm_ros_interfaces::msg::Modbusrtureadparams cmd;
  cmd.address = addr;
  cmd.device = slave_id;
  cmd.type = opts_.port_type;
  cmd.num = count;

  std::vector<int32_t> raw;
  const auto res = run_read_tx(
    TxKind::READ_INPUT_STATUS, [&]() { pub_read_input_status_->publish(cmd); }, timeout_ms, raw);
  if (!res.ok) {
    return res;
  }

  out_bits.clear();
  if (opts_.controller_type == 4 && raw.size() >= count) {
    out_bits.reserve(count);
    for (uint16_t i = 0; i < count; ++i) {
      out_bits.push_back(static_cast<uint8_t>(raw[i] ? 1 : 0));
    }
  } else {
    out_bits.reserve(count);
    for (uint16_t i = 0; i < count; ++i) {
      const size_t byte_idx = i / 8;
      if (byte_idx < raw.size()) {
        out_bits.push_back(static_cast<uint8_t>((raw[byte_idx] >> (i % 8)) & 0x01));
      } else {
        out_bits.push_back(0);
      }
    }
  }
  return BusResult::success();
}

BusResult RmDriverModbusTransport::read_holding_registers(
  uint8_t slave_id, uint16_t addr, uint16_t count, std::vector<uint16_t> & out_regs,
  int timeout_ms)
{
  if (count == 0) {
    out_regs.clear();
    return BusResult::success();
  }
  const uint16_t max_chunk = (opts_.controller_type == 3) ? 12U : 100U;
  out_regs.clear();
  out_regs.reserve(count);

  for (uint16_t offset = 0; offset < count; ) {
    const uint16_t chunk = std::min<uint16_t>(max_chunk, static_cast<uint16_t>(count - offset));
    rm_ros_interfaces::msg::Modbusrtureadparams cmd;
    cmd.address = static_cast<uint16_t>(addr + offset);
    cmd.device = slave_id;
    cmd.type = opts_.port_type;
    cmd.num = chunk;

    std::vector<int32_t> raw;
    const auto res = run_read_tx(
      TxKind::READ_HOLDING_REGS, [&]() { pub_read_holding_->publish(cmd); }, timeout_ms, raw);
    if (!res.ok) {
      return res;
    }
    if (opts_.controller_type == 3) {
      if (chunk == 1) {
        if (raw.empty()) {
          return BusResult::failure(BusError::FRAME_ERROR, "rm_driver holding read returned empty");
        }
        out_regs.push_back(static_cast<uint16_t>(raw[0] & 0xFFFF));
      } else {
        // Gen-3 RM65-6FB clamps num > 12 to 12 and returns [hi0, lo0, ...] byte pairs.
        if (raw.size() != static_cast<size_t>(chunk) * 2U) {
          return BusResult::failure(
            BusError::FRAME_ERROR, "rm_driver Gen-3 holding read length mismatch");
        }
        for (uint16_t i = 0; i < chunk; ++i) {
          const uint16_t hi = static_cast<uint16_t>(raw[2U * i] & 0xFF);
          const uint16_t lo = static_cast<uint16_t>(raw[2U * i + 1U] & 0xFF);
          out_regs.push_back(static_cast<uint16_t>((hi << 8) | lo));
        }
      }
    } else {
      if (raw.size() < chunk) {
        return BusResult::failure(
          BusError::FRAME_ERROR, "rm_driver holding read returned fewer regs");
      }
      for (uint16_t i = 0; i < chunk; ++i) {
        out_regs.push_back(static_cast<uint16_t>(raw[i] & 0xFFFF));
      }
    }
    offset = static_cast<uint16_t>(offset + chunk);
  }
  return BusResult::success();
}

BusResult RmDriverModbusTransport::read_input_registers(
  uint8_t slave_id, uint16_t addr, uint16_t count, std::vector<uint16_t> & out_regs,
  int timeout_ms)
{
  if (count == 0) {
    out_regs.clear();
    return BusResult::success();
  }
  const uint16_t max_chunk = (opts_.controller_type == 3) ? 12U : 100U;
  out_regs.clear();
  out_regs.reserve(count);

  for (uint16_t offset = 0; offset < count; ) {
    const uint16_t chunk = std::min<uint16_t>(max_chunk, static_cast<uint16_t>(count - offset));
    rm_ros_interfaces::msg::Modbusrtureadparams cmd;
    cmd.address = static_cast<uint16_t>(addr + offset);
    cmd.device = slave_id;
    cmd.type = opts_.port_type;
    cmd.num = chunk;

    std::vector<int32_t> raw;
    const auto res = run_read_tx(
      TxKind::READ_INPUT_REGS, [&]() { pub_read_input_regs_->publish(cmd); }, timeout_ms, raw);
    if (!res.ok) {
      return res;
    }
    if (opts_.controller_type == 3) {
      if (chunk == 1) {
        if (raw.empty()) {
          return BusResult::failure(BusError::FRAME_ERROR, "rm_driver input read returned empty");
        }
        out_regs.push_back(static_cast<uint16_t>(raw[0] & 0xFFFF));
      } else {
        // Gen-3 RM65-6FB clamps num > 12 to 12 and returns [hi0, lo0, ...] byte pairs.
        if (raw.size() != static_cast<size_t>(chunk) * 2U) {
          return BusResult::failure(
            BusError::FRAME_ERROR, "rm_driver Gen-3 input read length mismatch");
        }
        for (uint16_t i = 0; i < chunk; ++i) {
          const uint16_t hi = static_cast<uint16_t>(raw[2U * i] & 0xFF);
          const uint16_t lo = static_cast<uint16_t>(raw[2U * i + 1U] & 0xFF);
          out_regs.push_back(static_cast<uint16_t>((hi << 8) | lo));
        }
      }
    } else {
      if (raw.size() < chunk) {
        return BusResult::failure(
          BusError::FRAME_ERROR, "rm_driver input read returned fewer regs");
      }
      for (uint16_t i = 0; i < chunk; ++i) {
        out_regs.push_back(static_cast<uint16_t>(raw[i] & 0xFFFF));
      }
    }
    offset = static_cast<uint16_t>(offset + chunk);
  }
  return BusResult::success();
}

BusResult RmDriverModbusTransport::write_single_coil(
  uint8_t slave_id, uint16_t addr, bool on, int timeout_ms)
{
  rm_ros_interfaces::msg::Modbusrtuwriteparams cmd;
  cmd.address = addr;
  cmd.device = slave_id;
  cmd.type = opts_.port_type;
  cmd.num = 1;
  cmd.data = {on ? opts_.coil_on_value : 0};

  return run_bool_tx(TxKind::WRITE_COILS, [&]() { pub_write_coils_->publish(cmd); }, timeout_ms);
}

BusResult RmDriverModbusTransport::write_single_register(
  uint8_t slave_id, uint16_t addr, uint16_t value, int timeout_ms)
{
  rm_ros_interfaces::msg::Modbusrtuwriteparams cmd;
  cmd.address = addr;
  cmd.device = slave_id;
  cmd.type = opts_.port_type;
  cmd.num = 1;
  cmd.data = {static_cast<int32_t>(value)};

  return run_bool_tx(TxKind::WRITE_REGS, [&]() { pub_write_regs_->publish(cmd); }, timeout_ms);
}

BusResult RmDriverModbusTransport::write_multiple_registers(
  uint8_t slave_id, uint16_t addr, const std::vector<uint16_t> & values, int timeout_ms)
{
  rm_ros_interfaces::msg::Modbusrtuwriteparams cmd;
  cmd.address = addr;
  cmd.device = slave_id;
  cmd.type = opts_.port_type;
  cmd.num = static_cast<int32_t>(values.size());

  if (opts_.controller_type == 3 && values.size() > 1) {
    // Verified in rm_driver.cpp L1906: controller_type == 3 with num > 1 expects byte-split [hi, lo, ...]
    cmd.data.reserve(values.size() * 2);
    for (uint16_t v : values) {
      cmd.data.push_back(static_cast<int32_t>((v >> 8) & 0xFF));
      cmd.data.push_back(static_cast<int32_t>(v & 0xFF));
    }
  } else {
    cmd.data.reserve(values.size());
    for (uint16_t v : values) {
      cmd.data.push_back(static_cast<int32_t>(v));
    }
  }

  return run_bool_tx(TxKind::WRITE_REGS, [&]() { pub_write_regs_->publish(cmd); }, timeout_ms);
}

}  // namespace rm_tool_manager
