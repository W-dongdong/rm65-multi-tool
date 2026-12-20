#include "rm_tool_manager/modbus_rtu_bus.hpp"

#include <algorithm>
#include <sstream>
#include <thread>

namespace rm_tool_manager
{

namespace
{

void append_crc(std::vector<uint8_t> & frame)
{
  const uint16_t crc = crc16_modbus(frame.data(), frame.size());
  frame.push_back(static_cast<uint8_t>(crc & 0xFF));
  frame.push_back(static_cast<uint8_t>((crc >> 8) & 0xFF));
}

bool is_retryable(BusError err)
{
  return err == BusError::TIMEOUT || err == BusError::CRC_ERROR || err == BusError::FRAME_ERROR ||
         err == BusError::IO_ERROR;
}

}  // namespace

uint16_t crc16_modbus(const uint8_t * data, size_t len)
{
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; ++i) {
    crc ^= static_cast<uint16_t>(data[i]);
    for (int bit = 0; bit < 8; ++bit) {
      if (crc & 0x0001) {
        crc = static_cast<uint16_t>((crc >> 1) ^ 0xA001);
      } else {
        crc = static_cast<uint16_t>(crc >> 1);
      }
    }
  }
  return crc;
}

std::vector<uint8_t> build_read_frame(
  uint8_t slave_id, uint8_t function_code, uint16_t start_addr, uint16_t quantity)
{
  std::vector<uint8_t> frame{
    slave_id,
    function_code,
    static_cast<uint8_t>((start_addr >> 8) & 0xFF),
    static_cast<uint8_t>(start_addr & 0xFF),
    static_cast<uint8_t>((quantity >> 8) & 0xFF),
    static_cast<uint8_t>(quantity & 0xFF),
  };
  append_crc(frame);
  return frame;
}

std::vector<uint8_t> build_write_single_coil_frame(
  uint8_t slave_id, uint16_t coil_addr, bool on)
{
  const uint16_t val = on ? 0xFF00 : 0x0000;
  std::vector<uint8_t> frame{
    slave_id,
    0x05,
    static_cast<uint8_t>((coil_addr >> 8) & 0xFF),
    static_cast<uint8_t>(coil_addr & 0xFF),
    static_cast<uint8_t>((val >> 8) & 0xFF),
    static_cast<uint8_t>(val & 0xFF),
  };
  append_crc(frame);
  return frame;
}

std::vector<uint8_t> build_write_single_register_frame(
  uint8_t slave_id, uint16_t reg_addr, uint16_t value)
{
  std::vector<uint8_t> frame{
    slave_id,
    0x06,
    static_cast<uint8_t>((reg_addr >> 8) & 0xFF),
    static_cast<uint8_t>(reg_addr & 0xFF),
    static_cast<uint8_t>((value >> 8) & 0xFF),
    static_cast<uint8_t>(value & 0xFF),
  };
  append_crc(frame);
  return frame;
}

std::vector<uint8_t> build_write_multiple_registers_frame(
  uint8_t slave_id, uint16_t start_addr, const std::vector<uint16_t> & values)
{
  const uint16_t qty = static_cast<uint16_t>(values.size());
  const uint8_t byte_count = static_cast<uint8_t>(qty * 2);
  std::vector<uint8_t> frame{
    slave_id,
    0x10,
    static_cast<uint8_t>((start_addr >> 8) & 0xFF),
    static_cast<uint8_t>(start_addr & 0xFF),
    static_cast<uint8_t>((qty >> 8) & 0xFF),
    static_cast<uint8_t>(qty & 0xFF),
    byte_count,
  };
  frame.reserve(9 + byte_count);
  for (uint16_t v : values) {
    frame.push_back(static_cast<uint8_t>((v >> 8) & 0xFF));
    frame.push_back(static_cast<uint8_t>(v & 0xFF));
  }
  append_crc(frame);
  return frame;
}

BusResult parse_rtu_response(
  uint8_t expected_slave,
  uint8_t expected_fc,
  uint16_t expected_quantity,
  uint16_t expected_write_addr,
  const std::vector<uint8_t> & rx_frame,
  std::vector<uint16_t> * out_data,
  int32_t expected_write_value)
{
  if (rx_frame.size() < 5) {
    return BusResult::failure(BusError::FRAME_ERROR, "RTU response shorter than 5 bytes");
  }

  const uint16_t calc_crc = crc16_modbus(rx_frame.data(), rx_frame.size() - 2);
  const uint16_t recv_crc = static_cast<uint16_t>(rx_frame[rx_frame.size() - 2]) |
                            (static_cast<uint16_t>(rx_frame[rx_frame.size() - 1]) << 8);
  if (calc_crc != recv_crc) {
    std::ostringstream oss;
    oss << "CRC mismatch: calc=0x" << std::hex << calc_crc << " recv=0x" << recv_crc;
    return BusResult::failure(BusError::CRC_ERROR, oss.str());
  }

  if (rx_frame[0] != expected_slave) {
    return BusResult::failure(
      BusError::FRAME_ERROR,
      "Slave ID mismatch: expected " + std::to_string(expected_slave) + ", got " +
        std::to_string(rx_frame[0]));
  }

  if (rx_frame[1] == static_cast<uint8_t>(expected_fc | 0x80)) {
    if (rx_frame.size() != 5) {
      return BusResult::failure(BusError::FRAME_ERROR, "Invalid exception frame length");
    }
    const uint8_t exc = rx_frame[2];
    std::ostringstream oss;
    oss << "Modbus exception response fc=0x" << std::hex << static_cast<int>(rx_frame[1])
        << " code=0x" << static_cast<int>(exc);
    return BusResult::failure(BusError::EXCEPTION_RESPONSE, oss.str(), exc);
  }

  if (rx_frame[1] != expected_fc) {
    return BusResult::failure(
      BusError::FRAME_ERROR,
      "Function code mismatch: expected " + std::to_string(expected_fc) + ", got " +
        std::to_string(rx_frame[1]));
  }

  if (expected_fc == 0x01 || expected_fc == 0x02) {
    const uint8_t expected_bc = static_cast<uint8_t>((expected_quantity + 7) / 8);
    if (rx_frame.size() != static_cast<size_t>(5 + expected_bc) || rx_frame[2] != expected_bc) {
      return BusResult::failure(BusError::FRAME_ERROR, "Coil/input read byte count mismatch");
    }
    if (out_data) {
      out_data->clear();
      out_data->reserve(expected_quantity);
      for (uint16_t i = 0; i < expected_quantity; ++i) {
        const uint8_t byte_val = rx_frame[3 + (i / 8)];
        out_data->push_back(static_cast<uint16_t>((byte_val >> (i % 8)) & 0x01));
      }
    }
    return BusResult::success();
  }

  if (expected_fc == 0x03 || expected_fc == 0x04) {
    const uint8_t expected_bc = static_cast<uint8_t>(expected_quantity * 2);
    if (rx_frame.size() != static_cast<size_t>(5 + expected_bc) || rx_frame[2] != expected_bc) {
      return BusResult::failure(BusError::FRAME_ERROR, "Register read byte count mismatch");
    }
    if (out_data) {
      out_data->clear();
      out_data->reserve(expected_quantity);
      for (uint16_t i = 0; i < expected_quantity; ++i) {
        const uint16_t hi = rx_frame[3 + 2 * i];
        const uint16_t lo = rx_frame[4 + 2 * i];
        out_data->push_back(static_cast<uint16_t>((hi << 8) | lo));
      }
    }
    return BusResult::success();
  }

  if (expected_fc == 0x05 || expected_fc == 0x06 || expected_fc == 0x10) {
    if (rx_frame.size() != 8) {
      return BusResult::failure(BusError::FRAME_ERROR, "Write echo frame must be 8 bytes");
    }
    const uint16_t echo_addr =
      static_cast<uint16_t>((static_cast<uint16_t>(rx_frame[2]) << 8) | rx_frame[3]);
    if (echo_addr != expected_write_addr) {
      return BusResult::failure(BusError::FRAME_ERROR, "Write echo start address mismatch");
    }
    if (expected_fc == 0x05 || expected_fc == 0x06) {
      if (expected_write_value >= 0) {
        const uint16_t echo_val =
          static_cast<uint16_t>((static_cast<uint16_t>(rx_frame[4]) << 8) | rx_frame[5]);
        if (echo_val != static_cast<uint16_t>(expected_write_value)) {
          return BusResult::failure(BusError::FRAME_ERROR, "Write echo value mismatch");
        }
      }
    } else if (expected_fc == 0x10) {
      const uint16_t echo_qty =
        static_cast<uint16_t>((static_cast<uint16_t>(rx_frame[4]) << 8) | rx_frame[5]);
      if (echo_qty != expected_quantity) {
        return BusResult::failure(BusError::FRAME_ERROR, "Write multiple echo quantity mismatch");
      }
    }
    return BusResult::success();
  }

  return BusResult::failure(BusError::INVALID_ARGUMENT, "Unsupported Modbus function code");
}

std::string bus_error_to_string(BusError err)
{
  switch (err) {
    case BusError::OK:
      return "OK";
    case BusError::TIMEOUT:
      return "TIMEOUT";
    case BusError::CRC_ERROR:
      return "CRC_ERROR";
    case BusError::FRAME_ERROR:
      return "FRAME_ERROR";
    case BusError::EXCEPTION_RESPONSE:
      return "EXCEPTION_RESPONSE";
    case BusError::IO_ERROR:
      return "IO_ERROR";
    case BusError::INVALID_ARGUMENT:
      return "INVALID_ARGUMENT";
  }
  return "UNKNOWN";
}

ModbusRtuBus::ModbusRtuBus(
  std::shared_ptr<IModbusTransport> transport,
  int min_frame_gap_ms,
  int timeout_ms,
  int max_retries)
: transport_(std::move(transport)),
  min_frame_gap_ms_(std::max(0, min_frame_gap_ms)),
  timeout_ms_(std::max(10, timeout_ms)),
  max_retries_(std::max(0, max_retries))
{
}

BusResult ModbusRtuBus::initialize()
{
  std::lock_guard<std::mutex> lock(bus_mutex_);
  if (!transport_) {
    return BusResult::failure(BusError::INVALID_ARGUMENT, "Null Modbus transport");
  }
  return transport_->initialize_bus();
}

BusResult ModbusRtuBus::reset_bus()
{
  std::lock_guard<std::mutex> lock(bus_mutex_);
  if (!transport_) {
    return BusResult::failure(BusError::INVALID_ARGUMENT, "Null Modbus transport");
  }
  return transport_->reset_bus();
}

bool ModbusRtuBus::wait_idle(int max_wait_ms)
{
  if (!transport_) {
    return true;
  }
  return transport_->wait_until_idle(max_wait_ms);
}

BusResult ModbusRtuBus::execute_with_retry(
  const std::function<BusResult()> & op, int max_retries_override)
{
  std::lock_guard<std::mutex> lock(bus_mutex_);
  if (!transport_) {
    return BusResult::failure(BusError::INVALID_ARGUMENT, "Null Modbus transport");
  }

  ++stats_.total_requests;
  BusResult last_res;

  const int effective_retries = (max_retries_override >= 0) ? max_retries_override : max_retries_;
  for (int attempt = 0; attempt <= effective_retries; ++attempt) {
    if (attempt > 0) {
      ++stats_.retries;
    }

    const auto gap = std::chrono::milliseconds(min_frame_gap_ms_);
    if (has_last_tx_ && min_frame_gap_ms_ > 0) {
      const auto now = std::chrono::steady_clock::now();
      const auto next_allowed = last_tx_end_ + gap;
      if (now < next_allowed) {
        std::this_thread::sleep_until(next_allowed);
      }
      const double observed_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - last_tx_end_)
          .count();
      if (observed_ms < stats_.min_observed_gap_ms) {
        stats_.min_observed_gap_ms = observed_ms;
      }
    }

    last_res = op();
    last_tx_end_ = std::chrono::steady_clock::now();
    has_last_tx_ = true;

    if (last_res.ok) {
      ++stats_.successful_requests;
      return last_res;
    }

    switch (last_res.error) {
      case BusError::TIMEOUT:
        ++stats_.timeouts;
        break;
      case BusError::CRC_ERROR:
        ++stats_.crc_errors;
        break;
      case BusError::FRAME_ERROR:
        ++stats_.frame_errors;
        break;
      case BusError::EXCEPTION_RESPONSE:
        ++stats_.exception_responses;
        break;
      default:
        break;
    }

    if (!last_res.allow_retry || !is_retryable(last_res.error)) {
      break;
    }
  }

  ++stats_.failed_requests;
  return last_res;
}

BusResult ModbusRtuBus::read_coils(
  uint8_t slave_id, uint16_t addr, uint16_t count, std::vector<uint8_t> & out_bits)
{
  if (count == 0 || count > 109) {
    return BusResult::failure(BusError::INVALID_ARGUMENT, "Invalid coil read count");
  }
  return execute_with_retry([&]() {
    return transport_->read_coils(slave_id, addr, count, out_bits, timeout_ms_);
  });
}

BusResult ModbusRtuBus::read_discrete_inputs(
  uint8_t slave_id, uint16_t addr, uint16_t count, std::vector<uint8_t> & out_bits)
{
  if (count == 0 || count > 109) {
    return BusResult::failure(BusError::INVALID_ARGUMENT, "Invalid discrete input read count");
  }
  return execute_with_retry([&]() {
    return transport_->read_discrete_inputs(slave_id, addr, count, out_bits, timeout_ms_);
  });
}

BusResult ModbusRtuBus::read_holding_registers(
  uint8_t slave_id, uint16_t addr, uint16_t count, std::vector<uint16_t> & out_regs)
{
  if (count == 0 || count > 100) {
    return BusResult::failure(BusError::INVALID_ARGUMENT, "Invalid holding register read count");
  }
  return execute_with_retry([&]() {
    return transport_->read_holding_registers(slave_id, addr, count, out_regs, timeout_ms_);
  });
}

BusResult ModbusRtuBus::read_holding_register(
  uint8_t slave_id, uint16_t addr, uint16_t & out_val)
{
  std::vector<uint16_t> regs;
  const BusResult res = read_holding_registers(slave_id, addr, 1, regs);
  if (!res.ok) {
    return res;
  }
  if (regs.empty()) {
    return BusResult::failure(BusError::FRAME_ERROR, "Holding register read returned empty");
  }
  out_val = regs[0];
  return res;
}

BusResult ModbusRtuBus::read_input_registers(
  uint8_t slave_id, uint16_t addr, uint16_t count, std::vector<uint16_t> & out_regs)
{
  if (count == 0 || count > 100) {
    return BusResult::failure(BusError::INVALID_ARGUMENT, "Invalid input register read count");
  }
  return execute_with_retry([&]() {
    return transport_->read_input_registers(slave_id, addr, count, out_regs, timeout_ms_);
  });
}

BusResult ModbusRtuBus::write_single_coil(
  uint8_t slave_id, uint16_t addr, bool on, int timeout_override_ms, int max_retries_override)
{
  const int eff_timeout = (timeout_override_ms > 0) ? timeout_override_ms : timeout_ms_;
  return execute_with_retry([&]() {
    return transport_->write_single_coil(slave_id, addr, on, eff_timeout);
  }, max_retries_override);
}

BusResult ModbusRtuBus::write_single_register(
  uint8_t slave_id, uint16_t addr, uint16_t value)
{
  return execute_with_retry([&]() {
    return transport_->write_single_register(slave_id, addr, value, timeout_ms_);
  });
}

BusResult ModbusRtuBus::write_multiple_registers(
  uint8_t slave_id, uint16_t addr, const std::vector<uint16_t> & values)
{
  if (values.empty() || values.size() > 100) {
    return BusResult::failure(BusError::INVALID_ARGUMENT, "Invalid multiple register write size");
  }
  return execute_with_retry([&]() {
    return transport_->write_multiple_registers(slave_id, addr, values, timeout_ms_);
  });
}

BusStats ModbusRtuBus::stats() const
{
  std::lock_guard<std::mutex> lock(bus_mutex_);
  return stats_;
}

}  // namespace rm_tool_manager
