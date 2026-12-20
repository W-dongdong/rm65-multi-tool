#pragma once

#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace rm_tool_manager
{

enum class BusError
{
  OK = 0,
  TIMEOUT,
  CRC_ERROR,
  FRAME_ERROR,
  EXCEPTION_RESPONSE,
  IO_ERROR,
  INVALID_ARGUMENT
};

struct BusResult
{
  bool ok{false};
  BusError error{BusError::IO_ERROR};
  uint8_t exception_code{0};
  std::string detail;
  bool allow_retry{true};

  static BusResult success()
  {
    return BusResult{true, BusError::OK, 0, "ok", true};
  }

  static BusResult failure(BusError err, const std::string & msg, uint8_t exc = 0)
  {
    return BusResult{false, err, exc, msg, true};
  }

  static BusResult failure_no_retry(BusError err, const std::string & msg, uint8_t exc = 0)
  {
    return BusResult{false, err, exc, msg, false};
  }
};

struct BusStats
{
  uint64_t total_requests{0};
  uint64_t successful_requests{0};
  uint64_t failed_requests{0};
  uint64_t retries{0};
  uint64_t timeouts{0};
  uint64_t crc_errors{0};
  uint64_t frame_errors{0};
  uint64_t exception_responses{0};
  double min_observed_gap_ms{1e9};
};

// Pure Modbus-RTU wire protocol utilities (CRC16 + frame build/parse).
uint16_t crc16_modbus(const uint8_t * data, size_t len);

std::vector<uint8_t> build_read_frame(
  uint8_t slave_id, uint8_t function_code, uint16_t start_addr, uint16_t quantity);

std::vector<uint8_t> build_write_single_coil_frame(
  uint8_t slave_id, uint16_t coil_addr, bool on);

std::vector<uint8_t> build_write_single_register_frame(
  uint8_t slave_id, uint16_t reg_addr, uint16_t value);

std::vector<uint8_t> build_write_multiple_registers_frame(
  uint8_t slave_id, uint16_t start_addr, const std::vector<uint16_t> & values);

BusResult parse_rtu_response(
  uint8_t expected_slave,
  uint8_t expected_fc,
  uint16_t expected_quantity,
  uint16_t expected_write_addr,
  const std::vector<uint8_t> & rx_frame,
  std::vector<uint16_t> * out_data,
  int32_t expected_write_value = -1);

std::string bus_error_to_string(BusError err);

// Transport abstraction (mock / rm_driver / USB-RS485 serial).
class IModbusTransport
{
public:
  virtual ~IModbusTransport() = default;

  virtual std::string backend_name() const = 0;

  virtual BusResult initialize_bus() = 0;

  virtual BusResult reset_bus() { return initialize_bus(); }

  virtual bool wait_until_idle(int /*max_wait_ms*/) { return true; }

  virtual BusResult read_coils(
    uint8_t slave_id, uint16_t addr, uint16_t count, std::vector<uint8_t> & out_bits,
    int timeout_ms) = 0;

  virtual BusResult read_discrete_inputs(
    uint8_t slave_id, uint16_t addr, uint16_t count, std::vector<uint8_t> & out_bits,
    int timeout_ms) = 0;

  virtual BusResult read_holding_registers(
    uint8_t slave_id, uint16_t addr, uint16_t count, std::vector<uint16_t> & out_regs,
    int timeout_ms) = 0;

  virtual BusResult read_input_registers(
    uint8_t slave_id, uint16_t addr, uint16_t count, std::vector<uint16_t> & out_regs,
    int timeout_ms) = 0;

  virtual BusResult write_single_coil(
    uint8_t slave_id, uint16_t addr, bool on, int timeout_ms) = 0;

  virtual BusResult write_single_register(
    uint8_t slave_id, uint16_t addr, uint16_t value, int timeout_ms) = 0;

  virtual BusResult write_multiple_registers(
    uint8_t slave_id, uint16_t addr, const std::vector<uint16_t> & values, int timeout_ms) = 0;
};

// Thread-safe single RS485 master queue with strict inter-frame silence and retry policy.
class ModbusRtuBus
{
public:
  ModbusRtuBus(
    std::shared_ptr<IModbusTransport> transport,
    int min_frame_gap_ms = 25,
    int timeout_ms = 300,
    int max_retries = 2);

  BusResult initialize();

  BusResult reset_bus();

  bool wait_idle(int max_wait_ms);

  BusResult read_coils(
    uint8_t slave_id, uint16_t addr, uint16_t count, std::vector<uint8_t> & out_bits);

  BusResult read_discrete_inputs(
    uint8_t slave_id, uint16_t addr, uint16_t count, std::vector<uint8_t> & out_bits);

  BusResult read_holding_registers(
    uint8_t slave_id, uint16_t addr, uint16_t count, std::vector<uint16_t> & out_regs);

  BusResult read_holding_register(uint8_t slave_id, uint16_t addr, uint16_t & out_val);

  BusResult read_input_registers(
    uint8_t slave_id, uint16_t addr, uint16_t count, std::vector<uint16_t> & out_regs);

  BusResult write_single_coil(
    uint8_t slave_id, uint16_t addr, bool on,
    int timeout_override_ms = -1, int max_retries_override = -1);

  BusResult write_single_register(uint8_t slave_id, uint16_t addr, uint16_t value);

  BusResult write_multiple_registers(
    uint8_t slave_id, uint16_t addr, const std::vector<uint16_t> & values);

  BusStats stats() const;
  std::shared_ptr<IModbusTransport> transport() const { return transport_; }
  int min_frame_gap_ms() const { return min_frame_gap_ms_; }

private:
  BusResult execute_with_retry(const std::function<BusResult()> & op, int max_retries_override = -1);

  std::shared_ptr<IModbusTransport> transport_;
  int min_frame_gap_ms_;
  int timeout_ms_;
  int max_retries_;

  mutable std::mutex bus_mutex_;
  bool has_last_tx_{false};
  std::chrono::steady_clock::time_point last_tx_end_;
  BusStats stats_;
};

}  // namespace rm_tool_manager
