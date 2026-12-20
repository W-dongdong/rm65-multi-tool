#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "rm_tool_manager/modbus_rtu_bus.hpp"

namespace rm_tool_manager
{

// Direct USB-RS485 (/dev/ttyUSB*) or existing POSIX fd (for PTY tests) Modbus-RTU transport.
class SerialRtuTransport : public IModbusTransport
{
public:
  SerialRtuTransport(std::string device_path, int baudrate = 115200);
  SerialRtuTransport(int existing_fd, bool take_ownership = false);
  ~SerialRtuTransport() override;

  SerialRtuTransport(const SerialRtuTransport &) = delete;
  SerialRtuTransport & operator=(const SerialRtuTransport &) = delete;

  std::string backend_name() const override { return "serial_rtu"; }

  BusResult initialize_bus() override;

  BusResult read_coils(
    uint8_t slave_id, uint16_t addr, uint16_t count, std::vector<uint8_t> & out_bits,
    int timeout_ms) override;

  BusResult read_discrete_inputs(
    uint8_t slave_id, uint16_t addr, uint16_t count, std::vector<uint8_t> & out_bits,
    int timeout_ms) override;

  BusResult read_holding_registers(
    uint8_t slave_id, uint16_t addr, uint16_t count, std::vector<uint16_t> & out_regs,
    int timeout_ms) override;

  BusResult read_input_registers(
    uint8_t slave_id, uint16_t addr, uint16_t count, std::vector<uint16_t> & out_regs,
    int timeout_ms) override;

  BusResult write_single_coil(
    uint8_t slave_id, uint16_t addr, bool on, int timeout_ms) override;

  BusResult write_single_register(
    uint8_t slave_id, uint16_t addr, uint16_t value, int timeout_ms) override;

  BusResult write_multiple_registers(
    uint8_t slave_id, uint16_t addr, const std::vector<uint16_t> & values,
    int timeout_ms) override;

  bool is_open() const { return fd_ >= 0; }

private:
  BusResult transact_frame(
    uint8_t slave_id,
    uint8_t fc,
    uint16_t expected_qty,
    uint16_t expected_write_addr,
    const std::vector<uint8_t> & tx_frame,
    std::vector<uint16_t> * out_data,
    int timeout_ms,
    int32_t expected_write_value = -1);

  void drain_rx();

  std::string device_path_;
  int baudrate_{115200};
  int fd_{-1};
  bool owns_fd_{true};
  bool external_fd_mode_{false};
};

}  // namespace rm_tool_manager
