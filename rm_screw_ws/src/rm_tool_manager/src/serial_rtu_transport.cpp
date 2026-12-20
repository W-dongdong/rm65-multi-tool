#include "rm_tool_manager/serial_rtu_transport.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

namespace rm_tool_manager
{

namespace
{

speed_t to_termios_baud(int baudrate)
{
  switch (baudrate) {
    case 9600:
      return B9600;
    case 19200:
      return B19200;
    case 38400:
      return B38400;
    case 57600:
      return B57600;
    case 115200:
      return B115200;
    case 230400:
      return B230400;
    case 460800:
      return B460800;
    default:
      return B0;
  }
}

size_t infer_expected_length(const std::vector<uint8_t> & rx, uint8_t req_fc)
{
  if (rx.size() >= 2 && (rx[1] & 0x80) != 0) {
    return 5;
  }
  if (req_fc == 0x01 || req_fc == 0x02 || req_fc == 0x03 || req_fc == 0x04) {
    if (rx.size() >= 3) {
      return static_cast<size_t>(5) + static_cast<size_t>(rx[2]);
    }
    return 0;  // Need at least 3 bytes to know byte count
  }
  if (req_fc == 0x05 || req_fc == 0x06 || req_fc == 0x10) {
    return 8;
  }
  return 0;
}

}  // namespace

SerialRtuTransport::SerialRtuTransport(std::string device_path, int baudrate)
: device_path_(std::move(device_path)),
  baudrate_(baudrate),
  fd_(-1),
  owns_fd_(true),
  external_fd_mode_(false)
{
}

SerialRtuTransport::SerialRtuTransport(int existing_fd, bool take_ownership)
: device_path_("external_fd"),
  baudrate_(115200),
  fd_(existing_fd),
  owns_fd_(take_ownership),
  external_fd_mode_(true)
{
}

SerialRtuTransport::~SerialRtuTransport()
{
  if (owns_fd_ && fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

BusResult SerialRtuTransport::initialize_bus()
{
  if (external_fd_mode_) {
    if (fd_ < 0) {
      return BusResult::failure(BusError::IO_ERROR, "Invalid external serial fd");
    }
    if (::isatty(fd_)) {
      struct termios tty{};
      if (::tcgetattr(fd_, &tty) == 0) {
        ::cfmakeraw(&tty);
        tty.c_cflag |= (CLOCAL | CREAD);
        ::tcsetattr(fd_, TCSANOW, &tty);
      }
    }
    drain_rx();
    return BusResult::success();
  }

  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }

  const speed_t spd = to_termios_baud(baudrate_);
  if (spd == B0) {
    return BusResult::failure(
      BusError::INVALID_ARGUMENT, "Unsupported baudrate: " + std::to_string(baudrate_));
  }

  fd_ = ::open(device_path_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd_ < 0) {
    return BusResult::failure(
      BusError::IO_ERROR,
      "Failed to open serial port " + device_path_ + ": " + std::strerror(errno));
  }

  struct termios tty{};
  if (::tcgetattr(fd_, &tty) != 0) {
    const int err = errno;
    ::close(fd_);
    fd_ = -1;
    return BusResult::failure(
      BusError::IO_ERROR, std::string("tcgetattr failed: ") + std::strerror(err));
  }

  ::cfmakeraw(&tty);
  ::cfsetispeed(&tty, spd);
  ::cfsetospeed(&tty, spd);
  tty.c_cflag &= ~PARENB;
  tty.c_cflag &= ~CSTOPB;
  tty.c_cflag &= ~CSIZE;
  tty.c_cflag |= CS8;
  tty.c_cflag &= ~CRTSCTS;
  tty.c_cflag |= (CLOCAL | CREAD);
  tty.c_cc[VMIN] = 0;
  tty.c_cc[VTIME] = 0;

  if (::tcsetattr(fd_, TCSANOW, &tty) != 0) {
    const int err = errno;
    ::close(fd_);
    fd_ = -1;
    return BusResult::failure(
      BusError::IO_ERROR, std::string("tcsetattr failed: ") + std::strerror(err));
  }

  drain_rx();
  return BusResult::success();
}

void SerialRtuTransport::drain_rx()
{
  if (fd_ < 0) {
    return;
  }
  if (::isatty(fd_)) {
    ::tcflush(fd_, TCIFLUSH);
  }
  uint8_t discard[256];
  struct pollfd pfd{};
  pfd.fd = fd_;
  pfd.events = POLLIN;
  while (::poll(&pfd, 1, 0) > 0) {
    if ((pfd.revents & POLLIN) == 0) {
      break;
    }
    const ssize_t n = ::read(fd_, discard, sizeof(discard));
    if (n <= 0) {
      break;
    }
  }
}

BusResult SerialRtuTransport::transact_frame(
  uint8_t slave_id,
  uint8_t fc,
  uint16_t expected_qty,
  uint16_t expected_write_addr,
  const std::vector<uint8_t> & tx_frame,
  std::vector<uint16_t> * out_data,
  int timeout_ms,
  int32_t expected_write_value)
{
  if (fd_ < 0) {
    return BusResult::failure(BusError::IO_ERROR, "Serial port is not open");
  }

  drain_rx();

  const auto write_deadline =
    std::chrono::steady_clock::now() + std::chrono::milliseconds(std::max(50, timeout_ms));
  size_t total_written = 0;
  while (total_written < tx_frame.size()) {
    const ssize_t n = ::write(
      fd_, tx_frame.data() + total_written, tx_frame.size() - total_written);
    if (n < 0) {
      if (errno == EINTR) {
        continue;
      }
      if (errno == EAGAIN || errno == EWOULDBLOCK) {
        const auto now = std::chrono::steady_clock::now();
        if (now >= write_deadline) {
          return BusResult::failure(BusError::TIMEOUT, "Serial write timed out");
        }
        const int rem_ms = static_cast<int>(
          std::chrono::duration_cast<std::chrono::milliseconds>(write_deadline - now).count());
        struct pollfd wpfd{};
        wpfd.fd = fd_;
        wpfd.events = POLLOUT;
        const int wpret = ::poll(&wpfd, 1, rem_ms > 0 ? rem_ms : 1);
        if (wpret < 0 && errno != EINTR) {
          return BusResult::failure(
            BusError::IO_ERROR, std::string("Serial write poll failed: ") + std::strerror(errno));
        }
        continue;
      }
      return BusResult::failure(
        BusError::IO_ERROR, std::string("Serial write failed: ") + std::strerror(errno));
    }
    total_written += static_cast<size_t>(n);
  }
  if (::isatty(fd_)) {
    ::tcdrain(fd_);
  }

  std::vector<uint8_t> rx;
  rx.reserve(64);
  const auto deadline =
    std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);

  while (true) {
    const auto now = std::chrono::steady_clock::now();
    if (now >= deadline) {
      break;
    }
    const int remaining_ms = static_cast<int>(
      std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count());

    struct pollfd pfd{};
    pfd.fd = fd_;
    pfd.events = POLLIN;
    const int pret = ::poll(&pfd, 1, remaining_ms > 0 ? remaining_ms : 1);
    if (pret < 0) {
      if (errno == EINTR) {
        continue;
      }
      return BusResult::failure(
        BusError::IO_ERROR, std::string("Serial poll failed: ") + std::strerror(errno));
    }
    if (pret == 0) {
      break;
    }

    if (pfd.revents & POLLIN) {
      uint8_t buf[256];
      const ssize_t n = ::read(fd_, buf, sizeof(buf));
      if (n > 0) {
        rx.insert(rx.end(), buf, buf + n);
        const size_t expected_len = infer_expected_length(rx, fc);
        if (expected_len > 0 && rx.size() >= expected_len) {
          if (rx.size() > expected_len) {
            rx.resize(expected_len);
          }
          break;
        }
      } else if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
        return BusResult::failure(
          BusError::IO_ERROR, std::string("Serial read failed: ") + std::strerror(errno));
      }
    }
  }

  if (rx.empty()) {
    return BusResult::failure(BusError::TIMEOUT, "Serial RTU response timed out");
  }

  const size_t expected_len = infer_expected_length(rx, fc);
  if (expected_len == 0 || rx.size() < expected_len) {
    return BusResult::failure(BusError::TIMEOUT, "Incomplete RTU response before timeout");
  }

  return parse_rtu_response(
    slave_id, fc, expected_qty, expected_write_addr, rx, out_data, expected_write_value);
}

BusResult SerialRtuTransport::read_coils(
  uint8_t slave_id, uint16_t addr, uint16_t count, std::vector<uint8_t> & out_bits,
  int timeout_ms)
{
  const auto tx = build_read_frame(slave_id, 0x01, addr, count);
  std::vector<uint16_t> raw;
  const auto res = transact_frame(slave_id, 0x01, count, addr, tx, &raw, timeout_ms);
  if (res.ok) {
    out_bits.resize(raw.size());
    for (size_t i = 0; i < raw.size(); ++i) {
      out_bits[i] = static_cast<uint8_t>(raw[i] ? 1 : 0);
    }
  }
  return res;
}

BusResult SerialRtuTransport::read_discrete_inputs(
  uint8_t slave_id, uint16_t addr, uint16_t count, std::vector<uint8_t> & out_bits,
  int timeout_ms)
{
  const auto tx = build_read_frame(slave_id, 0x02, addr, count);
  std::vector<uint16_t> raw;
  const auto res = transact_frame(slave_id, 0x02, count, addr, tx, &raw, timeout_ms);
  if (res.ok) {
    out_bits.resize(raw.size());
    for (size_t i = 0; i < raw.size(); ++i) {
      out_bits[i] = static_cast<uint8_t>(raw[i] ? 1 : 0);
    }
  }
  return res;
}

BusResult SerialRtuTransport::read_holding_registers(
  uint8_t slave_id, uint16_t addr, uint16_t count, std::vector<uint16_t> & out_regs,
  int timeout_ms)
{
  const auto tx = build_read_frame(slave_id, 0x03, addr, count);
  return transact_frame(slave_id, 0x03, count, addr, tx, &out_regs, timeout_ms);
}

BusResult SerialRtuTransport::read_input_registers(
  uint8_t slave_id, uint16_t addr, uint16_t count, std::vector<uint16_t> & out_regs,
  int timeout_ms)
{
  const auto tx = build_read_frame(slave_id, 0x04, addr, count);
  return transact_frame(slave_id, 0x04, count, addr, tx, &out_regs, timeout_ms);
}

BusResult SerialRtuTransport::write_single_coil(
  uint8_t slave_id, uint16_t addr, bool on, int timeout_ms)
{
  const auto tx = build_write_single_coil_frame(slave_id, addr, on);
  return transact_frame(
    slave_id, 0x05, 1, addr, tx, nullptr, timeout_ms, on ? 0xFF00 : 0x0000);
}

BusResult SerialRtuTransport::write_single_register(
  uint8_t slave_id, uint16_t addr, uint16_t value, int timeout_ms)
{
  const auto tx = build_write_single_register_frame(slave_id, addr, value);
  return transact_frame(
    slave_id, 0x06, 1, addr, tx, nullptr, timeout_ms, static_cast<int32_t>(value));
}

BusResult SerialRtuTransport::write_multiple_registers(
  uint8_t slave_id, uint16_t addr, const std::vector<uint16_t> & values, int timeout_ms)
{
  const auto tx = build_write_multiple_registers_frame(slave_id, addr, values);
  return transact_frame(
    slave_id, 0x10, static_cast<uint16_t>(values.size()), addr, tx, nullptr, timeout_ms);
}

}  // namespace rm_tool_manager
