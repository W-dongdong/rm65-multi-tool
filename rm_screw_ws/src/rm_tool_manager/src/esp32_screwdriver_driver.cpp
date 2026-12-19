#include "rm_tool_manager/esp32_screwdriver_driver.hpp"

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <sstream>
#include <termios.h>
#include <unistd.h>

namespace rm_tool_manager
{

namespace
{

int64_t steady_now_ms()
{
  return std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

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

void trim_in_place(std::string & s)
{
  const size_t begin = s.find_first_not_of(" \t\r\n");
  if (begin == std::string::npos) {
    s.clear();
    return;
  }
  const size_t end = s.find_last_not_of(" \t\r\n");
  s = s.substr(begin, end - begin + 1);
}

}  // namespace

Esp32ScrewdriverDriver::Esp32ScrewdriverDriver(const ScrewdriverConfig & cfg)
: cfg_(cfg)
{
  state_.state_name = "OFFLINE";
  io_thread_ = std::thread([this]() {io_loop();});
}

Esp32ScrewdriverDriver::~Esp32ScrewdriverDriver()
{
  stop_.store(true);
  if (io_thread_.joinable()) {
    io_thread_.join();
  }
}

bool Esp32ScrewdriverDriver::link_alive() const
{
  if (!link_ok_.load()) {
    return false;
  }
  const int64_t last_rx = last_rx_ms_.load();
  if (last_rx <= 0) {
    return false;
  }
  return steady_now_ms() - last_rx <= std::max(1, cfg_.link_timeout_ms);
}

uint64_t Esp32ScrewdriverDriver::next_seq()
{
  return next_seq_.fetch_add(1);
}

bool Esp32ScrewdriverDriver::open_serial()
{
  const speed_t spd = to_termios_baud(cfg_.baudrate);
  if (spd == B0) {
    return false;
  }

  const int fd = ::open(cfg_.serial_port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd < 0) {
    return false;
  }

  struct termios tty{};
  if (::tcgetattr(fd, &tty) != 0) {
    ::close(fd);
    return false;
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
  tty.c_cc[VMIN] = 1;
  tty.c_cc[VTIME] = 0;

  if (::tcsetattr(fd, TCSANOW, &tty) != 0) {
    ::close(fd);
    return false;
  }

  fd_ = fd;
  rx_buffer_.clear();
  return true;
}

void Esp32ScrewdriverDriver::close_serial()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
  rx_buffer_.clear();
}

void Esp32ScrewdriverDriver::set_link_down(const std::string & reason)
{
  link_ok_.store(false);

  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    state_.online = false;
    state_.link_ok = false;
    state_.running = false;
    state_.relay_on = false;
    state_.torque_reached = false;
    state_.state_name = "OFFLINE";
  }

  {
    std::lock_guard<std::mutex> lock(out_mutex_);
    out_queue_.clear();
  }

  // Wake any waiting command immediately; the caller may retry after reconnect.
  std::map<uint64_t, std::shared_ptr<PendingCommand>> copy;
  {
    std::lock_guard<std::mutex> lock(pending_mutex_);
    copy.swap(pending_);
  }
  for (auto & kv : copy) {
    auto pending = kv.second;
    {
      std::lock_guard<std::mutex> lock(pending->mutex);
      if (pending->done) {
        continue;
      }
      pending->done = true;
      pending->ok = false;
      pending->message = "ESP32 link lost: " + reason;
    }
    pending->cv.notify_all();
  }
}

bool Esp32ScrewdriverDriver::write_all(const std::string & data)
{
  if (fd_ < 0) {
    return false;
  }
  size_t offset = 0;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (offset < data.size()) {
    const ssize_t n = ::write(fd_, data.data() + offset, data.size() - offset);
    if (n > 0) {
      offset += static_cast<size_t>(n);
      continue;
    }
    if (n < 0 && errno == EINTR) {
      continue;
    }
    if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
      struct pollfd pfd{};
      pfd.fd = fd_;
      pfd.events = POLLOUT;
      ::poll(&pfd, 1, 10);
      if (std::chrono::steady_clock::now() > deadline) {
        return false;
      }
      continue;
    }
    return false;
  }
  return true;
}

void Esp32ScrewdriverDriver::enqueue_line(const std::string & line)
{
  std::lock_guard<std::mutex> lock(out_mutex_);
  if (out_queue_.size() >= 64) {
    out_queue_.pop_front();
  }
  out_queue_.push_back(line);
}

void Esp32ScrewdriverDriver::apply_state_fields(const std::string & line, size_t start_token)
{
  std::istringstream iss(line);
  std::string tok;
  size_t idx = 0;
  std::string phase;
  int relay = -1;
  int torque = -1;

  while (iss >> tok) {
    if (idx++ < start_token) {
      continue;
    }
    const size_t eq = tok.find('=');
    if (eq == std::string::npos) {
      continue;
    }
    const std::string key = tok.substr(0, eq);
    const std::string val = tok.substr(eq + 1);
    try {
      if (key == "phase") {
        phase = val;
      } else if (key == "relay") {
        relay = std::stoi(val);
      } else if (key == "torque") {
        torque = std::stoi(val);
      }
    } catch (const std::exception &) {
      // Ignore malformed fields from a noisy serial line.
    }
  }

  std::lock_guard<std::mutex> lock(state_mutex_);
  if (!phase.empty()) {
    state_.state_name = phase;
    state_.running = (phase == "RUNNING");
  }
  if (relay >= 0) {
    state_.relay_on = (relay != 0);
  }
  if (torque >= 0) {
    state_.torque_reached = (torque != 0);
  }
  if (!phase.empty() || relay >= 0 || torque >= 0) {
    state_.online = true;
    state_.link_ok = true;
    state_.reverse = false;
  }
}

void Esp32ScrewdriverDriver::resolve_pending(uint64_t seq, bool ok, const std::string & message)
{
  std::shared_ptr<PendingCommand> pending;
  {
    std::lock_guard<std::mutex> lock(pending_mutex_);
    const auto it = pending_.find(seq);
    if (it == pending_.end()) {
      return;
    }
    pending = it->second;
    pending_.erase(it);
  }
  {
    std::lock_guard<std::mutex> lock(pending->mutex);
    pending->done = true;
    pending->ok = ok;
    pending->message = message;
  }
  pending->cv.notify_all();
}

void Esp32ScrewdriverDriver::handle_line(const std::string & line)
{
  std::istringstream iss(line);
  std::string tag;
  if (!(iss >> tag)) {
    return;
  }

  if (tag == "ACK") {
    uint64_t seq = 0;
    std::string status;
    if (!(iss >> seq >> status)) {
      return;
    }
    last_rx_ms_.store(steady_now_ms());
    link_ok_.store(true);
    if (status == "OK") {
      apply_state_fields(line, 3);
      resolve_pending(seq, true, "ok");
    } else if (status == "ERR") {
      std::string detail;
      std::getline(iss, detail);
      trim_in_place(detail);
      resolve_pending(seq, false, detail.empty() ? "ESP32 rejected command" : detail);
    }
    return;
  }

  if (tag == "STATE") {
    std::string uptime;
    iss >> uptime;
    last_rx_ms_.store(steady_now_ms());
    link_ok_.store(true);
    apply_state_fields(line, 2);
    return;
  }

  if (tag == "EVT") {
    last_rx_ms_.store(steady_now_ms());
    link_ok_.store(true);
    return;
  }
}

void Esp32ScrewdriverDriver::maybe_send_ping(std::chrono::steady_clock::time_point now)
{
  if (fd_ < 0 || now < next_ping_) {
    return;
  }
  const std::string line = "PING " + std::to_string(next_seq()) + "\n";
  if (!write_all(line)) {
    set_link_down("write ping failed");
    close_serial();
    return;
  }
  const double hz = std::max(1.0, cfg_.heartbeat_hz);
  const auto period = std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::duration<double>(1.0 / hz));
  next_ping_ = now + period;
}

void Esp32ScrewdriverDriver::io_loop()
{
  bool was_linked = false;
  while (!stop_.load()) {
    if (fd_ < 0) {
      if (!open_serial()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        continue;
      }
      {
        std::lock_guard<std::mutex> lock(out_mutex_);
        out_queue_.clear();
      }
      // 启动/重连后先同步到安全状态：STOP 不会在上钉前送钉。
      const std::string stop_line = "STOP " + std::to_string(next_seq()) + "\n";
      if (!write_all(stop_line)) {
        set_link_down("initial STOP write failed");
        close_serial();
        continue;
      }
      next_ping_ = std::chrono::steady_clock::now();
      last_rx_ms_.store(0);
      was_linked = false;
    }

    // Drain queued command frames.
    for (;;) {
      std::string queued;
      {
        std::lock_guard<std::mutex> lock(out_mutex_);
        if (out_queue_.empty()) {
          break;
        }
        queued = out_queue_.front();
        out_queue_.pop_front();
      }
      if (!write_all(queued)) {
        set_link_down("serial write failed");
        close_serial();
        break;
      }
    }
    if (fd_ < 0) {
      continue;
    }

    const auto now = std::chrono::steady_clock::now();
    maybe_send_ping(now);
    if (fd_ < 0) {
      continue;
    }

    struct pollfd pfd{};
    pfd.fd = fd_;
    pfd.events = POLLIN;
    const int pret = ::poll(&pfd, 1, 50);
    if (pret < 0) {
      if (errno == EINTR) {
        continue;
      }
      set_link_down(std::string("poll failed: ") + std::strerror(errno));
      close_serial();
      continue;
    }
    if (pret > 0) {
      if ((pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
        set_link_down("serial port disconnected");
        close_serial();
        continue;
      }
      if ((pfd.revents & POLLIN) != 0) {
        char buf[512];
        const ssize_t n = ::read(fd_, buf, sizeof(buf));
        if (n > 0) {
          rx_buffer_.append(buf, static_cast<size_t>(n));
          size_t newline = std::string::npos;
          while ((newline = rx_buffer_.find('\n')) != std::string::npos) {
            std::string line = rx_buffer_.substr(0, newline);
            rx_buffer_.erase(0, newline + 1);
            if (!line.empty() && line.back() == '\r') {
              line.pop_back();
            }
            if (!line.empty()) {
              handle_line(line);
            }
          }
          if (rx_buffer_.size() > 4096) {
            rx_buffer_.clear();
          }
        } else if (n == 0) {
          set_link_down("serial port EOF");
          close_serial();
          continue;
        } else if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
          set_link_down(std::string("serial read failed: ") + std::strerror(errno));
          close_serial();
          continue;
        }
      }
    }

    const bool now_linked = link_ok_.load();
    if (now_linked && !was_linked) {
      // 每次连接建立/重新恢复后下发 YAML 中的双脉冲参数；PULSE 不改变状态机状态。
      const std::string pulse_line = "PULSE " + std::to_string(next_seq()) + " " +
        std::to_string(std::max(0, cfg_.pulse_on_ms)) + " " +
        std::to_string(std::max(0, cfg_.pulse_gap_ms)) + "\n";
      if (!write_all(pulse_line)) {
        set_link_down("PULSE config write failed");
        close_serial();
        was_linked = false;
        continue;
      }
    }
    was_linked = now_linked;

    if (link_ok_.load() && last_rx_ms_.load() > 0 &&
      steady_now_ms() - last_rx_ms_.load() > std::max(1, cfg_.link_timeout_ms))
    {
      set_link_down("heartbeat/state timeout");
      was_linked = false;
    }
  }

  close_serial();
}

DriverResult Esp32ScrewdriverDriver::transact(const char * command)
{
  if (!link_alive()) {
    return DriverResult::failure("ESP32 screwdriver serial link is offline");
  }

  const uint64_t seq = next_seq();
  auto pending = std::make_shared<PendingCommand>();
  {
    std::lock_guard<std::mutex> lock(pending_mutex_);
    pending_[seq] = pending;
  }

  const std::string line = std::string(command) + " " + std::to_string(seq) + "\n";
  const int attempts = 1 + std::max(0, cfg_.command_retries);
  DriverResult last_result = DriverResult::failure("ESP32 command failed");

  for (int attempt = 0; attempt < attempts; ++attempt) {
    if (attempt > 0 && !link_alive()) {
      break;
    }
    enqueue_line(line);
    std::unique_lock<std::mutex> lock(pending->mutex);
    const auto timeout_ms = std::chrono::milliseconds(std::max(1, cfg_.command_timeout_ms));
    if (pending->cv.wait_for(lock, timeout_ms, [&]() {return pending->done;})) {
      if (pending->ok) {
        last_result = DriverResult::success();
      } else {
        last_result = DriverResult::failure(pending->message.empty() ?
            "ESP32 rejected command" : pending->message);
      }
      break;
    }
    last_result = DriverResult::failure(
      std::string("ESP32 command timeout: ") + command + " (seq " + std::to_string(seq) + ")");
  }

  {
    std::lock_guard<std::mutex> lock(pending_mutex_);
    pending_.erase(seq);
  }
  return last_result;
}

DriverResult Esp32ScrewdriverDriver::start(double /*duration_s*/, bool /*reverse*/)
{
  return DriverResult::failure(
    "Legacy start() is not supported by the ESP32 screwdriver backend; use next/rotate");
}

DriverResult Esp32ScrewdriverDriver::next_cycle()
{
  return transact("NEXT");
}

DriverResult Esp32ScrewdriverDriver::rotate()
{
  return transact("ROTATE");
}

DriverResult Esp32ScrewdriverDriver::stop()
{
  return transact("STOP");
}

bool Esp32ScrewdriverDriver::check_watchdog(std::string * out_msg)
{
  // The user-specified screwdriver cycle has no torque timeout; relay release
  // is controlled by NEXT/STOP and the ESP32 local heartbeat watchdog.
  if (out_msg) {
    out_msg->clear();
  }
  return false;
}

DriverResult Esp32ScrewdriverDriver::poll_status()
{
  const bool alive = link_alive();
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    state_.online = alive;
    state_.link_ok = alive;
    if (!alive) {
      state_.running = false;
      state_.relay_on = false;
      state_.torque_reached = false;
      state_.state_name = "OFFLINE";
    }
  }
  return alive ? DriverResult::success() : DriverResult::failure("ESP32 screwdriver link is offline");
}

ScrewdriverState Esp32ScrewdriverDriver::state() const
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  return state_;
}

void Esp32ScrewdriverDriver::mark_offline()
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  state_.online = false;
  state_.link_ok = false;
  state_.running = false;
  state_.relay_on = false;
  state_.torque_reached = false;
  state_.reverse = false;
  state_.elapsed_s = 0.0;
  state_.target_duration_s = 0.0;
  state_.state_name = "OFFLINE";
}

}  // namespace rm_tool_manager
