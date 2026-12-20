#include "rm_tool_manager/esp32_screwdriver_driver.hpp"

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <sstream>
#include <termios.h>
#include <unistd.h>

#include <rclcpp/rclcpp.hpp>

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

rclcpp::Logger logger()
{
  return rclcpp::get_logger("esp32_screwdriver_driver");
}

}  // namespace

Esp32ScrewdriverDriver::Esp32ScrewdriverDriver(const ScrewdriverConfig & cfg)
: cfg_(cfg)
{
  state_.state_name = "OFFLINE";
  if (::pipe(wakeup_fds_) == 0) {
    for (int i = 0; i < 2; ++i) {
      const int flags = ::fcntl(wakeup_fds_[i], F_GETFL, 0);
      if (flags >= 0) {
        ::fcntl(wakeup_fds_[i], F_SETFL, flags | O_NONBLOCK);
      }
      const int fd_flags = ::fcntl(wakeup_fds_[i], F_GETFD, 0);
      if (fd_flags >= 0) {
        ::fcntl(wakeup_fds_[i], F_SETFD, fd_flags | FD_CLOEXEC);
      }
    }
  } else {
    wakeup_fds_[0] = -1;
    wakeup_fds_[1] = -1;
  }
  io_thread_ = std::thread([this]() { io_loop(); });
}

Esp32ScrewdriverDriver::~Esp32ScrewdriverDriver()
{
  stop_.store(true);
  wake_io();
  if (io_thread_.joinable()) {
    io_thread_.join();
  }
  for (int i = 0; i < 2; ++i) {
    if (wakeup_fds_[i] >= 0) {
      ::close(wakeup_fds_[i]);
      wakeup_fds_[i] = -1;
    }
  }
}

void Esp32ScrewdriverDriver::wake_io()
{
  if (wakeup_fds_[1] >= 0) {
    const uint8_t byte = 1;
    const ssize_t n = ::write(wakeup_fds_[1], &byte, 1);
    (void)n;
  }
}

void Esp32ScrewdriverDriver::drain_wakeup()
{
  if (wakeup_fds_[0] < 0) {
    return;
  }
  uint8_t buf[64];
  while (::read(wakeup_fds_[0], buf, sizeof(buf)) > 0) {
    // drain all pending wake bytes
  }
}

bool Esp32ScrewdriverDriver::in_rx_silence_grace(int64_t now_ms) const
{
  const int64_t until = rx_silence_grace_until_ms_.load();
  return until > 0 && now_ms <= until;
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
  const int64_t now_ms = steady_now_ms();
  if (in_rx_silence_grace(now_ms)) {
    return true;
  }
  return now_ms - last_rx <= std::max(1, cfg_.link_timeout_ms);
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
  pulse_configured_ = false;
  pulse_aborted_ = false;
  pulse_pending_.store(false);
  pulse_seq_.store(0);
  pulse_ack_result_.store(0);
  pulse_attempts_ = 0;

  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    state_.online = false;
    state_.link_ok = false;
    state_.running = false;
    state_.relay_on = false;
    state_.torque_reached = false;
    state_.fault_code = 0;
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
  {
    std::lock_guard<std::mutex> lock(out_mutex_);
    if (out_queue_.size() >= 64) {
      out_queue_.pop_front();
    }
    out_queue_.push_back(line);
  }
  wake_io();
}

void Esp32ScrewdriverDriver::apply_state_fields(const std::string & line, size_t start_token)
{
  std::istringstream iss(line);
  std::string tok;
  size_t idx = 0;
  std::string phase;
  int relay = -1;
  int torque = -1;
  int fault = -1;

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
      } else if (key == "fault") {
        fault = std::stoi(val);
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
  if (fault >= 0) {
    state_.fault_code = static_cast<int32_t>(fault);
  }
  if (!phase.empty() || relay >= 0 || torque >= 0 || fault >= 0) {
    state_.online = true;
    state_.link_ok = true;
    state_.reverse = false;
  }
}

void Esp32ScrewdriverDriver::resolve_pending(uint64_t seq, bool ok, const std::string & message)
{
  if (pulse_pending_.load() && seq == pulse_seq_.load()) {
    if (!ok) {
      std::lock_guard<std::mutex> lock(pulse_msg_mutex_);
      pulse_ack_err_msg_ = message;
    }
    pulse_ack_result_.store(ok ? 1 : -1);
    return;
  }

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
    std::string kind;
    iss >> kind;
    std::string detail;
    std::getline(iss, detail);
    trim_in_place(detail);
    if (kind == "FAULT" || kind == "LINK_LOST" || kind == "RX_OVERFLOW") {
      RCLCPP_WARN(logger(), "ESP32 %s: %s", kind.c_str(), detail.c_str());
    } else {
      RCLCPP_INFO(logger(), "ESP32 %s: %s", kind.c_str(), detail.c_str());
    }
    return;
  }
}

void Esp32ScrewdriverDriver::maybe_send_ping(std::chrono::steady_clock::time_point now)
{
  if (fd_ < 0 || suppress_ping_.load() || now < next_ping_) {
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

void Esp32ScrewdriverDriver::maybe_sync_pulse_config(std::chrono::steady_clock::time_point now)
{
  if (!link_ok_.load() || pulse_configured_ || pulse_aborted_ || fd_ < 0) {
    return;
  }

  const int ack_res = pulse_ack_result_.load();
  if (pulse_pending_.load()) {
    if (ack_res == 1) {
      pulse_pending_.store(false);
      pulse_configured_ = true;
      pulse_ack_result_.store(0);
      RCLCPP_INFO(
        logger(), "ESP32 PULSE config ACK OK (on=%dms, gap=%dms)",
        std::max(0, cfg_.pulse_on_ms), std::max(0, cfg_.pulse_gap_ms));
      return;
    }
    if (ack_res == -1) {
      std::string err_msg;
      {
        std::lock_guard<std::mutex> lock(pulse_msg_mutex_);
        err_msg = pulse_ack_err_msg_;
      }
      pulse_pending_.store(false);
      pulse_aborted_ = true;
      pulse_ack_result_.store(0);
      RCLCPP_WARN(logger(), "ESP32 PULSE config rejected: %s", err_msg.c_str());
      return;
    }
    const auto timeout = std::chrono::milliseconds(std::max(50, cfg_.command_timeout_ms));
    if (now - pulse_sent_at_ < timeout) {
      return;
    }
    // Timed out waiting for PULSE ACK; fall through to retry or abort.
    pulse_pending_.store(false);
  }

  const int max_attempts = 1 + std::max(0, cfg_.command_retries);
  if (pulse_attempts_ >= max_attempts) {
    pulse_aborted_ = true;
    RCLCPP_WARN(
      logger(), "ESP32 PULSE config ACK timed out after %d attempt(s)", pulse_attempts_);
    return;
  }

  const uint64_t seq = next_seq();
  pulse_seq_.store(seq);
  pulse_ack_result_.store(0);
  pulse_pending_.store(true);
  pulse_sent_at_ = now;
  ++pulse_attempts_;

  const std::string pulse_line = "PULSE " + std::to_string(seq) + " " +
    std::to_string(std::max(0, cfg_.pulse_on_ms)) + " " +
    std::to_string(std::max(0, cfg_.pulse_gap_ms)) + "\n";
  if (!write_all(pulse_line)) {
    set_link_down("PULSE config write failed");
    close_serial();
  }
}

void Esp32ScrewdriverDriver::io_loop()
{
  while (!stop_.load()) {
    if (fd_ < 0) {
      if (!open_serial()) {
        if (wakeup_fds_[0] >= 0) {
          struct pollfd wpfd{};
          wpfd.fd = wakeup_fds_[0];
          wpfd.events = POLLIN;
          ::poll(&wpfd, 1, 200);
          drain_wakeup();
        } else {
          std::this_thread::sleep_for(std::chrono::milliseconds(200));
        }
        continue;
      }
      {
        std::lock_guard<std::mutex> lock(out_mutex_);
        out_queue_.clear();
      }
      pulse_configured_ = false;
      pulse_aborted_ = false;
      pulse_pending_.store(false);
      pulse_seq_.store(0);
      pulse_ack_result_.store(0);
      pulse_attempts_ = 0;

      // Probe current phase on connect/reconnect with STATUS — NEVER send STOP unconditionally,
      // because pulling GPIO27 LOW in TORQUE_LATCHED would trigger unintended screw feeding!
      const std::string status_line = "STATUS " + std::to_string(next_seq()) + "\n";
      if (!write_all(status_line)) {
        set_link_down("initial STATUS write failed");
        close_serial();
        continue;
      }
      next_ping_ = std::chrono::steady_clock::now();
      last_rx_ms_.store(0);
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
    maybe_sync_pulse_config(now);
    if (fd_ < 0) {
      continue;
    }

    struct pollfd pfds[2]{};
    nfds_t nfds = 1;
    pfds[0].fd = fd_;
    pfds[0].events = POLLIN;
    if (wakeup_fds_[0] >= 0) {
      pfds[1].fd = wakeup_fds_[0];
      pfds[1].events = POLLIN;
      nfds = 2;
    }
    const int pret = ::poll(pfds, nfds, 50);
    if (pret < 0) {
      if (errno == EINTR) {
        continue;
      }
      set_link_down(std::string("poll failed: ") + std::strerror(errno));
      close_serial();
      continue;
    }
    if (nfds == 2 && (pfds[1].revents & POLLIN) != 0) {
      drain_wakeup();
    }
    if (pret > 0) {
      if ((pfds[0].revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
        set_link_down("serial port disconnected");
        close_serial();
        continue;
      }
      if ((pfds[0].revents & POLLIN) != 0) {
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

    // Re-check pulse ACK immediately after reading so we don't wait for the next poll tick.
    maybe_sync_pulse_config(std::chrono::steady_clock::now());

    const int64_t now_ms = steady_now_ms();
    if (link_ok_.load() && last_rx_ms_.load() > 0 &&
      !in_rx_silence_grace(now_ms) &&
      now_ms - last_rx_ms_.load() > std::max(1, cfg_.link_timeout_ms))
    {
      set_link_down("heartbeat/state timeout");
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

  const bool is_next_cmd = (std::strcmp(command, "NEXT") == 0);
  int eff_timeout_ms = std::max(1, cfg_.command_timeout_ms);
  if (is_next_cmd) {
    // Flashed ESP32 firmware runs blocking delay() inside doublePulseFeed().
    // Extend both command timeout and RX-silence grace window, and pause PING frames.
    const int64_t block_ms =
      2LL * std::max(0, cfg_.pulse_on_ms) + std::max(0, cfg_.pulse_gap_ms);
    const int64_t min_next_timeout_ms =
      block_ms + std::max(500, cfg_.link_timeout_ms) + 500;
    eff_timeout_ms = std::max(eff_timeout_ms, static_cast<int>(min_next_timeout_ms));
  }

  struct NextSilenceGuard
  {
    std::atomic<bool> & suppress_ping;
    std::atomic<int64_t> & grace_until;
    bool active;
    NextSilenceGuard(std::atomic<bool> & sp, std::atomic<int64_t> & gu, bool a)
    : suppress_ping(sp), grace_until(gu), active(a)
    {
      if (active) {
        suppress_ping.store(true);
      }
    }
    ~NextSilenceGuard()
    {
      if (active) {
        grace_until.store(0);
        suppress_ping.store(false);
      }
    }
  } silence_guard(suppress_ping_, rx_silence_grace_until_ms_, is_next_cmd);

  const std::string line = std::string(command) + " " + std::to_string(seq) + "\n";
  const int attempts = 1 + std::max(0, cfg_.command_retries);
  DriverResult last_result = DriverResult::failure("ESP32 command failed");

  for (int attempt = 0; attempt < attempts; ++attempt) {
    if (attempt > 0 && !link_alive()) {
      break;
    }
    if (is_next_cmd) {
      rx_silence_grace_until_ms_.store(steady_now_ms() + eff_timeout_ms);
    }
    enqueue_line(line);
    std::unique_lock<std::mutex> lock(pending->mutex);
    const auto timeout_ms = std::chrono::milliseconds(eff_timeout_ms);
    if (pending->cv.wait_for(lock, timeout_ms, [&]() { return pending->done; })) {
      if (pending->ok) {
        last_result = DriverResult::success();
      } else {
        last_result = DriverResult::failure(
          pending->message.empty() ? "ESP32 rejected command" : pending->message);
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
  // USB-backed ESP32 remains powered and independent of QuickLink 24V power.
  // Do NOT wipe cached phase/relay state when QuickLink calls mark_offline().
  // True serial link loss is handled exclusively by set_link_down().
}

}  // namespace rm_tool_manager
