#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "rm_tool_manager/tool_drivers.hpp"

namespace rm_tool_manager
{

// USB-serial screwdriver controller implemented on an ESP32 (GPIO27 relay,
// GPIO2 torque input). Protocol and timing are documented in
// jetson_screw_proto.md next to this package.
class Esp32ScrewdriverDriver : public IScrewdriverDriver
{
public:
  explicit Esp32ScrewdriverDriver(const ScrewdriverConfig & cfg);
  ~Esp32ScrewdriverDriver() override;

  Esp32ScrewdriverDriver(const Esp32ScrewdriverDriver &) = delete;
  Esp32ScrewdriverDriver & operator=(const Esp32ScrewdriverDriver &) = delete;

  DriverResult start(double duration_s, bool reverse = false) override;
  DriverResult next_cycle() override;
  DriverResult rotate() override;
  DriverResult stop() override;
  DriverResult poll_status() override;
  bool check_watchdog(std::string * out_msg = nullptr) override;
  ScrewdriverState state() const override;
  void mark_offline() override;
  bool uses_external_link() const override { return true; }

private:
  struct PendingCommand
  {
    std::mutex mutex;
    std::condition_variable cv;
    bool done{false};
    bool ok{false};
    std::string message;
  };

  void io_loop();
  bool open_serial();
  void close_serial();
  void wake_io();
  void drain_wakeup();
  void set_link_down(const std::string & reason);
  void handle_line(const std::string & line);
  void apply_state_fields(const std::string & line, size_t start_token);
  void resolve_pending(uint64_t seq, bool ok, const std::string & message);
  void enqueue_line(const std::string & line);
  bool write_all(const std::string & data);
  void maybe_send_ping(std::chrono::steady_clock::time_point now);
  void maybe_sync_pulse_config(std::chrono::steady_clock::time_point now);
  DriverResult transact(const char * command);
  uint64_t next_seq();
  bool link_alive() const;
  bool in_rx_silence_grace(int64_t now_ms) const;

  ScrewdriverConfig cfg_;
  std::thread io_thread_;
  std::atomic<bool> stop_{false};
  std::atomic<bool> link_ok_{false};
  std::atomic<int64_t> last_rx_ms_{0};
  // Grace deadline & ping suppression while flashed ESP32 executes blocking doublePulseFeed().
  std::atomic<int64_t> rx_silence_grace_until_ms_{0};
  std::atomic<bool> suppress_ping_{false};
  std::atomic<uint64_t> next_seq_{1};

  // Wakeup pipe interrupts poll() immediately on enqueue_line() / destructor.
  int wakeup_fds_[2]{-1, -1};

  // Serial fd and pulse-sync state are owned and touched only by io_thread_.
  int fd_{-1};
  std::string rx_buffer_;
  std::chrono::steady_clock::time_point next_ping_{};

  bool pulse_configured_{false};
  bool pulse_aborted_{false};
  std::atomic<bool> pulse_pending_{false};
  std::atomic<uint64_t> pulse_seq_{0};
  std::atomic<int> pulse_ack_result_{0};  // 0=none, 1=ok, -1=err
  std::mutex pulse_msg_mutex_;
  std::string pulse_ack_err_msg_;
  int pulse_attempts_{0};
  std::chrono::steady_clock::time_point pulse_sent_at_{};

  std::mutex out_mutex_;
  std::deque<std::string> out_queue_;

  std::mutex pending_mutex_;
  std::map<uint64_t, std::shared_ptr<PendingCommand>> pending_;

  mutable std::mutex state_mutex_;
  ScrewdriverState state_;
};

}  // namespace rm_tool_manager
