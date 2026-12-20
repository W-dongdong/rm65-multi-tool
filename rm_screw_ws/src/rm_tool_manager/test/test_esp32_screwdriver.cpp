#include <gtest/gtest.h>

#include <fcntl.h>
#include <poll.h>
#include <pty.h>
#include <termios.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>

#include "rm_tool_manager/esp32_screwdriver_driver.hpp"

namespace
{

using namespace std::chrono_literals;

std::string phase_ack(
  const std::string & cmd, const std::string & seq, const std::string & phase, int fault = 0)
{
  const bool relay = (phase == "RUNNING" || phase == "TORQUE_LATCHED");
  const bool torque = (phase == "TORQUE_LATCHED");
  if (cmd == "ERR") {
    return "ACK " + seq + " ERR " + phase + "\n";
  }
  return "ACK " + seq + " OK phase=" + phase + " relay=" + (relay ? "1" : "0") +
         " torque=" + (torque ? "1" : "0") + " fault=" + std::to_string(fault) + "\n";
}

void write_master(int fd, const std::string & s)
{
  size_t off = 0;
  while (off < s.size()) {
    const ssize_t n = ::write(fd, s.data() + off, s.size() - off);
    if (n > 0) {
      off += static_cast<size_t>(n);
    } else if (n < 0 && errno != EINTR) {
      return;
    }
  }
}

}  // namespace

TEST(Esp32ScrewdriverDriverTest, NextRotateStopProtocol)
{
  int master_fd = -1;
  int slave_fd = -1;
  ASSERT_EQ(::openpty(&master_fd, &slave_fd, nullptr, nullptr, nullptr), 0);
  const std::string slave_path = ttyname(slave_fd);

  std::atomic<bool> stop_server{false};
  std::atomic<int> received_pulse_on{-1};
  std::atomic<int> received_pulse_gap{-1};
  std::mutex first_cmd_mu;
  std::string first_cmd;
  std::atomic<bool> saw_stop_before_first_status{false};

  std::thread fake_esp32([&]() {
    const int flags = ::fcntl(master_fd, F_GETFL, 0);
    ::fcntl(master_fd, F_SETFL, flags | O_NONBLOCK);
    std::string rx;
    std::string phase = "WAIT_NEXT";
    bool torque_injected = false;
    while (!stop_server.load()) {
      struct pollfd pfd{};
      pfd.fd = master_fd;
      pfd.events = POLLIN;
      ::poll(&pfd, 1, 20);
      char buf[256];
      const ssize_t n = ::read(master_fd, buf, sizeof(buf));
      if (n <= 0) {
        continue;
      }
      rx.append(buf, static_cast<size_t>(n));
      size_t nl = std::string::npos;
      while ((nl = rx.find('\n')) != std::string::npos) {
        std::string line = rx.substr(0, nl);
        rx.erase(0, nl + 1);
        if (!line.empty() && line.back() == '\r') {
          line.pop_back();
        }
        if (line.empty()) {
          continue;
        }
        const size_t sp = line.find(' ');
        if (sp == std::string::npos) {
          continue;
        }
        const std::string cmd = line.substr(0, sp);
        const std::string seq = line.substr(sp + 1);
        {
          std::lock_guard<std::mutex> lock(first_cmd_mu);
          if (first_cmd.empty()) {
            first_cmd = cmd;
            if (cmd == "STOP") {
              saw_stop_before_first_status.store(true);
            }
          }
        }
        if (cmd == "PULSE") {
          unsigned int s = 0;
          unsigned int on_ms = 0;
          unsigned int gap_ms = 0;
          if (std::sscanf(line.c_str(), "PULSE %u %u %u", &s, &on_ms, &gap_ms) == 3) {
            received_pulse_on.store(static_cast<int>(on_ms));
            received_pulse_gap.store(static_cast<int>(gap_ms));
            write_master(master_fd, phase_ack("", std::to_string(s), phase));
          }
        } else if (cmd == "PING" || cmd == "STATUS") {
          write_master(master_fd, phase_ack("", seq, phase));
        } else if (cmd == "STOP") {
          phase = "WAIT_NEXT";
          write_master(master_fd, phase_ack("", seq, phase));
        } else if (cmd == "NEXT") {
          if (phase == "WAIT_NEXT" || phase == "TORQUE_LATCHED") {
            phase = "WAIT_ROTATE";
            write_master(master_fd, phase_ack("", seq, phase));
          } else {
            write_master(master_fd, phase_ack("ERR", seq, "E_STATE"));
          }
        } else if (cmd == "ROTATE") {
          if (phase == "WAIT_ROTATE") {
            phase = "RUNNING";
            write_master(master_fd, phase_ack("", seq, phase));
          } else {
            write_master(master_fd, phase_ack("ERR", seq, "E_STATE"));
          }
        }
        if (!torque_injected && phase == "RUNNING") {
          // The real ESP32 latches GPIO2 and reports TORQUE_LATCHED; emulate it once.
          torque_injected = true;
          std::this_thread::sleep_for(20ms);
          phase = "TORQUE_LATCHED";
          write_master(master_fd, "STATE 100 phase=TORQUE_LATCHED relay=1 torque=1 fault=2\n");
        }
      }
    }
  });

  rm_tool_manager::ScrewdriverConfig cfg;
  cfg.serial_port = slave_path;
  cfg.baudrate = 115200;
  cfg.feed_to_rotate_delay_s = 0.0;
  cfg.heartbeat_hz = 20.0;
  cfg.command_timeout_ms = 300;
  cfg.command_retries = 0;
  cfg.link_timeout_ms = 500;
  cfg.pulse_on_ms = 40;
  cfg.pulse_gap_ms = 120;

  {
    rm_tool_manager::Esp32ScrewdriverDriver driver(cfg);
    const auto deadline = std::chrono::steady_clock::now() + 2s;
    while (std::chrono::steady_clock::now() < deadline && !driver.poll_status().ok) {
      std::this_thread::sleep_for(20ms);
    }
    EXPECT_TRUE(driver.poll_status().ok) << "ESP32 fake link did not come online";

    // Reconnect MUST send STATUS first, never STOP.
    EXPECT_FALSE(saw_stop_before_first_status.load());
    {
      std::lock_guard<std::mutex> lock(first_cmd_mu);
      EXPECT_EQ(first_cmd, "STATUS");
    }

    for (int i = 0; i < 50 && received_pulse_on.load() < 0; ++i) {
      std::this_thread::sleep_for(10ms);
    }
    EXPECT_EQ(received_pulse_on.load(), 40);
    EXPECT_EQ(received_pulse_gap.load(), 120);

    // ROTATE before NEXT must be rejected by the firmware.
    const auto early_rotate = driver.rotate();
    EXPECT_FALSE(early_rotate.ok);

    EXPECT_TRUE(driver.next_cycle().ok);
    EXPECT_EQ(driver.state().state_name, "WAIT_ROTATE");

    EXPECT_TRUE(driver.rotate().ok);
    EXPECT_TRUE(driver.state().running);

    // The fake firmware emits TORQUE_LATCHED with fault=2 shortly after ROTATE.
    for (int i = 0; i < 50 && !driver.state().torque_reached; ++i) {
      std::this_thread::sleep_for(10ms);
    }
    EXPECT_TRUE(driver.state().torque_reached);
    EXPECT_EQ(driver.state().state_name, "TORQUE_LATCHED");
    EXPECT_TRUE(driver.state().relay_on);
    EXPECT_EQ(driver.state().fault_code, 2);

    // QuickLink mark_offline() must NOT wipe USB-backed ESP32 cached phase/relay state.
    driver.mark_offline();
    EXPECT_EQ(driver.state().state_name, "TORQUE_LATCHED");
    EXPECT_TRUE(driver.state().relay_on);

    EXPECT_TRUE(driver.next_cycle().ok);
    EXPECT_EQ(driver.state().state_name, "WAIT_ROTATE");
    EXPECT_FALSE(driver.state().torque_reached);
    EXPECT_TRUE(driver.rotate().ok);

    EXPECT_TRUE(driver.stop().ok);
    EXPECT_EQ(driver.state().state_name, "WAIT_NEXT");
    EXPECT_FALSE(driver.state().relay_on);
  }

  stop_server.store(true);
  fake_esp32.join();
  ::close(master_fd);
  ::close(slave_fd);
}


TEST(Esp32ScrewdriverDriverTest, BlockingDoublePulseNextDoesNotTripLinkTimeout)
{
  int master_fd = -1;
  int slave_fd = -1;
  ASSERT_EQ(::openpty(&master_fd, &slave_fd, nullptr, nullptr, nullptr), 0);
  const std::string slave_path = ttyname(slave_fd);

  std::atomic<bool> stop_server{false};
  std::atomic<bool> next_seen{false};
  std::atomic<int> pings_during_block{0};

  std::thread fake_esp32([&]() {
    const int flags = ::fcntl(master_fd, F_GETFL, 0);
    ::fcntl(master_fd, F_SETFL, flags | O_NONBLOCK);
    std::string rx;
    std::string phase = "WAIT_NEXT";
    while (!stop_server.load()) {
      struct pollfd pfd{};
      pfd.fd = master_fd;
      pfd.events = POLLIN;
      ::poll(&pfd, 1, 20);
      char buf[256];
      const ssize_t n = ::read(master_fd, buf, sizeof(buf));
      if (n <= 0) {
        continue;
      }
      rx.append(buf, static_cast<size_t>(n));
      size_t nl = std::string::npos;
      while ((nl = rx.find('\n')) != std::string::npos) {
        std::string line = rx.substr(0, nl);
        rx.erase(0, nl + 1);
        if (!line.empty() && line.back() == '\r') {
          line.pop_back();
        }
        if (line.empty()) {
          continue;
        }
        const size_t sp = line.find(' ');
        if (sp == std::string::npos) {
          continue;
        }
        const std::string cmd = line.substr(0, sp);
        const std::string seq = line.substr(sp + 1);
        if (cmd == "PULSE") {
          unsigned int s = 0, on_ms = 0, gap_ms = 0;
          if (std::sscanf(line.c_str(), "PULSE %u %u %u", &s, &on_ms, &gap_ms) == 3) {
            write_master(
              master_fd,
              "ACK " + std::to_string(s) + " OK phase=" + phase + " relay=0 torque=0\n");
          }
        } else if (cmd == "PING" || cmd == "STATUS") {
          write_master(
            master_fd,
            "ACK " + seq + " OK phase=" + phase + " relay=" +
              (phase == "RUNNING" ? "1" : "0") + " torque=0\n");
        } else if (cmd == "NEXT") {
          next_seen.store(true);
          // Emulate exact flashed 22cb614 blocking doublePulseFeed() (300+500+300 = 1100 ms silence).
          const auto block_end = std::chrono::steady_clock::now() + 1100ms;
          std::string blocked_buf;
          while (std::chrono::steady_clock::now() < block_end && !stop_server.load()) {
            std::this_thread::sleep_for(20ms);
            char b2[256];
            const ssize_t m = ::read(master_fd, b2, sizeof(b2));
            if (m > 0) {
              blocked_buf.append(b2, static_cast<size_t>(m));
            }
          }
          size_t pos = 0;
          int pcnt = 0;
          while ((pos = blocked_buf.find("PING ", pos)) != std::string::npos) {
            ++pcnt;
            pos += 5;
          }
          pings_during_block.store(pcnt);
          phase = "WAIT_ROTATE";
          // Flashed 22cb614 ACK omits fault= field.
          write_master(master_fd, "ACK " + seq + " OK phase=WAIT_ROTATE relay=0 torque=0\n");
        } else if (cmd == "ROTATE") {
          phase = "RUNNING";
          write_master(master_fd, "ACK " + seq + " OK phase=RUNNING relay=1 torque=0\n");
        } else if (cmd == "STOP") {
          phase = "WAIT_NEXT";
          write_master(master_fd, "ACK " + seq + " OK phase=WAIT_NEXT relay=0 torque=0\n");
        }
      }
    }
  });

  rm_tool_manager::ScrewdriverConfig cfg;
  cfg.serial_port = slave_path;
  cfg.baudrate = 115200;
  cfg.feed_to_rotate_delay_s = 0.0;
  cfg.heartbeat_hz = 20.0;
  cfg.command_timeout_ms = 300;
  cfg.command_retries = 0;
  cfg.link_timeout_ms = 500;
  cfg.pulse_on_ms = 300;
  cfg.pulse_gap_ms = 500;

  {
    rm_tool_manager::Esp32ScrewdriverDriver driver(cfg);
    const auto deadline = std::chrono::steady_clock::now() + 2s;
    while (std::chrono::steady_clock::now() < deadline && !driver.poll_status().ok) {
      std::this_thread::sleep_for(20ms);
    }
    ASSERT_TRUE(driver.poll_status().ok);

    // Wait briefly so PULSE config finishes before NEXT.
    std::this_thread::sleep_for(120ms);

    const auto next_res = driver.next_cycle();
    EXPECT_TRUE(next_seen.load());
    EXPECT_TRUE(next_res.ok) << next_res.message;
    EXPECT_LE(pings_during_block.load(), 1);
    EXPECT_TRUE(driver.state().link_ok);
    EXPECT_EQ(driver.state().state_name, "WAIT_ROTATE");

    const auto rot_res = driver.rotate();
    EXPECT_TRUE(rot_res.ok) << rot_res.message;
    EXPECT_TRUE(driver.state().running);

    const auto stop_res = driver.stop();
    EXPECT_TRUE(stop_res.ok) << stop_res.message;
    EXPECT_EQ(driver.state().state_name, "WAIT_NEXT");
  }

  stop_server.store(true);
  fake_esp32.join();
  ::close(master_fd);
  ::close(slave_fd);
}
