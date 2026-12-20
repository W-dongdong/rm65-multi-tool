#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cstring>
#include <fcntl.h>
#include <memory>
#include <pty.h>
#include <thread>
#include <unistd.h>
#include <vector>

#include "rm_tool_manager/mock_modbus_transport.hpp"
#include "rm_tool_manager/modbus_rtu_bus.hpp"
#include "rm_tool_manager/serial_rtu_transport.hpp"

using namespace rm_tool_manager;

TEST(ModbusBusTest, Crc16MatchesManualVectors)
{
  // QuickLink L2 manual: Lock frame 01 05 00 00 FF 00 -> CRC 8C 3A
  const auto lock_frame = build_write_single_coil_frame(1, 0x0000, true);
  ASSERT_EQ(lock_frame.size(), 8u);
  EXPECT_EQ(lock_frame[0], 0x01);
  EXPECT_EQ(lock_frame[1], 0x05);
  EXPECT_EQ(lock_frame[4], 0xFF);
  EXPECT_EQ(lock_frame[5], 0x00);
  EXPECT_EQ(lock_frame[6], 0x8C);
  EXPECT_EQ(lock_frame[7], 0x3A);

  // QuickLink L2 manual: Power OFF frame 01 05 00 01 00 00 -> CRC 9C 0A
  const auto pwr_off_frame = build_write_single_coil_frame(1, 0x0001, false);
  ASSERT_EQ(pwr_off_frame.size(), 8u);
  EXPECT_EQ(pwr_off_frame[6], 0x9C);
  EXPECT_EQ(pwr_off_frame[7], 0x0A);

  // QuickLink L2 manual: Read firmware 01 03 00 01 00 01 -> CRC D5 CA
  const auto read_fw = build_read_frame(1, 0x03, 0x0001, 1);
  ASSERT_EQ(read_fw.size(), 8u);
  EXPECT_EQ(read_fw[6], 0xD5);
  EXPECT_EQ(read_fw[7], 0xCA);
}

TEST(ModbusBusTest, ParseRtuResponseDetectsErrorsAndExceptions)
{
  auto with_crc = [](std::vector<uint8_t> payload) {
    const uint16_t crc = crc16_modbus(payload.data(), payload.size());
    payload.push_back(static_cast<uint8_t>(crc & 0xFF));
    payload.push_back(static_cast<uint8_t>((crc >> 8) & 0xFF));
    return payload;
  };

  // Valid holding reg read: slave 1, fc 3, 2 bytes: 0x0101
  std::vector<uint16_t> out;
  auto valid_read = with_crc({0x01, 0x03, 0x02, 0x01, 0x01});
  auto r = parse_rtu_response(1, 0x03, 1, 0x0001, valid_read, &out);
  ASSERT_TRUE(r.ok);
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(out[0], 0x0101);

  // CRC error
  auto bad_crc = valid_read;
  bad_crc.back() ^= 0x55;
  r = parse_rtu_response(1, 0x03, 1, 0x0001, bad_crc, &out);
  EXPECT_FALSE(r.ok);
  EXPECT_EQ(r.error, BusError::CRC_ERROR);

  // Short frame error
  r = parse_rtu_response(1, 0x03, 1, 0x0001, {0x01, 0x03, 0x02}, &out);
  EXPECT_FALSE(r.ok);
  EXPECT_EQ(r.error, BusError::FRAME_ERROR);

  // Wrong slave ID
  auto wrong_slave = with_crc({0x02, 0x03, 0x02, 0x01, 0x01});
  r = parse_rtu_response(1, 0x03, 1, 0x0001, wrong_slave, &out);
  EXPECT_FALSE(r.ok);
  EXPECT_EQ(r.error, BusError::FRAME_ERROR);

  // QuickLink exception 0x85 0x04
  auto exc_frame = with_crc({0x01, 0x85, 0x04});
  r = parse_rtu_response(1, 0x05, 1, 0x0000, exc_frame, nullptr);
  EXPECT_FALSE(r.ok);
  EXPECT_EQ(r.error, BusError::EXCEPTION_RESPONSE);
  EXPECT_EQ(r.exception_code, 0x04);

  // FC 0x05 echoed value mismatch must be rejected
  auto bad_coil_echo = with_crc({0x01, 0x05, 0x00, 0x00, 0x00, 0x00});
  r = parse_rtu_response(1, 0x05, 1, 0x0000, bad_coil_echo, nullptr, 0xFF00);
  EXPECT_FALSE(r.ok);
  EXPECT_EQ(r.error, BusError::FRAME_ERROR);

  // FC 0x06 echoed value match succeeds, mismatch fails
  auto reg_echo = with_crc({0x01, 0x06, 0x01, 0x00, 0x00, 0x01});
  EXPECT_TRUE(parse_rtu_response(1, 0x06, 1, 0x0100, reg_echo, nullptr, 0x0001).ok);
  r = parse_rtu_response(1, 0x06, 1, 0x0100, reg_echo, nullptr, 0x0002);
  EXPECT_FALSE(r.ok);
  EXPECT_EQ(r.error, BusError::FRAME_ERROR);
}

TEST(ModbusBusTest, SerialRtuTransportOverPtyWithNoiseAndRetry)
{
  int master_fd = -1;
  int slave_fd = -1;
  ASSERT_EQ(::openpty(&master_fd, &slave_fd, nullptr, nullptr, nullptr), 0);

  // Put slave PTY into raw mode as well
  struct termios tty{};
  ASSERT_EQ(::tcgetattr(slave_fd, &tty), 0);
  ::cfmakeraw(&tty);
  ::tcsetattr(slave_fd, TCSANOW, &tty);

  // Push stale garbage into RX buffer before bus opens to verify drain_rx()
  const uint8_t junk[] = {0xAA, 0xBB, 0xCC, 0xDD};
  ASSERT_EQ(::write(slave_fd, junk, sizeof(junk)), static_cast<ssize_t>(sizeof(junk)));

  auto serial = std::make_shared<SerialRtuTransport>(master_fd, false);
  ModbusRtuBus bus(serial, 10, 200, 2);
  ASSERT_TRUE(bus.initialize().ok);

  // Set slave_fd non-blocking for clean shutdown loop
  int flags = ::fcntl(slave_fd, F_GETFL, 0);
  ::fcntl(slave_fd, F_SETFL, flags | O_NONBLOCK);

  std::atomic<bool> stop_slave{false};
  std::atomic<int> req_seq{0};
  std::thread slave_thread([&]() {
    auto send_with_crc = [&](std::vector<uint8_t> frame, bool corrupt_crc) {
      uint16_t crc = crc16_modbus(frame.data(), frame.size());
      if (corrupt_crc) {
        crc ^= 0xFFFF;
      }
      frame.push_back(static_cast<uint8_t>(crc & 0xFF));
      frame.push_back(static_cast<uint8_t>((crc >> 8) & 0xFF));
      ssize_t w = ::write(slave_fd, frame.data(), frame.size());
      (void)w;
    };

    while (!stop_slave.load()) {
      uint8_t rx[64];
      const ssize_t n = ::read(slave_fd, rx, sizeof(rx));
      if (n <= 0) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        continue;
      }
      if (n >= 8) {
        const int seq = ++req_seq;
        const uint8_t slave = rx[0];
        const uint8_t fc = rx[1];
        if (seq == 1) {
          // Intentionally corrupt CRC on first request so bus retries cleanly
          send_with_crc({slave, fc, 0x02, 0x01, 0x01}, true);
        } else if (fc == 0x03) {
          send_with_crc({slave, 0x03, 0x02, 0x01, 0x01}, false);
        } else if (fc == 0x05) {
          // Return exception on addr 0x0099, echo otherwise
          const uint16_t addr = (static_cast<uint16_t>(rx[2]) << 8) | rx[3];
          if (addr == 0x0099) {
            send_with_crc({slave, static_cast<uint8_t>(fc | 0x80), 0x02}, false);
          } else {
            std::vector<uint8_t> echo(rx, rx + 6);
            send_with_crc(std::move(echo), false);
          }
        }
      }
    }
  });

  uint16_t fw = 0;
  const auto r1 = bus.read_holding_register(1, 0x0001, fw);
  EXPECT_TRUE(r1.ok) << r1.detail;
  EXPECT_EQ(fw, 0x0101);
  EXPECT_GE(bus.stats().crc_errors, 1u);
  EXPECT_GE(bus.stats().retries, 1u);

  const auto r2 = bus.write_single_coil(1, 0x0000, true);
  EXPECT_TRUE(r2.ok) << r2.detail;

  // Modbus exception must fail immediately without extra retry storm
  const uint64_t retries_before = bus.stats().retries;
  const auto r3 = bus.write_single_coil(1, 0x0099, true);
  EXPECT_FALSE(r3.ok);
  EXPECT_EQ(r3.error, BusError::EXCEPTION_RESPONSE);
  EXPECT_EQ(r3.exception_code, 0x02);
  EXPECT_EQ(bus.stats().retries, retries_before);

  stop_slave.store(true);
  slave_thread.join();
  ::close(master_fd);
  ::close(slave_fd);
}

TEST(ModbusBusTest, ConcurrentFourThreadMutexAndFrameGap)
{
  auto cfg = ToolSystemConfig::defaults();
  auto mock = std::make_shared<MockModbusTransport>(cfg);
  mock->set_physical_mounted_tool(PhysicalTool::SUCTION_EVS01);

  ModbusRtuBus bus(mock, 25, 300, 1);
  ASSERT_TRUE(bus.initialize().ok);

  // Lock QuickLink so suction responds as well
  ASSERT_TRUE(bus.write_single_coil(cfg.quicklink.slave_id, cfg.quicklink.coil_lock, true).ok);

  constexpr int kThreads = 4;
  constexpr int kOpsPerThread = 10;
  std::atomic<int> failures{0};
  std::vector<std::thread> workers;

  for (int t = 0; t < kThreads; ++t) {
    workers.emplace_back([&, t]() {
      for (int i = 0; i < kOpsPerThread; ++i) {
        if ((t + i) % 2 == 0) {
          uint16_t fw = 0;
          if (!bus.read_holding_register(cfg.quicklink.slave_id, cfg.quicklink.reg_firmware, fw).ok ||
              fw != 0x0101)
          {
            ++failures;
          }
        } else {
          std::vector<uint16_t> regs;
          if (!bus.read_input_registers(cfg.suction.slave_id, cfg.suction.reg_status, 3, regs).ok ||
              regs.size() != 3u)
          {
            ++failures;
          }
        }
      }
    });
  }
  for (auto & th : workers) {
    th.join();
  }

  EXPECT_EQ(failures.load(), 0);
  const auto st = bus.stats();
  EXPECT_EQ(st.failed_requests, 0u);
  EXPECT_GE(st.min_observed_gap_ms, 24.0);  // strict >= 25ms target (allow 1ms OS scheduling jitter)
}

TEST(ModbusBusTest, RetryRecoversTransientFailuresAndStopsAtMaxRetries)
{
  auto cfg = ToolSystemConfig::defaults();
  auto mock = std::make_shared<MockModbusTransport>(cfg);
  ModbusRtuBus bus(mock, 1, 100, 2);
  ASSERT_TRUE(bus.initialize().ok);

  mock->inject_next_bus_error(BusError::TIMEOUT, 2);
  uint16_t fw = 0;
  auto res = bus.read_holding_register(cfg.quicklink.slave_id, cfg.quicklink.reg_firmware, fw);
  EXPECT_TRUE(res.ok);
  EXPECT_EQ(fw, 0x0101);
  EXPECT_EQ(bus.stats().retries, 2u);

  mock->inject_next_bus_error(BusError::CRC_ERROR, 3);
  res = bus.read_holding_register(cfg.quicklink.slave_id, cfg.quicklink.reg_firmware, fw);
  EXPECT_FALSE(res.ok);
  EXPECT_EQ(res.error, BusError::CRC_ERROR);
  EXPECT_EQ(bus.stats().failed_requests, 1u);
}
