// Copyright 2026 BXI Robotics
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>

#include <fcntl.h>
#include <poll.h>
#include <pty.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "hipnuc_backend.hpp"

extern "C" const char * bxi_imu_driver_name();
extern "C" bxi_imu::ImuBackend * bxi_imu_create_backend(
  const std::string & port, int baudrate, const rclcpp::Logger & logger);

namespace
{

constexpr double kDeg2Rad = 0.017453292519943295;

std::uint16_t update_crc(std::uint16_t crc, std::uint8_t byte)
{
  crc ^= static_cast<std::uint16_t>(byte) << 8;
  for (int bit = 0; bit < 8; ++bit) {
    crc = static_cast<std::uint16_t>((crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0));
  }
  return crc;
}

std::vector<std::uint8_t> make_packet(const std::vector<std::uint8_t> & payload)
{
  const auto size = static_cast<std::uint16_t>(payload.size());
  std::vector<std::uint8_t> packet = {
    0x5a, 0xa5, static_cast<std::uint8_t>(size), static_cast<std::uint8_t>(size >> 8), 0, 0};
  packet.insert(packet.end(), payload.begin(), payload.end());
  std::uint16_t crc = 0;
  for (std::size_t i = 0; i < packet.size(); ++i) {
    if (i != 4 && i != 5) {
      crc = update_crc(crc, packet[i]);
    }
  }
  packet[4] = static_cast<std::uint8_t>(crc);
  packet[5] = static_cast<std::uint8_t>(crc >> 8);
  return packet;
}

template<typename T>
void append_pod(std::vector<std::uint8_t> & out, const T & val)
{
  const auto offset = out.size();
  out.resize(offset + sizeof(T));
  std::memcpy(out.data() + offset, &val, sizeof(T));
}

std::vector<std::uint8_t> make_hi91_frame(float acc_x)
{
  hi91_t data{};
  data.tag = 0x91;
  data.temp = 36;
  data.air_pressure = 101325.0f;
  data.system_time = static_cast<std::uint32_t>(acc_x * 10);
  data.acc[0] = acc_x;
  data.acc[1] = -0.5f;
  data.acc[2] = 1.0f;
  data.gyr[0] = 10.0f;
  data.gyr[1] = -20.0f;
  data.gyr[2] = 30.0f;
  data.mag[0] = 25.0f;
  data.mag[1] = -15.0f;
  data.mag[2] = 40.0f;
  data.roll = 5.0f;
  data.pitch = -10.0f;
  data.yaw = 90.0f;
  data.quat[0] = 1.0f;
  data.quat[1] = 0.1f;
  data.quat[2] = -0.2f;
  data.quat[3] = 0.3f;
  std::vector<std::uint8_t> payload(sizeof(data));
  std::memcpy(payload.data(), &data, sizeof(data));
  return make_packet(payload);
}

std::vector<std::uint8_t> make_hi83_frame(std::uint32_t bitmap)
{
  std::vector<std::uint8_t> payload;
  payload.push_back(0x83);
  append_pod<std::uint16_t>(payload, 0);
  payload.push_back(0);
  append_pod<std::uint32_t>(payload, bitmap);
  if (bitmap & HI83_BMAP_ACC_B) {
    for (float v : {1.5f, -2.5f, 9.8f}) {append_pod(payload, v);}
  }
  if (bitmap & HI83_BMAP_GYR_B) {
    for (float v : {0.1f, -0.2f, 0.3f}) {append_pod(payload, v);}
  }
  if (bitmap & HI83_BMAP_MAG_B) {
    for (float v : {10.0f, 20.0f, 30.0f}) {append_pod(payload, v);}
  }
  if (bitmap & HI83_BMAP_RPY) {
    for (float v : {15.0f, -30.0f, 45.0f}) {append_pod(payload, v);}
  }
  if (bitmap & HI83_BMAP_QUAT) {
    for (float v : {0.5f, 0.5f, 0.5f, 0.5f}) {append_pod(payload, v);}
  }
  if (bitmap & HI83_BMAP_SYSTEM_TIME) {
    append_pod<std::uint64_t>(payload, 123456789ULL);
  }
  if (bitmap & HI83_BMAP_AIR_PRESSURE) {
    append_pod<float>(payload, 99850.5f);
  }
  if (bitmap & HI83_BMAP_TEMPERATURE) {
    append_pod<float>(payload, 42.25f);
  }
  return make_packet(payload);
}

class HipnucStreamTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    int slave = -1;
    ASSERT_EQ(openpty(&master_, &slave, path_.data(), nullptr, nullptr), 0);
    ::close(slave);
  }

  void TearDown() override
  {
    if (master_ >= 0) {::close(master_);}
  }

  void write_bytes(const std::vector<std::uint8_t> & bytes)
  {
    ASSERT_EQ(::write(master_, bytes.data(), bytes.size()), static_cast<ssize_t>(bytes.size()));
  }

  std::unique_ptr<bxi_imu::HipnucBackend> open_backend()
  {
    auto backend = std::make_unique<bxi_imu::HipnucBackend>(
      path_.data(), 921600, rclcpp::get_logger("hipnuc_test"));
    EXPECT_TRUE(backend->open());
    return backend;
  }

  std::array<char, 128> path_{};
  int master_{-1};
};

TEST_F(HipnucStreamTest, DecodesFullHi91FieldsAndCoalescesNewestFrame)
{
  auto backend = open_backend();
  std::vector<std::uint8_t> bytes{0x00, 0x5a, 0x11};  // leading noise
  for (int i = 1; i <= 3; ++i) {
    const auto frame = make_hi91_frame(static_cast<float>(i));
    bytes.insert(bytes.end(), frame.begin(), frame.end());
  }
  write_bytes(bytes);

  bxi_imu::ImuSample sample;
  ASSERT_TRUE(backend->read(sample));
  EXPECT_NEAR(sample.imu.linear_acceleration.x, 3.0 * 9.8, 1e-4);
  EXPECT_NEAR(sample.imu.linear_acceleration.y, -0.5 * 9.8, 1e-4);
  EXPECT_NEAR(sample.imu.linear_acceleration.z, 9.8, 1e-4);
  EXPECT_NEAR(sample.imu.angular_velocity.x, 10.0 * kDeg2Rad, 1e-5);
  EXPECT_NEAR(sample.imu.angular_velocity.y, -20.0 * kDeg2Rad, 1e-5);
  EXPECT_NEAR(sample.imu.angular_velocity.z, 30.0 * kDeg2Rad, 1e-5);
  EXPECT_NEAR(sample.imu.orientation.w, 1.0, 1e-5);
  EXPECT_NEAR(sample.imu.orientation.z, 0.3, 1e-5);
  EXPECT_TRUE(sample.has_magnetic);
  EXPECT_NEAR(sample.magnetic.magnetic_field.x, 25e-6, 1e-9);
  EXPECT_TRUE(sample.has_euler);
  EXPECT_NEAR(sample.euler.vector.z, 90.0 * kDeg2Rad, 1e-5);
  EXPECT_TRUE(sample.has_temperature);
  EXPECT_DOUBLE_EQ(sample.temperature.temperature, 36.0);
  EXPECT_TRUE(sample.has_pressure);
  EXPECT_NEAR(sample.pressure.fluid_pressure, 101325.0, 1e-2);
  ASSERT_TRUE(sample.device_tick.has_value());
  EXPECT_EQ(*sample.device_tick, 30u);
  EXPECT_EQ(sample.device_tick_period_us, 1000u);
  EXPECT_EQ(sample.device_tick_kind, 1u);
}

TEST_F(HipnucStreamTest, DecodesHi83FullAndPartialBitmaps)
{
  auto backend = open_backend();
  const std::uint32_t full_mask = HI83_BMAP_ACC_B | HI83_BMAP_GYR_B | HI83_BMAP_MAG_B |
    HI83_BMAP_RPY | HI83_BMAP_QUAT | HI83_BMAP_SYSTEM_TIME |
    HI83_BMAP_AIR_PRESSURE | HI83_BMAP_TEMPERATURE;
  write_bytes(make_hi83_frame(full_mask));

  bxi_imu::ImuSample sample;
  ASSERT_TRUE(backend->read(sample));
  EXPECT_NEAR(sample.imu.linear_acceleration.x, 1.5, 1e-5);
  EXPECT_NEAR(sample.imu.angular_velocity.y, -0.2, 1e-5);
  EXPECT_NEAR(sample.imu.orientation.w, 0.5, 1e-5);
  EXPECT_TRUE(sample.has_magnetic);
  EXPECT_NEAR(sample.magnetic.magnetic_field.z, 30e-6, 1e-9);
  EXPECT_TRUE(sample.has_euler);
  EXPECT_NEAR(sample.euler.vector.y, -30.0 * kDeg2Rad, 1e-5);
  EXPECT_TRUE(sample.has_pressure);
  EXPECT_NEAR(sample.pressure.fluid_pressure, 99850.5, 1e-2);
  EXPECT_TRUE(sample.has_temperature);
  EXPECT_NEAR(sample.temperature.temperature, 42.25, 1e-4);
  ASSERT_TRUE(sample.device_tick.has_value());
  EXPECT_EQ(*sample.device_tick, 123456789ULL);
  EXPECT_EQ(sample.device_tick_period_us, 1u);
  EXPECT_EQ(sample.device_tick_kind, 2u);

  // Partial HI83 without optional fields must leave optional flags false.
  write_bytes(make_hi83_frame(HI83_BMAP_ACC_B | HI83_BMAP_GYR_B | HI83_BMAP_QUAT));
  ASSERT_TRUE(backend->read(sample));
  EXPECT_FALSE(sample.has_magnetic);
  EXPECT_FALSE(sample.has_euler);
  EXPECT_FALSE(sample.has_pressure);
  EXPECT_FALSE(sample.has_temperature);
  EXPECT_FALSE(sample.device_tick.has_value());
}

TEST_F(HipnucStreamTest, HandlesSplitReadsLargeDrainBadCrcAndUnsupportedTag)
{
  auto backend = open_backend();
  const auto split = make_hi91_frame(2.0f);
  write_bytes(std::vector<std::uint8_t>(split.begin(), split.begin() + 20));
  bxi_imu::ImuSample sample;
  EXPECT_FALSE(backend->read(sample));
  write_bytes(std::vector<std::uint8_t>(split.begin() + 20, split.end()));
  ASSERT_TRUE(backend->read(sample));
  EXPECT_NEAR(sample.imu.linear_acceleration.x, 2.0 * 9.8, 1e-4);

  // Drain >1024B across multiple kernel read() calls.
  std::vector<std::uint8_t> burst;
  for (int i = 1; i <= 20; ++i) {
    const auto frame = make_hi91_frame(static_cast<float>(i));
    burst.insert(burst.end(), frame.begin(), frame.end());
  }
  ASSERT_GT(burst.size(), 1024u);
  write_bytes(burst);
  ASSERT_TRUE(backend->read(sample));
  EXPECT_NEAR(sample.imu.linear_acceleration.x, 20.0 * 9.8, 1e-4);

  // Bad CRC followed by good frame followed by unsupported tag.
  auto mixed = make_hi91_frame(1.0f);
  mixed[4] ^= 0xff;
  const auto good = make_hi91_frame(4.0f);
  mixed.insert(mixed.end(), good.begin(), good.end());
  const auto unsupported = make_packet({0x42});
  mixed.insert(mixed.end(), unsupported.begin(), unsupported.end());
  write_bytes(mixed);
  ASSERT_TRUE(backend->read(sample));
  EXPECT_NEAR(sample.imu.linear_acceleration.x, 4.0 * 9.8, 1e-4);
}

TEST_F(HipnucStreamTest, HandlesLifecycleErrorsTimeoutDisconnectAndBacklog)
{
  bxi_imu::HipnucBackend backend(path_.data(), 921600, rclcpp::get_logger("hipnuc_test"));
  bxi_imu::ImuSample sample;
  EXPECT_EQ(backend.name(), "hipnuc");
  EXPECT_FALSE(backend.is_open());
  EXPECT_FALSE(backend.read(sample));

  ASSERT_TRUE(backend.open());
  EXPECT_TRUE(backend.is_open());
  EXPECT_TRUE(backend.open());  // idempotent

  // Exclusive lock prevents a second backend from opening the same tty.
  bxi_imu::HipnucBackend duplicate(path_.data(), 921600, rclcpp::get_logger("hipnuc_dup"));
  EXPECT_FALSE(duplicate.open());

  // Missing device and non-tty file fail cleanly.
  bxi_imu::HipnucBackend missing("/dev/nonexistent_hipnuc_999", 921600, rclcpp::get_logger("m"));
  EXPECT_FALSE(missing.open());
  const std::string regular_path = "/tmp/hipnuc_not_tty_" + std::to_string(::getpid());
  {std::ofstream out(regular_path); out << "x";}
  bxi_imu::HipnucBackend not_tty(regular_path, 921600, rclcpp::get_logger("nt"));
  EXPECT_FALSE(not_tty.open());
  std::remove(regular_path.c_str());

  // Poll timeout returns false while remaining open.
  EXPECT_FALSE(backend.read(sample));
  EXPECT_TRUE(backend.is_open());

  // Closing the peer triggers POLLHUP/disconnect.
  ::close(master_);
  master_ = -1;
  EXPECT_FALSE(backend.read(sample));
  EXPECT_FALSE(backend.is_open());
  backend.close();
  EXPECT_FALSE(backend.is_open());
}

TEST_F(HipnucStreamTest, DiscardsExcessiveBacklogAbove64KB)
{
  auto backend = open_backend();
  const int orig_flags = ::fcntl(master_, F_GETFL, 0);
  ASSERT_NE(::fcntl(master_, F_SETFL, orig_flags | O_NONBLOCK), -1);
  std::atomic<bool> stop_flood{false};
  std::atomic<std::size_t> written{0};
  const std::vector<std::uint8_t> chunk(4096, 0x00);
  std::thread flooder([&]() {
    while (!stop_flood.load()) {
      const ssize_t n = ::write(master_, chunk.data(), chunk.size());
      if (n > 0) {
        written.fetch_add(static_cast<std::size_t>(n));
      } else {
        std::this_thread::yield();
      }
    }
  });
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(500);
  bxi_imu::ImuSample sample;
  while (written.load() < 8192u && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  while (backend->is_open() && written.load() < 128u * 1024u &&
    std::chrono::steady_clock::now() < deadline)
  {
    EXPECT_FALSE(backend->read(sample));
  }
  stop_flood.store(true);
  flooder.join();
  EXPECT_GE(written.load(), 64u * 1024u);
}

TEST_F(HipnucStreamTest, ExportsPluginFactorySymbols)
{
  EXPECT_STREQ(bxi_imu_driver_name(), "hipnuc");
  std::unique_ptr<bxi_imu::ImuBackend> created(
    bxi_imu_create_backend(path_.data(), 921600, rclcpp::get_logger("factory")));
  ASSERT_NE(created, nullptr);
  EXPECT_EQ(created->name(), "hipnuc");
  ASSERT_TRUE(created->open());
  created->close();
}

}  // namespace
