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

#include "lib/yesense_decoder.h"
#include "lib/yesense_decoder_comm.h"
#include "yesense_backend.hpp"

extern "C" const char * bxi_imu_driver_name();
extern "C" bxi_imu::ImuBackend * bxi_imu_create_backend(
  const std::string & port, int baudrate, const rclcpp::Logger & logger);

namespace
{

constexpr double kDeg2Rad = 0.017453292519943295;

template<typename T>
void append_le(std::vector<std::uint8_t> & out, T val)
{
  const auto offset = out.size();
  out.resize(offset + sizeof(T));
  std::memcpy(out.data() + offset, &val, sizeof(T));
}

void append_tlv(
  std::vector<std::uint8_t> & payload,
  std::uint8_t id,
  const std::vector<std::uint8_t> & body)
{
  payload.push_back(id);
  payload.push_back(static_cast<std::uint8_t>(body.size()));
  payload.insert(payload.end(), body.begin(), body.end());
}

std::vector<std::uint8_t> wrap_yesense_frame(
  const std::vector<std::uint8_t> & payload, std::uint16_t tid)
{
  std::vector<std::uint8_t> frame = {
    0x59, 0x53, static_cast<std::uint8_t>(tid), static_cast<std::uint8_t>(tid >> 8),
    static_cast<std::uint8_t>(payload.size())};
  frame.insert(frame.end(), payload.begin(), payload.end());
  std::uint8_t ck1 = 0;
  std::uint8_t ck2 = 0;
  for (std::size_t i = 2; i < frame.size(); ++i) {
    ck1 = static_cast<std::uint8_t>(ck1 + frame[i]);
    ck2 = static_cast<std::uint8_t>(ck2 + ck1);
  }
  frame.push_back(ck1);
  frame.push_back(ck2);
  return frame;
}

std::vector<std::uint8_t> make_imu_frame(
  std::int32_t acc_x, std::uint16_t tid, bool with_optional = false)
{
  std::vector<std::uint8_t> payload;
  auto push_vec3 = [&](std::uint8_t id, std::int32_t x, std::int32_t y, std::int32_t z) {
    std::vector<std::uint8_t> b;
    append_le<std::int32_t>(b, x);
    append_le<std::int32_t>(b, y);
    append_le<std::int32_t>(b, z);
    append_tlv(payload, id, b);
  };
  push_vec3(0x10, acc_x, -500000, 9800000);
  push_vec3(0x20, 10000000, -20000000, 30000000);
  std::vector<std::uint8_t> quat;
  append_le<std::int32_t>(quat, 1000000);
  append_le<std::int32_t>(quat, 0);
  append_le<std::int32_t>(quat, 0);
  append_le<std::int32_t>(quat, 0);
  append_tlv(payload, 0x41, quat);

  if (with_optional) {
    std::vector<std::uint8_t> temp;
    append_le<std::int16_t>(temp, 3450);  // 34.50 C
    append_tlv(payload, 0x01, temp);
    push_vec3(0x30, 12000000, -5000000, 25000000);
    push_vec3(0x40, 15000000, -10000000, 90000000);  // pitch, roll, yaw
    std::vector<std::uint8_t> ts;
    append_le<std::uint32_t>(ts, 424242u);
    append_tlv(payload, 0x51, ts);
  }
  return wrap_yesense_frame(payload, tid);
}

class YesenseStreamTest : public ::testing::Test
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

  std::unique_ptr<bxi_imu::YesenseBackend> open_backend()
  {
    auto backend = std::make_unique<bxi_imu::YesenseBackend>(
      path_.data(), 921600, rclcpp::get_logger("yesense_test"));
    EXPECT_TRUE(backend->open());
    return backend;
  }

  std::array<char, 128> path_{};
  int master_{-1};
};

TEST_F(YesenseStreamTest, DecodesFullFieldsAndCoalescesNewestFrame)
{
  auto backend = open_backend();
  std::vector<std::uint8_t> bytes;
  for (int i = 1; i <= 3; ++i) {
    const auto frame = make_imu_frame(i * 1000000, static_cast<std::uint16_t>(i), true);
    bytes.insert(bytes.end(), frame.begin(), frame.end());
  }
  write_bytes(bytes);

  bxi_imu::ImuSample sample;
  ASSERT_TRUE(backend->read(sample));
  EXPECT_NEAR(sample.imu.linear_acceleration.x, 3.0, 1e-5);
  EXPECT_NEAR(sample.imu.linear_acceleration.y, -0.5, 1e-5);
  EXPECT_NEAR(sample.imu.angular_velocity.x, 10.0 * kDeg2Rad, 1e-5);
  EXPECT_NEAR(sample.imu.angular_velocity.y, -20.0 * kDeg2Rad, 1e-5);
  EXPECT_NEAR(sample.imu.orientation.w, 1.0, 1e-5);
  EXPECT_TRUE(sample.has_temperature);
  EXPECT_NEAR(sample.temperature.temperature, 34.5, 1e-4);
  EXPECT_TRUE(sample.has_magnetic);
  EXPECT_NEAR(sample.magnetic.magnetic_field.x, 12.0e-6, 1e-9);
  EXPECT_TRUE(sample.has_euler);
  EXPECT_NEAR(sample.euler.vector.x, -10.0 * kDeg2Rad, 1e-5);
  EXPECT_NEAR(sample.euler.vector.y, 15.0 * kDeg2Rad, 1e-5);
  EXPECT_NEAR(sample.euler.vector.z, 90.0 * kDeg2Rad, 1e-5);
  ASSERT_TRUE(sample.device_frame_id.has_value());
  EXPECT_EQ(*sample.device_frame_id, 3u);
  ASSERT_TRUE(sample.device_tick.has_value());
  EXPECT_EQ(*sample.device_tick, 424242u);
  EXPECT_EQ(sample.device_tick_kind, 3u);
}

TEST_F(YesenseStreamTest, HandlesSplitBodySplitHeaderLargeBatchAndBadCrc)
{
  auto backend = open_backend();
  bxi_imu::ImuSample sample;

  // Split header: noise ending with 0x59 in read #1, 0x53 + rest in read #2.
  const auto hdr_split = make_imu_frame(2000000, 4);
  write_bytes({0xaa, 0xbb, hdr_split[0]});
  EXPECT_FALSE(backend->read(sample));
  write_bytes(std::vector<std::uint8_t>(hdr_split.begin() + 1, hdr_split.end()));
  ASSERT_TRUE(backend->read(sample));
  EXPECT_NEAR(sample.imu.linear_acceleration.x, 2.0, 1e-5);

  // Split mid-payload across two reads.
  const auto mid_split = make_imu_frame(5000000, 5);
  write_bytes(std::vector<std::uint8_t>(mid_split.begin(), mid_split.begin() + 20));
  EXPECT_FALSE(backend->read(sample));
  write_bytes(std::vector<std::uint8_t>(mid_split.begin() + 20, mid_split.end()));
  ASSERT_TRUE(backend->read(sample));
  EXPECT_NEAR(sample.imu.linear_acceleration.x, 5.0, 1e-5);

  // Batch larger than kDecodeChunkSize (512B).
  std::vector<std::uint8_t> batch;
  for (int i = 1; i <= 12; ++i) {
    const auto frame = make_imu_frame(i * 1000000, static_cast<std::uint16_t>(i));
    batch.insert(batch.end(), frame.begin(), frame.end());
  }
  write_bytes(batch);
  ASSERT_TRUE(backend->read(sample));
  EXPECT_NEAR(sample.imu.linear_acceleration.x, 12.0, 1e-5);

  // Bad CRC followed by frame missing required IMU fields followed by valid frame.
  auto bad = make_imu_frame(1000000, 1);
  bad.back() ^= 0xff;
  std::vector<std::uint8_t> temp_only_payload;
  std::vector<std::uint8_t> temp_body;
  append_le<std::int16_t>(temp_body, 2500);
  append_tlv(temp_only_payload, 0x01, temp_body);
  const auto temp_only = wrap_yesense_frame(temp_only_payload, 9);
  const auto good = make_imu_frame(7000000, 10);
  bad.insert(bad.end(), temp_only.begin(), temp_only.end());
  bad.insert(bad.end(), good.begin(), good.end());
  write_bytes(bad);
  ASSERT_TRUE(backend->read(sample));
  EXPECT_NEAR(sample.imu.linear_acceleration.x, 7.0, 1e-5);
}

TEST_F(YesenseStreamTest, HandlesLifecycleErrorsTimeoutDisconnectAndBacklog)
{
  bxi_imu::YesenseBackend backend(path_.data(), 921600, rclcpp::get_logger("yesense_test"));
  bxi_imu::ImuSample sample;
  EXPECT_EQ(backend.name(), "yesense");
  EXPECT_FALSE(backend.is_open());
  EXPECT_FALSE(backend.read(sample));

  ASSERT_TRUE(backend.open());
  EXPECT_TRUE(backend.is_open());
  EXPECT_TRUE(backend.open());  // idempotent

  // Second open blocked by TIOCEXCL.
  bxi_imu::YesenseBackend dup(path_.data(), 921600, rclcpp::get_logger("dup"));
  EXPECT_FALSE(dup.open());

  // Missing device and non-tty regular file fail cleanly.
  bxi_imu::YesenseBackend missing("/dev/nonexistent_yesense_999", 921600, rclcpp::get_logger("m"));
  EXPECT_FALSE(missing.open());
  const std::string reg_path = "/tmp/yesense_not_tty_" + std::to_string(::getpid());
  {std::ofstream out(reg_path); out << "x";}
  bxi_imu::YesenseBackend not_tty(reg_path, 921600, rclcpp::get_logger("nt"));
  EXPECT_FALSE(not_tty.open());
  std::remove(reg_path.c_str());

  // Timeout when idle keeps backend open.
  EXPECT_FALSE(backend.read(sample));
  EXPECT_TRUE(backend.is_open());

  // Closing peer triggers POLLHUP and marks backend closed.
  ::close(master_);
  master_ = -1;
  EXPECT_FALSE(backend.read(sample));
  EXPECT_FALSE(backend.is_open());
  backend.close();
  EXPECT_FALSE(backend.is_open());
}

TEST_F(YesenseStreamTest, DiscardsExcessiveBacklogAbove64KB)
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
        pollfd p{master_, POLLOUT, 0};
        ::poll(&p, 1, 1);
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

TEST_F(YesenseStreamTest, ExportsPluginFactorySymbols)
{
  EXPECT_STREQ(bxi_imu_driver_name(), "yesense");
  std::unique_ptr<bxi_imu::ImuBackend> created(
    bxi_imu_create_backend(path_.data(), 921600, rclcpp::get_logger("factory")));
  ASSERT_NE(created, nullptr);
  EXPECT_EQ(created->name(), "yesense");
  ASSERT_TRUE(created->open());
  created->close();
}

TEST(YesenseDecoderUnitTest, ParsesAllSupportedTlvIdsAndRejectsMalformedTlvs)
{
  yesense::yis_std_out_decoder std_dec;
  unsigned short crc = 0;
  EXPECT_EQ(std_dec.crc_calc(nullptr, 0, &crc), para_err);
  yesense::yis_out_data_t out{};
  EXPECT_EQ(std_dec.data_proc(nullptr, 0, &out), para_err);

  // Build one packet exercising every supported data_id in yis_std_out_decoder.
  std::vector<std::uint8_t> payload;
  auto add_i32s = [&](std::uint8_t id, std::initializer_list<std::int32_t> vals) {
    std::vector<std::uint8_t> body;
    for (std::int32_t v : vals) {append_le<std::int32_t>(body, v);}
    append_tlv(payload, id, body);
  };
  {
    std::vector<std::uint8_t> b;
    append_le<std::int16_t>(b, 2750);  // 27.50 C
    append_tlv(payload, 0x01, b);
  }
  add_i32s(0x10, {1000000, -2000000, 9800000});
  add_i32s(0x20, {5000000, 6000000, 7000000});
  add_i32s(0x30, {1000000, 2000000, 3000000});
  add_i32s(0x31, {1500, -2500, 3500});
  add_i32s(0x40, {10000000, 20000000, 30000000});
  add_i32s(0x41, {1000000, 0, 0, 0});
  {
    std::vector<std::uint8_t> b;
    append_le<std::int64_t>(b, 312345678900LL);   // 31.23456789 deg
    append_le<std::int64_t>(b, 1214567890000LL);  // 121.456789 deg
    append_le<std::int32_t>(b, 55000);            // 55.0 m
    append_tlv(payload, 0x68, b);
  }
  add_i32s(0x70, {1250, -2500, 500});
  append_tlv(payload, 0x80, {0x35});
  {
    std::vector<std::uint8_t> b;
    append_le<std::uint32_t>(b, 10001u);
    append_tlv(payload, 0x51, b);
  }
  {
    std::vector<std::uint8_t> b;
    append_le<std::uint32_t>(b, 10009u);
    append_tlv(payload, 0x52, b);
  }
  auto frame = wrap_yesense_frame(payload, 77);
  ASSERT_EQ(std_dec.data_proc(frame.data(), static_cast<unsigned int>(frame.size()), &out),
    analysis_ok);
  EXPECT_EQ(out.tid, 77u);
  EXPECT_EQ(out.content.valid_flg, 1u);
  EXPECT_NEAR(out.sensor_temp, 27.5f, 1e-4f);
  EXPECT_NEAR(out.acc.z, 9.8f, 1e-4f);
  EXPECT_NEAR(out.gyro.x, 5.0f, 1e-4f);
  EXPECT_NEAR(out.mag_norm.y, 2.0f, 1e-4f);
  EXPECT_NEAR(out.mag_raw.z, 3.5f, 1e-4f);
  EXPECT_NEAR(out.euler.yaw, 30.0f, 1e-4f);
  EXPECT_NEAR(out.quat.q0, 1.0f, 1e-5f);
  EXPECT_NEAR(out.pos.latitude, 31.23456789, 1e-7);
  EXPECT_NEAR(out.pos.longitude, 121.456789, 1e-6);
  EXPECT_NEAR(out.pos.altitude, 55.0f, 1e-4f);
  EXPECT_NEAR(out.vel.vel_e, 1.25f, 1e-4f);
  EXPECT_EQ(out.status.status.byte, 0x35u);
  EXPECT_EQ(out.sample_timestamp, 10001u);
  EXPECT_EQ(out.dataready_timestamp, 10009u);

  // Every data_id with wrong TLV length must clear valid_flg without crashing.
  const std::uint8_t all_ids[] = {
    0x01, 0x10, 0x20, 0x30, 0x31, 0x40, 0x41, 0x68, 0x70, 0x80, 0x51, 0x52, 0xFE};
  for (std::uint8_t id : all_ids) {
    std::vector<std::uint8_t> bad_payload = {id, 0x03, 0x11, 0x22, 0x33};
    auto bad_frame = wrap_yesense_frame(bad_payload, 1);
    yesense::yis_out_data_t bad_out{};
    EXPECT_EQ(std_dec.data_proc(bad_frame.data(), static_cast<unsigned int>(bad_frame.size()),
      &bad_out), analysis_ok);
    EXPECT_EQ(bad_out.content.valid_flg, 0u);
  }

  // Truncated TLV (1 trailing byte) and oversized TLV length must stop safely.
  {
    auto trunc_tlv = wrap_yesense_frame({0x80}, 2);
    yesense::yis_out_data_t t_out{};
    EXPECT_EQ(std_dec.data_proc(trunc_tlv.data(), static_cast<unsigned int>(trunc_tlv.size()),
      &t_out), analysis_ok);
    EXPECT_EQ(t_out.content.valid_flg, 0u);

    auto over_tlv = wrap_yesense_frame({0x10, 0x40, 0x01, 0x02}, 3);
    EXPECT_EQ(std_dec.data_proc(over_tlv.data(), static_cast<unsigned int>(over_tlv.size()),
      &t_out), analysis_ok);
    EXPECT_EQ(t_out.content.valid_flg, 0u);
  }

  // Framing errors: no header, too short (<=7B), incomplete payload.
  std::vector<std::uint8_t> junk = {0x01, 0x02, 0x03};
  EXPECT_EQ(std_dec.data_proc(junk.data(), static_cast<unsigned int>(junk.size()), &out),
    no_header);
  std::vector<std::uint8_t> short_hdr = {0x59, 0x53, 0x01, 0x00, 0x02, 0x00};
  EXPECT_EQ(std_dec.data_proc(short_hdr.data(), static_cast<unsigned int>(short_hdr.size()), &out),
    data_len_err);
  auto truncated_frame = make_imu_frame(1000000, 1);
  EXPECT_EQ(std_dec.data_proc(truncated_frame.data(), 10u, &out), data_len_err);
}

TEST(YesenseDecoderUnitTest, ProtectsRingBufferOverflowAndClearsState)
{
  yesense::yesense_decoder decoder;
  yesense::yis_out_data_t out{};

  // Pure noise without trailing 0x59 clears buffer cleanly.
  std::vector<std::uint8_t> noise(32, 0xAA);
  EXPECT_EQ(decoder.data_proc(noise.data(), static_cast<unsigned int>(noise.size()), &out),
    no_header);

  // Single push larger than DATA_BUF_SIZE (1024B) keeps newest tail and decodes frame.
  const auto tail_frame = make_imu_frame(6000000, 88);
  std::vector<std::uint8_t> huge(1100, 0x00);
  huge.insert(huge.end(), tail_frame.begin(), tail_frame.end());
  ASSERT_EQ(decoder.data_proc(huge.data(), static_cast<unsigned int>(huge.size()), &out),
    analysis_ok);
  EXPECT_EQ(out.tid, 88u);
  EXPECT_NEAR(out.acc.x, 6.0f, 1e-4f);

  // Cumulative overflow across two pushes evicts old partial bytes and decodes new frame.
  decoder.clear_buffer();
  std::vector<std::uint8_t> stalled(900, 0x11);
  stalled[800] = 0x59;
  stalled[801] = 0x53;
  stalled[804] = 250;  // remaining 100B < 257B -> data_len_err keeps 900B buffered
  EXPECT_EQ(decoder.data_proc(stalled.data(), static_cast<unsigned int>(stalled.size()), &out),
    data_len_err);
  std::vector<std::uint8_t> overflow_push(200, 0x22);
  const auto fresh = make_imu_frame(8000000, 99);
  overflow_push.insert(overflow_push.end(), fresh.begin(), fresh.end());
  // First step rejects the stale fake header with crc_err; draining recovers the fresh frame.
  EXPECT_EQ(
    decoder.data_proc(overflow_push.data(), static_cast<unsigned int>(overflow_push.size()), &out),
    crc_err);
  ASSERT_EQ(decoder.data_proc(overflow_push.data(), 0u, &out), analysis_ok);
  EXPECT_EQ(out.tid, 99u);
  EXPECT_NEAR(out.acc.x, 8.0f, 1e-4f);
}

}  // namespace
