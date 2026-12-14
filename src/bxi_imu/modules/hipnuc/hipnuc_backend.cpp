// Copyright 2026 BXI Robotics
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "hipnuc_backend.hpp"

#include <cerrno>
#include <chrono>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <thread>
#include <unistd.h>
#include <utility>

#include <asm/termbits.h>

namespace bxi_imu
{
namespace
{
constexpr double kDegreesToRadians = 0.017453292519943295;
constexpr double kG = 9.8;
constexpr double kMicroTeslaToTesla = 1.0e-6;
constexpr std::size_t kBufferSize = 1024;
constexpr std::size_t kMaxDrainBytes = 64 * 1024;
}

HipnucBackend::HipnucBackend(
  std::string port,
  int baudrate,
  const rclcpp::Logger & logger)
: port_(std::move(port)), baudrate_(baudrate), logger_(logger)
{
}

HipnucBackend::~HipnucBackend()
{
  close();
}

bool HipnucBackend::open()
{
  if (opened_) {
    return true;
  }
  fd_ = open_serial_port();
  if (fd_ < 0) {
    return false;
  }
  raw_ = hipnuc_raw_t{};
  opened_ = true;
  RCLCPP_DEBUG(logger_, "[HW] 已打开 IMU 串口 driver=%s port=%s baud=%d",
    name().c_str(), port_.c_str(), baudrate_);
  return true;
}

void HipnucBackend::close()
{
  opened_ = false;
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

bool HipnucBackend::read(ImuSample & sample)
{
  if (!opened_ || fd_ < 0) {
    return false;
  }

  struct pollfd descriptor {};
  descriptor.fd = fd_;
  descriptor.events = POLLIN;
  const int poll_result = ::poll(&descriptor, 1, 100);
  if (poll_result == 0) {
    return false;
  }
  if (poll_result < 0) {
    if (errno != EINTR && opened_) {
      RCLCPP_ERROR(logger_, "[HW] IMU 串口轮询失败 driver=hipnuc port=%s err=%s",
        port_.c_str(), std::strerror(errno));
      opened_ = false;
    }
    return false;
  }
  if (descriptor.revents & (POLLERR | POLLHUP | POLLNVAL)) {
    if (opened_) {
      RCLCPP_ERROR(logger_, "[HW] IMU 串口不可读 driver=hipnuc port=%s", port_.c_str());
    }
    opened_ = false;
    return false;
  }
  if ((descriptor.revents & POLLIN) == 0) {
    return false;
  }

  bool found = false;
  std::size_t drained_bytes = 0;
  std::size_t complete_frames = 0;
  for (;;) {
    uint8_t buffer[kBufferSize]{};
    const ssize_t count = ::read(fd_, buffer, sizeof(buffer));
    if (count < 0) {
      if (errno == EAGAIN || errno == EWOULDBLOCK) {
        if (complete_frames > 1) {
          static rclcpp::Clock steady_clock(RCL_STEADY_TIME);
          RCLCPP_WARN_THROTTLE(
            logger_, steady_clock, 5000,
            "[HW] 单次读取合并多帧 IMU 数据，采用最新帧 driver=hipnuc frames=%zu",
            complete_frames);
        }
        return found;
      }
      if (errno == EINTR) {
        continue;
      }
      RCLCPP_ERROR(logger_, "[HW] IMU 串口读取失败 driver=hipnuc port=%s err=%s",
        port_.c_str(), std::strerror(errno));
      opened_ = false;
      return false;
    }
    if (count == 0) {
      RCLCPP_ERROR(logger_, "[HW] IMU 串口断开(EOF) driver=hipnuc port=%s", port_.c_str());
      opened_ = false;
      return false;
    }

    drained_bytes += static_cast<std::size_t>(count);
    for (ssize_t index = 0; index < count; ++index) {
      if (decode_byte(buffer[index], sample)) {
        found = true;
        ++complete_frames;
      }
    }

    if (drained_bytes >= kMaxDrainBytes) {
      int queued_bytes = 0;
      if (ioctl(fd_, FIONREAD, &queued_bytes) != 0 || queued_bytes > 0) {
        RCLCPP_WARN(logger_,
          "[HW] IMU 串口积压超限，丢弃旧数据 driver=hipnuc limit_bytes=%zu",
          kMaxDrainBytes);
        if (ioctl(fd_, TCIFLUSH, 0) != 0) {
          RCLCPP_ERROR(logger_, "[HW] 清空 IMU 串口缓存失败 driver=hipnuc err=%s",
            std::strerror(errno));
          opened_ = false;
        }
        raw_ = hipnuc_raw_t{};
        return false;
      }
      return found;
    }
  }
}

bool HipnucBackend::decode_byte(uint8_t byte, ImuSample & sample)
{
  const int result = hipnuc_input(&raw_, byte);
  // The decoder returns 1 only after a complete packet passes CRC and length checks.
  if (result <= 0) {
    return false;
  }

  if (raw_.hi91.tag == 0x91) {
    sample = ImuSample{};
    sample.imu.orientation.w = raw_.hi91.quat[0];
    sample.imu.orientation.x = raw_.hi91.quat[1];
    sample.imu.orientation.y = raw_.hi91.quat[2];
    sample.imu.orientation.z = raw_.hi91.quat[3];
    sample.imu.angular_velocity.x = raw_.hi91.gyr[0] * kDegreesToRadians;
    sample.imu.angular_velocity.y = raw_.hi91.gyr[1] * kDegreesToRadians;
    sample.imu.angular_velocity.z = raw_.hi91.gyr[2] * kDegreesToRadians;
    sample.imu.linear_acceleration.x = raw_.hi91.acc[0] * kG;
    sample.imu.linear_acceleration.y = raw_.hi91.acc[1] * kG;
    sample.imu.linear_acceleration.z = raw_.hi91.acc[2] * kG;
    sample.magnetic.magnetic_field.x = raw_.hi91.mag[0] * kMicroTeslaToTesla;
    sample.magnetic.magnetic_field.y = raw_.hi91.mag[1] * kMicroTeslaToTesla;
    sample.magnetic.magnetic_field.z = raw_.hi91.mag[2] * kMicroTeslaToTesla;
    sample.euler.vector.x = raw_.hi91.roll * kDegreesToRadians;
    sample.euler.vector.y = raw_.hi91.pitch * kDegreesToRadians;
    sample.euler.vector.z = raw_.hi91.yaw * kDegreesToRadians;
    sample.temperature.temperature = raw_.hi91.temp;
    sample.pressure.fluid_pressure = raw_.hi91.air_pressure;
    sample.has_euler = true;
    sample.has_magnetic = true;
    sample.has_temperature = true;
    sample.has_pressure = true;
    sample.device_tick = static_cast<std::uint64_t>(raw_.hi91.system_time);
    sample.device_tick_period_us = 1000;
    sample.device_tick_modulus = std::uint64_t{1} << 32;
    sample.device_tick_kind = 1;
    set_now(sample);
    return true;
  }

  if (raw_.hi83.tag == 0x83) {
    sample = ImuSample{};
    const uint32_t bitmap = raw_.hi83.data_bitmap;
    if (bitmap & HI83_BMAP_QUAT) {
      sample.imu.orientation.w = raw_.hi83.quat[0];
      sample.imu.orientation.x = raw_.hi83.quat[1];
      sample.imu.orientation.y = raw_.hi83.quat[2];
      sample.imu.orientation.z = raw_.hi83.quat[3];
    }
    if (bitmap & HI83_BMAP_GYR_B) {
      sample.imu.angular_velocity.x = raw_.hi83.gyr_b[0];
      sample.imu.angular_velocity.y = raw_.hi83.gyr_b[1];
      sample.imu.angular_velocity.z = raw_.hi83.gyr_b[2];
    }
    if (bitmap & HI83_BMAP_ACC_B) {
      sample.imu.linear_acceleration.x = raw_.hi83.acc_b[0];
      sample.imu.linear_acceleration.y = raw_.hi83.acc_b[1];
      sample.imu.linear_acceleration.z = raw_.hi83.acc_b[2];
    }
    if (bitmap & HI83_BMAP_MAG_B) {
      sample.magnetic.magnetic_field.x = raw_.hi83.mag_b[0] * kMicroTeslaToTesla;
      sample.magnetic.magnetic_field.y = raw_.hi83.mag_b[1] * kMicroTeslaToTesla;
      sample.magnetic.magnetic_field.z = raw_.hi83.mag_b[2] * kMicroTeslaToTesla;
      sample.has_magnetic = true;
    }
    if (bitmap & HI83_BMAP_RPY) {
      sample.euler.vector.x = raw_.hi83.rpy[0] * kDegreesToRadians;
      sample.euler.vector.y = raw_.hi83.rpy[1] * kDegreesToRadians;
      sample.euler.vector.z = raw_.hi83.rpy[2] * kDegreesToRadians;
      sample.has_euler = true;
    }
    if (bitmap & HI83_BMAP_AIR_PRESSURE) {
      sample.pressure.fluid_pressure = raw_.hi83.air_pressure;
      sample.has_pressure = true;
    }
    if (bitmap & HI83_BMAP_TEMPERATURE) {
      sample.temperature.temperature = raw_.hi83.temperature;
      sample.has_temperature = true;
    }
    if (bitmap & HI83_BMAP_SYSTEM_TIME) {
      sample.device_tick = static_cast<std::uint64_t>(raw_.hi83.system_time_us);
      sample.device_tick_period_us = 1;
      sample.device_tick_kind = 2;
    }
    set_now(sample);
    return true;
  }
  return false;
}

void HipnucBackend::set_now(ImuSample & sample) const
{
  const auto stamp = system_clock_.now();
  sample.imu.header.stamp = stamp;
  sample.euler.header.stamp = stamp;
  sample.magnetic.header.stamp = stamp;
  sample.temperature.header.stamp = stamp;
  sample.pressure.header.stamp = stamp;
}

int HipnucBackend::open_serial_port()
{
  const int serial = ::open(port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (serial < 0) {
    if (errno == ENOENT) {
      RCLCPP_DEBUG(logger_, "[HW] IMU 串口不存在 driver=hipnuc port=%s", port_.c_str());
    } else {
      RCLCPP_WARN(logger_, "[HW] 打开 IMU 串口失败 driver=hipnuc port=%s err=%s",
        port_.c_str(), std::strerror(errno));
    }
    return -1;
  }

  // Claim the tty at the kernel level so later open attempts are rejected.
  // The launch owner selection disables hardware_elf3 before this process
  // starts; TIOCEXCL also protects against a second bxi_imu instance.
  if (ioctl(serial, TIOCEXCL) != 0) {
    RCLCPP_WARN(
      logger_, "[HW] 无法独占占用 IMU 串口，可能被其他进程占用 driver=hipnuc port=%s err=%s",
      port_.c_str(), std::strerror(errno));
    ::close(serial);
    return -1;
  }

  struct termios2 settings {};
  if (ioctl(serial, TCGETS2, &settings) != 0) {
    RCLCPP_ERROR(logger_, "[HW] 读取 IMU 串口配置失败 driver=hipnuc port=%s err=%s",
      port_.c_str(), std::strerror(errno));
    ::close(serial);
    return -1;
  }
  settings.c_cflag &= ~CBAUD;
  settings.c_cflag |= BOTHER | CS8 | CREAD | CLOCAL;
  settings.c_cflag &= ~(PARENB | CSTOPB | CRTSCTS);
  settings.c_ispeed = baudrate_;
  settings.c_ospeed = baudrate_;
  settings.c_oflag = 0;
  settings.c_lflag &= ~(ICANON | ECHO | ECHOE | ECHONL | ISIG);
  settings.c_iflag &=
    ~(IXON | IXOFF | IXANY | IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL);
  settings.c_cc[VTIME] = 1;
  settings.c_cc[VMIN] = 0;

  if (ioctl(serial, TCSETS2, &settings) != 0) {
    RCLCPP_ERROR(logger_, "[HW] 设置 IMU 串口参数失败 driver=hipnuc port=%s err=%s",
      port_.c_str(), std::strerror(errno));
    ::close(serial);
    return -1;
  }
  ioctl(serial, TCFLSH, TCIOFLUSH);
  return serial;
}

}  // namespace bxi_imu

extern "C" const char * bxi_imu_driver_name()
{
  return "hipnuc";
}

extern "C" bxi_imu::ImuBackend * bxi_imu_create_backend(
  const std::string & port, int baudrate, const rclcpp::Logger & logger)
{
  return new bxi_imu::HipnucBackend(port, baudrate, logger);
}
