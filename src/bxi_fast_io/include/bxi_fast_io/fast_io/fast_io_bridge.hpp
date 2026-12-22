#ifndef BXI_FAST_IO_FAST_IO_BRIDGE_HPP_
#define BXI_FAST_IO_FAST_IO_BRIDGE_HPP_

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "bxi_fast_io/fast_io/fast_io_state.hpp"

namespace bxi_fast_io {

/**
 * Pure C++17 high-rate ROS 2 I/O bridge running on a dedicated SingleThreadedExecutor
 * thread (zero GIL contention). Handles 1 kHz actuator_states, 500 Hz imu_data,
 * optional motion_commands + motor override subscriptions, and actuators_cmds publishing.
 */
class FastIoBridge {
 public:
  FastIoBridge(
      const std::string& node_name,
      const std::string& topic_prefix,
      const std::string& frame_id = "",
      const std::string& owner_id = "",
      int io_cpu = -1);

  ~FastIoBridge();

  FastIoBridge(const FastIoBridge&) = delete;
  FastIoBridge& operator=(const FastIoBridge&) = delete;

  void close() noexcept;
  bool active() const noexcept;
  bool has_published_cmd() const noexcept;
  int io_cpu() const noexcept;

  bool enable_remote_and_override(
      const std::string& motion_topic = "motion_commands",
      const std::string& override_topic = "",
      double override_timeout_sec = 0.2,
      double override_release_blend_sec = 0.2);

  int32_t joint_count() const noexcept;
  std::vector<std::string> joint_names() const;

  int32_t snapshot_joints(
      float* out_pos,
      float* out_vel,
      int32_t expected_dof,
      int64_t* out_timestamp_ns) const noexcept;

  int32_t snapshot_joints_full(
      float* out_pos,
      float* out_vel,
      float* out_effort,
      int32_t expected_dof,
      uint8_t* out_has_effort,
      int64_t* out_timestamp_ns) const noexcept;

  int32_t snapshot_temperatures(
      float* out_motor_c,
      float* out_driver_c,
      int32_t expected_dof,
      int64_t* out_mono_ns) const noexcept;

  void snapshot_imu(ImuSnapshot* out_imu) const noexcept;
  bool snapshot_motion(MotionCommandSample* out_motion) const noexcept;
  bool pop_motion_edge(MotionCommandSample* out_motion) noexcept;
  void get_diagnostics(FastIoDiagnostics* out_diag, bool reset_window) noexcept;

  bool publish_cmd(
      const float* pos,
      const float* vel,
      const float* torque,
      const float* kp,
      const float* kd,
      int32_t dof,
      int32_t stamp_sec = -1,
      uint32_t stamp_nanosec = 0) noexcept;

  FastIoState* state() noexcept;
  const FastIoState* state() const noexcept;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace bxi_fast_io

#endif  // BXI_FAST_IO_FAST_IO_BRIDGE_HPP_
