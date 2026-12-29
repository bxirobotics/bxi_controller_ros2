#ifndef BXI_FAST_IO_STATE_HPP_
#define BXI_FAST_IO_STATE_HPP_

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <mutex>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "bxi_fast_io/rt_engine/rt_triple_buffer.hpp"

namespace bxi_fast_io {

static constexpr size_t kMaxFastIoDof = 64;
static constexpr size_t kMotionCommandSlots = 21;  // mode + btn_1..10 + axis_1..10

struct ImuSnapshot {
  double quat_xyzw[4]{0.0, 0.0, 0.0, 0.0};
  double gyro[3]{0.0, 0.0, 0.0};
  double accel[3]{0.0, 0.0, 0.0};
  int64_t stamp_ns = 0;
  int64_t last_rx_mono_ns = 0;
  bool received = false;
};

struct FastIoDiagnostics {
  uint64_t joint_rx_count = 0;
  uint64_t joint_invalid_count = 0;
  uint64_t imu_rx_count = 0;
  uint64_t imu_accepted_count = 0;
  uint64_t imu_rejected_count = 0;
  int64_t last_imu_entry_mono_ns = 0;
  int64_t last_imu_accept_mono_ns = 0;
  int64_t max_imu_gap_ns = 0;
  double last_imu_header_age_ms = 0.0;
  bool has_imu_header_age = false;
};

struct JointSnapshotSlot {
  std::array<float, kMaxFastIoDof> pos{};
  std::array<float, kMaxFastIoDof> vel{};
  std::array<float, kMaxFastIoDof> effort{};
  int32_t dof = 0;
  uint8_t has_effort = 0;
  int64_t timestamp_ns = 0;
};

struct TemperatureSnapshotSlot {
  std::array<float, kMaxFastIoDof> motor_c{};
  std::array<float, kMaxFastIoDof> driver_c{};
  int32_t dof = 0;
  int64_t mono_ns = 0;
  uint8_t received = 0;
};

/**
 * MotionCommands snapshot:
 * slot_values[0]      = mode
 * slot_values[1..10]  = btn_1 .. btn_10
 * slot_values[11..20] = axis_1 .. axis_10
 */
struct MotionCommandSample {
  float vel_des[3]{0.0f, 0.0f, 0.0f};  // vx, vy, yawdot
  int32_t slots[kMotionCommandSlots]{};
  int64_t mono_ns = 0;
};

struct OverrideCommandSlot {
  int32_t count = 0;  // 0 = clear/release request
  std::array<int32_t, kMaxFastIoDof> robot_indices{};
  std::array<float, kMaxFastIoDof> qpos{};
  std::array<float, kMaxFastIoDof> kp{};
  std::array<float, kMaxFastIoDof> kd{};
  std::array<float, kMaxFastIoDof> vel{};
  std::array<float, kMaxFastIoDof> torque{};
  int64_t received_mono_ns = 0;
  uint64_t generation = 0;
};

/**
 * Allocation-free C++ equivalent of Python NamedJointCommandOverride.
 * Validates incoming named override commands on the I/O thread and applies
 * timeout + linear release blending on the 50 Hz control thread without locks.
 */
class NativeMotorOverride {
 public:
  void configure(double timeout_sec, double release_blend_sec) noexcept {
    timeout_ns_ = static_cast<int64_t>(std::max(0.0, timeout_sec) * 1e9);
    release_blend_ns_ = static_cast<int64_t>(std::max(0.0, release_blend_sec) * 1e9);
  }

  void clear(int64_t mono_now_ns) noexcept {
    std::lock_guard<std::mutex> lock(submit_mtx_);
    OverrideCommandSlot slot{};
    slot.count = 0;
    slot.received_mono_ns = mono_now_ns;
    slot.generation = ++next_gen_;
    buffer_.publish(slot);
  }

  /**
   * Submit a named override command. Returns 1 on valid submission, 0 if layout
   * not ready yet, -1 on validation error (writes detail to out_err if non-null).
   */
  int submit(
      const std::unordered_map<std::string, size_t>& canonical_index,
      size_t robot_dof,
      const std::vector<std::string>& names,
      const std::vector<float>& pos,
      const std::vector<float>& kp,
      const std::vector<float>& kd,
      const std::vector<float>& vel,
      const std::vector<float>& torque,
      int64_t mono_now_ns,
      std::string* out_err = nullptr) {
    if (names.empty()) {
      if (!pos.empty() || !kp.empty() || !kd.empty() ||
          !vel.empty() || !torque.empty()) {
        if (out_err != nullptr) {
          *out_err =
              "empty actuators_name disables override only when all command "
              "arrays are also empty";
        }
        return -1;
      }
      clear(mono_now_ns);
      return 1;
    }
    if (robot_dof == 0 || robot_dof > kMaxFastIoDof) {
      return 0;
    }
    const size_t m = names.size();
    if (m > robot_dof || pos.size() != m || kp.size() != m || kd.size() != m) {
      if (out_err != nullptr) {
        *out_err = "motor override pos/kp/kd length mismatch";
      }
      return -1;
    }
    if ((!vel.empty() && vel.size() != m) ||
        (!torque.empty() && torque.size() != m)) {
      if (out_err != nullptr) {
        *out_err = "motor override vel/torque length mismatch";
      }
      return -1;
    }

    OverrideCommandSlot slot{};
    slot.count = static_cast<int32_t>(m);
    slot.received_mono_ns = mono_now_ns;
    std::array<uint8_t, kMaxFastIoDof> seen{};

    for (size_t i = 0; i < m; ++i) {
      if (names[i].empty()) {
        if (out_err != nullptr) *out_err = "empty joint name in motor override";
        return -1;
      }
      const auto it = canonical_index.find(names[i]);
      if (it == canonical_index.end()) {
        if (out_err != nullptr) {
          *out_err = "unknown robot joint in motor override: " + names[i];
        }
        return -1;
      }
      const size_t ridx = it->second;
      if (seen[ridx]) {
        if (out_err != nullptr) {
          *out_err = "duplicate joint in motor override: " + names[i];
        }
        return -1;
      }
      seen[ridx] = 1;

      const float p = pos[i];
      const float k_p = kp[i];
      const float k_d = kd[i];
      const float v = vel.empty() ? 0.0f : vel[i];
      const float tq = torque.empty() ? 0.0f : torque[i];
      if (!std::isfinite(p) || !std::isfinite(k_p) || !std::isfinite(k_d) ||
          !std::isfinite(v) || !std::isfinite(tq)) {
        if (out_err != nullptr) *out_err = "non-finite value in motor override";
        return -1;
      }
      if (k_p < 0.0f || k_d < 0.0f) {
        if (out_err != nullptr) *out_err = "negative kp or kd in motor override";
        return -1;
      }

      slot.robot_indices[i] = static_cast<int32_t>(ridx);
      slot.qpos[i] = p;
      slot.kp[i] = k_p;
      slot.kd[i] = k_d;
      slot.vel[i] = v;
      slot.torque[i] = tq;
    }

    std::lock_guard<std::mutex> lock(submit_mtx_);
    slot.generation = ++next_gen_;
    buffer_.publish(slot);
    return 1;
  }

  /**
   * Apply active override or release blend in-place on the outgoing motor arrays.
   * Must be called from the single control thread.
   */
  void apply_in_place(
      float* pos,
      float* vel,
      float* torque,
      float* kp,
      float* kd,
      int32_t dof,
      int64_t mono_now_ns,
      bool permitted) noexcept {
    if (dof <= 0 || dof > static_cast<int32_t>(kMaxFastIoDof)) {
      return;
    }

    OverrideCommandSlot latest{};
    const bool has_published = buffer_.read(&latest);
    if (!has_published && !was_applied_ && !release_active_) {
      return;
    }

    if (has_published && latest.generation != seen_gen_) {
      seen_gen_ = latest.generation;
      active_cmd_ = latest;
      has_active_cmd_ = (latest.count > 0);
      release_active_ = false;
    }

    const bool fresh =
        has_active_cmd_ &&
        (timeout_ns_ == 0 ||
         (mono_now_ns - active_cmd_.received_mono_ns <= timeout_ns_));

    if (fresh && permitted) {
      const int32_t m = active_cmd_.count;
      for (int32_t i = 0; i < m; ++i) {
        const int32_t idx = active_cmd_.robot_indices[i];
        if (idx >= 0 && idx < dof) {
          pos[idx] = active_cmd_.qpos[i];
          kp[idx] = active_cmd_.kp[i];
          kd[idx] = active_cmd_.kd[i];
          vel[idx] = active_cmd_.vel[i];
          torque[idx] = active_cmd_.torque[i];

          last_applied_qpos_[i] = pos[idx];
          last_applied_kp_[i] = kp[idx];
          last_applied_kd_[i] = kd[idx];
          last_applied_vel_[i] = vel[idx];
          last_applied_torque_[i] = torque[idx];
        }
      }
      last_applied_indices_ = active_cmd_.robot_indices;
      last_applied_count_ = m;
      was_applied_ = true;
      release_active_ = false;
      return;
    }

    if (!permitted) {
      was_applied_ = false;
      release_active_ = false;
      return;
    }

    if (was_applied_) {
      was_applied_ = false;
      if (last_applied_count_ > 0 && release_blend_ns_ > 0) {
        release_started_ns_ = mono_now_ns;
        release_active_ = true;
      } else {
        release_active_ = false;
      }
    }

    if (!release_active_) {
      return;
    }

    const int64_t elapsed = std::max<int64_t>(0, mono_now_ns - release_started_ns_);
    if (release_blend_ns_ <= 0 || elapsed >= release_blend_ns_) {
      release_active_ = false;
      last_applied_count_ = 0;
      return;
    }

    const float alpha =
        static_cast<float>(static_cast<double>(elapsed) /
                           static_cast<double>(release_blend_ns_));
    const float one_minus = 1.0f - alpha;
    for (int32_t i = 0; i < last_applied_count_; ++i) {
      const int32_t idx = last_applied_indices_[i];
      if (idx >= 0 && idx < dof) {
        pos[idx] = one_minus * last_applied_qpos_[i] + alpha * pos[idx];
        kp[idx] = one_minus * last_applied_kp_[i] + alpha * kp[idx];
        kd[idx] = one_minus * last_applied_kd_[i] + alpha * kd[idx];
        vel[idx] = one_minus * last_applied_vel_[i] + alpha * vel[idx];
        torque[idx] = one_minus * last_applied_torque_[i] + alpha * torque[idx];
      }
    }
  }

 private:
  int64_t timeout_ns_ = 200000000LL;        // 0.2 s
  int64_t release_blend_ns_ = 200000000LL;  // 0.2 s

  std::mutex submit_mtx_;
  uint64_t next_gen_ = 0;
  LatestSnapshotBuffer<OverrideCommandSlot, 8> buffer_;

  // Control-thread local state
  uint64_t seen_gen_ = 0;
  bool has_active_cmd_ = false;
  OverrideCommandSlot active_cmd_{};
  bool was_applied_ = false;
  bool release_active_ = false;
  int64_t release_started_ns_ = 0;
  int32_t last_applied_count_ = 0;
  std::array<int32_t, kMaxFastIoDof> last_applied_indices_{};
  std::array<float, kMaxFastIoDof> last_applied_qpos_{};
  std::array<float, kMaxFastIoDof> last_applied_kp_{};
  std::array<float, kMaxFastIoDof> last_applied_kd_{};
  std::array<float, kMaxFastIoDof> last_applied_vel_{};
  std::array<float, kMaxFastIoDof> last_applied_torque_{};
};

/**
 * Hardware-level deterministic safety checks (orientation tilt & IMU timeout).
 */
class SafetyWatchdog {
 public:
  static bool IsOrientationUnsafe(
      const double quat_xyzw[4],
      double limit_rad = 1.0471975511965976 /* pi / 3 */,
      double* out_roll_rad = nullptr,
      double* out_pitch_rad = nullptr) noexcept {
    const double x = quat_xyzw[0];
    const double y = quat_xyzw[1];
    const double z = quat_xyzw[2];
    const double w = quat_xyzw[3];
    const double roll =
        std::atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y));
    double sin_pitch = 2.0 * (w * y - z * x);
    if (sin_pitch > 1.0) {
      sin_pitch = 1.0;
    } else if (sin_pitch < -1.0) {
      sin_pitch = -1.0;
    }
    const double pitch = std::asin(sin_pitch);
    if (out_roll_rad != nullptr) *out_roll_rad = roll;
    if (out_pitch_rad != nullptr) *out_pitch_rad = pitch;
    return std::fabs(roll) > limit_rad || std::fabs(pitch) > limit_rad;
  }

  static bool IsTimedOut(
      bool enabled,
      bool received,
      int64_t last_rx_mono_ns,
      int64_t now_mono_ns,
      int64_t timeout_ns) noexcept {
    if (!enabled || !received || last_rx_mono_ns <= 0 || timeout_ns <= 0) {
      return false;
    }
    return (now_mono_ns - last_rx_mono_ns) >= timeout_ns;
  }

  static bool IsImuTimedOut(
      bool imu_required,
      bool imu_received,
      int64_t last_rx_mono_ns,
      int64_t now_mono_ns,
      int64_t timeout_ns) noexcept {
    return IsTimedOut(imu_required, imu_received, last_rx_mono_ns, now_mono_ns, timeout_ns);
  }
};

/**
 * Lock-free-read sensor & remote state hub.
 *
 * STRICT INVARIANTS:
 * 1. NO filtering / smoothing on pos, vel, effort, quat, gyro, or accel
 *    (bit-exact passthrough of raw hardware samples).
 * 2. NO quaternion renormalization (trusts hardware-normalized IMU output;
 *    only checks finiteness and 0.9 <= norm <= 1.1 validity gate).
 * 3. Readers (`snapshot_*`) use wait-free SPMC LatestSnapshotBuffer without
 *    taking any mutex or spinning on an active writer.
 */
class FastIoState {
 public:
  bool update_joints(
      const std::vector<std::string>& names,
      const std::vector<double>& position,
      const std::vector<double>& velocity,
      int64_t timestamp_ns) {
    static const std::vector<double> kEmptyEffort;
    return update_joints(names, position, velocity, kEmptyEffort, timestamp_ns);
  }

  bool update_joints(
      const std::vector<std::string>& names,
      const std::vector<double>& position,
      const std::vector<double>& velocity,
      const std::vector<double>& effort,
      int64_t timestamp_ns) {
    static const std::vector<double> kEmptyTemp;
    return update_joints(
        names, position, velocity, effort, kEmptyTemp, kEmptyTemp, timestamp_ns, 0);
  }

  bool update_joints(
      const std::vector<std::string>& names,
      const std::vector<double>& position,
      const std::vector<double>& velocity,
      const std::vector<double>& effort,
      const std::vector<double>& motor_temperature,
      const std::vector<double>& driver_temperature,
      int64_t timestamp_ns,
      int64_t mono_now_ns) {
    const size_t n = names.size();
    if (n == 0 || n > kMaxFastIoDof ||
        position.size() != n || velocity.size() != n) {
      joint_invalid_count_.fetch_add(1, std::memory_order_relaxed);
      return false;
    }

    std::lock_guard<std::mutex> write_lock(writer_mutex_);
    joint_rx_count_.fetch_add(1, std::memory_order_relaxed);

    if (!joint_ready_.load(std::memory_order_relaxed)) {
      std::unordered_set<std::string> seen;
      seen.reserve(n);
      for (const auto& name : names) {
        if (name.empty() || !seen.insert(name).second) {
          joint_invalid_count_.fetch_add(1, std::memory_order_relaxed);
          return false;
        }
      }
      canonical_names_ = names;
      canonical_index_.clear();
      canonical_index_.reserve(n);
      for (size_t i = 0; i < n; ++i) {
        canonical_index_[canonical_names_[i]] = i;
      }
      last_incoming_names_ = names;
      incoming_is_identity_ = true;
      incoming_remap_.resize(n);
      for (size_t i = 0; i < n; ++i) {
        incoming_remap_[i] = i;
      }
    } else if (n != canonical_names_.size()) {
      joint_invalid_count_.fetch_add(1, std::memory_order_relaxed);
      return false;
    } else {
      bool same_order = true;
      for (size_t i = 0; i < n; ++i) {
        const auto& a = names[i];
        const auto& b = last_incoming_names_[i];
        if (a.size() != b.size() ||
            (a.size() > 0 && (a.front() != b.front() || a.back() != b.back() || a != b))) {
          same_order = false;
          break;
        }
      }
      if (!same_order) {
        std::vector<size_t> remap(n, 0);
        std::vector<uint8_t> covered(n, 0);
        bool is_identity = true;
        for (size_t i = 0; i < n; ++i) {
          const auto it = canonical_index_.find(names[i]);
          if (it == canonical_index_.end() || covered[it->second]) {
            joint_invalid_count_.fetch_add(1, std::memory_order_relaxed);
            return false;
          }
          covered[it->second] = 1;
          remap[i] = it->second;
          if (it->second != i) {
            is_identity = false;
          }
        }
        last_incoming_names_ = names;
        incoming_remap_ = std::move(remap);
        incoming_is_identity_ = is_identity;
      }
    }

    const bool has_effort = (effort.size() == n);
    // Raw bit-exact passthrough directly into target snapshot slot (only n floats).
    joint_snapshots_.publish_with([&](JointSnapshotSlot& slot) noexcept {
      slot.dof = static_cast<int32_t>(n);
      slot.timestamp_ns = timestamp_ns;
      if (incoming_is_identity_) {
        for (size_t i = 0; i < n; ++i) {
          slot.pos[i] = static_cast<float>(position[i]);
          slot.vel[i] = static_cast<float>(velocity[i]);
          if (has_effort) {
            slot.effort[i] = static_cast<float>(effort[i]);
          }
        }
      } else {
        for (size_t i = 0; i < n; ++i) {
          const size_t dst = incoming_remap_[i];
          slot.pos[dst] = static_cast<float>(position[i]);
          slot.vel[dst] = static_cast<float>(velocity[i]);
          if (has_effort) {
            slot.effort[dst] = static_cast<float>(effort[i]);
          }
        }
      }
      // Effort is optional. A recycled slot may hold a much older sample.
      if (has_effort) {
        std::copy_n(slot.effort.begin(), n, last_effort_.begin());
        ever_had_effort_ = 1;
      } else if (ever_had_effort_) {
        std::copy_n(last_effort_.begin(), n, slot.effort.begin());
      }
      slot.has_effort = ever_had_effort_;
    });
    const bool has_motor_temp = (motor_temperature.size() == n);
    const bool has_driver_temp = (driver_temperature.size() == n);
    if (has_motor_temp || has_driver_temp) {
      temp_snapshots_.publish_with([&](TemperatureSnapshotSlot& slot) noexcept {
        slot.dof = static_cast<int32_t>(n);
        slot.mono_ns = mono_now_ns;
        slot.received = 1;
        constexpr float kNan = std::numeric_limits<float>::quiet_NaN();
        if (incoming_is_identity_) {
          for (size_t i = 0; i < n; ++i) {
            slot.motor_c[i] = has_motor_temp ? static_cast<float>(motor_temperature[i]) : kNan;
            slot.driver_c[i] = has_driver_temp ? static_cast<float>(driver_temperature[i]) : kNan;
          }
        } else {
          for (size_t i = 0; i < n; ++i) {
            const size_t dst = incoming_remap_[i];
            slot.motor_c[dst] = has_motor_temp ? static_cast<float>(motor_temperature[i]) : kNan;
            slot.driver_c[dst] = has_driver_temp ? static_cast<float>(driver_temperature[i]) : kNan;
          }
        }
      });
    }
    if (mono_now_ns > 0) {
      last_joint_rx_mono_ns_.store(mono_now_ns, std::memory_order_release);
    }
    if (!joint_ready_.load(std::memory_order_relaxed)) {
      canonical_dof_.store(static_cast<int32_t>(n), std::memory_order_release);
      joint_ready_.store(true, std::memory_order_release);
    }
    return true;
  }

  bool update_imu(
      double qx, double qy, double qz, double qw,
      double gx, double gy, double gz,
      double ax, double ay, double az,
      int64_t stamp_ns,
      int64_t wall_now_ns,
      int64_t mono_now_ns) {
    const double norm = std::sqrt(qw * qw + qx * qx + qy * qy + qz * qz);
    const bool valid =
        std::isfinite(norm) && norm >= 0.9 && norm <= 1.1 &&
        std::isfinite(gx) && std::isfinite(gy) && std::isfinite(gz) &&
        std::isfinite(ax) && std::isfinite(ay) && std::isfinite(az);

    std::lock_guard<std::mutex> write_lock(imu_writer_mutex_);
    imu_rx_count_.fetch_add(1, std::memory_order_relaxed);

    const int64_t prev_entry = last_imu_entry_mono_ns_.load(std::memory_order_relaxed);
    if (prev_entry > 0 && mono_now_ns >= prev_entry) {
      const int64_t gap = mono_now_ns - prev_entry;
      int64_t cur_max = max_imu_gap_ns_.load(std::memory_order_relaxed);
      while (gap > cur_max &&
             !max_imu_gap_ns_.compare_exchange_weak(
                 cur_max, gap, std::memory_order_relaxed)) {
      }
    }
    last_imu_entry_mono_ns_.store(mono_now_ns, std::memory_order_relaxed);

    if (stamp_ns > 0 && wall_now_ns > 0) {
      last_imu_header_age_ns_.store(wall_now_ns - stamp_ns, std::memory_order_relaxed);
      has_imu_header_age_.store(true, std::memory_order_release);
    }

    if (!valid) {
      imu_rejected_count_.fetch_add(1, std::memory_order_relaxed);
      return false;
    }

    // Raw passthrough: NO renormalization of quaternion or filtering of gyro/accel.
    ImuSnapshot sample{};
    sample.quat_xyzw[0] = qx;
    sample.quat_xyzw[1] = qy;
    sample.quat_xyzw[2] = qz;
    sample.quat_xyzw[3] = qw;
    sample.gyro[0] = gx;
    sample.gyro[1] = gy;
    sample.gyro[2] = gz;
    sample.accel[0] = ax;
    sample.accel[1] = ay;
    sample.accel[2] = az;
    sample.stamp_ns = stamp_ns;
    sample.last_rx_mono_ns = mono_now_ns;
    sample.received = true;

    imu_snapshots_.publish(sample);
    imu_accepted_count_.fetch_add(1, std::memory_order_relaxed);
    last_imu_accept_mono_ns_.store(mono_now_ns, std::memory_order_release);
    return true;
  }

  static constexpr int64_t kDefaultMotionCmdTimeoutNs = 1000000000LL;  // 1.0 s 速度指令超时归零保持站立

  void set_motion_command_timeout_ns(int64_t timeout_ns) noexcept {
    motion_cmd_timeout_ns_.store(
        timeout_ns > 0 ? timeout_ns : 0, std::memory_order_release);
  }

  int64_t motion_command_timeout_ns() const noexcept {
    return motion_cmd_timeout_ns_.load(std::memory_order_acquire);
  }

  void update_motion_command(const MotionCommandSample& sample) noexcept {
    motion_cmd_snapshots_.publish(sample);
    // The ROS producer detects edges. Only the control-plane callback dequeues.
    if (std::memcmp(last_slots_, sample.slots, sizeof(last_slots_)) != 0 &&
        motion_cmd_edge_queue_.push(sample)) {
      std::memcpy(last_slots_, sample.slots, sizeof(last_slots_));
    }
  }

  bool has_motion_command_edge() const noexcept {
    return !motion_cmd_edge_queue_.empty();
  }

  bool snapshot_motion_command(
      MotionCommandSample* out, int64_t now_mono_ns = 0) const noexcept {
    if (!motion_cmd_snapshots_.read(out)) {
      return false;
    }
    const int64_t timeout_ns =
        motion_cmd_timeout_ns_.load(std::memory_order_acquire);
    if (timeout_ns > 0 && out->mono_ns > 0 && now_mono_ns > 0 &&
        (now_mono_ns - out->mono_ns) >= timeout_ns) {
      out->vel_des[0] = 0.0f;
      out->vel_des[1] = 0.0f;
      out->vel_des[2] = 0.0f;
    }
    return true;
  }

  void discard_motion_edges() noexcept { motion_cmd_edge_queue_.clear(); }

  bool pop_motion_command_edge(MotionCommandSample* out) noexcept {
    return motion_cmd_edge_queue_.pop(out);
  }

  int submit_motor_override(
      const std::vector<std::string>& names,
      const std::vector<float>& pos,
      const std::vector<float>& kp,
      const std::vector<float>& kd,
      const std::vector<float>& vel,
      const std::vector<float>& torque,
      int64_t mono_now_ns,
      std::string* out_err = nullptr) {
    if (!joint_ready_.load(std::memory_order_acquire)) {
      if (names.empty() && pos.empty() && kp.empty() && kd.empty() &&
          vel.empty() && torque.empty()) {
        motor_override_.clear(mono_now_ns);
        return 1;
      }
      return 0;
    }
    // `canonical_index_` is immutable once `joint_ready_` becomes true.
    return motor_override_.submit(
        canonical_index_,
        static_cast<size_t>(canonical_dof_.load(std::memory_order_relaxed)),
        names, pos, kp, kd, vel, torque, mono_now_ns, out_err);
  }

  NativeMotorOverride& motor_override() noexcept { return motor_override_; }

  int64_t last_joint_rx_mono_ns() const noexcept {
    return last_joint_rx_mono_ns_.load(std::memory_order_acquire);
  }

  int32_t joint_count() const noexcept {
    return joint_ready_.load(std::memory_order_acquire)
               ? canonical_dof_.load(std::memory_order_relaxed)
               : 0;
  }

  std::vector<std::string> copy_canonical_names() const {
    if (!joint_ready_.load(std::memory_order_acquire)) {
      return {};
    }
    // Immutable after `joint_ready_` release-store.
    return canonical_names_;
  }

  int32_t snapshot_joints(
      float* out_pos,
      float* out_vel,
      int32_t expected_dof,
      int64_t* out_timestamp_ns) const noexcept {
    if (out_pos == nullptr || out_vel == nullptr) {
      return -1;
    }
    return snapshot_joints_full(
        out_pos, out_vel, nullptr, expected_dof, nullptr, out_timestamp_ns);
  }

  int32_t snapshot_joints_full(
      float* out_pos,
      float* out_vel,
      float* out_effort,
      int32_t expected_dof,
      uint8_t* out_has_effort,
      int64_t* out_timestamp_ns) const noexcept {
    if (expected_dof <= 0) {
      return -1;
    }
    if (!joint_ready_.load(std::memory_order_acquire)) {
      if (out_has_effort != nullptr) {
        *out_has_effort = 0;
      }
      return 0;
    }
    if (canonical_dof_.load(std::memory_order_relaxed) != expected_dof) {
      return -1;
    }

    const size_t bytes = static_cast<size_t>(expected_dof) * sizeof(float);
    const bool ok = joint_snapshots_.read_with([&](const JointSnapshotSlot& slot) noexcept {
      if (out_pos != nullptr) {
        std::memcpy(out_pos, slot.pos.data(), bytes);
      }
      if (out_vel != nullptr) {
        std::memcpy(out_vel, slot.vel.data(), bytes);
      }
      if (out_effort != nullptr) {
        if (slot.has_effort) {
          std::memcpy(out_effort, slot.effort.data(), bytes);
        } else {
          std::memset(out_effort, 0, bytes);
        }
      }
      if (out_has_effort != nullptr) {
        *out_has_effort = slot.has_effort;
      }
      if (out_timestamp_ns != nullptr) {
        *out_timestamp_ns = slot.timestamp_ns;
      }
    });
    if (!ok) {
      if (out_has_effort != nullptr) {
        *out_has_effort = 0;
      }
      return 0;
    }
    return 1;
  }

  int32_t snapshot_temperatures(
      float* out_motor_c,
      float* out_driver_c,
      int32_t expected_dof,
      int64_t* out_mono_ns) const noexcept {
    if (expected_dof <= 0 || out_motor_c == nullptr || out_driver_c == nullptr) {
      return -1;
    }
    if (!joint_ready_.load(std::memory_order_acquire)) {
      return 0;
    }
    if (canonical_dof_.load(std::memory_order_relaxed) != expected_dof) {
      return -1;
    }
    const size_t bytes = static_cast<size_t>(expected_dof) * sizeof(float);
    uint8_t received = 0;
    const bool ok = temp_snapshots_.read_with([&](const TemperatureSnapshotSlot& slot) noexcept {
      received = slot.received;
      if (slot.received && slot.dof == expected_dof) {
        std::memcpy(out_motor_c, slot.motor_c.data(), bytes);
        std::memcpy(out_driver_c, slot.driver_c.data(), bytes);
        if (out_mono_ns != nullptr) {
          *out_mono_ns = slot.mono_ns;
        }
      }
    });
    return (ok && received) ? 1 : 0;
  }

  bool try_snapshot_imu(ImuSnapshot* out_imu) const noexcept {
    return imu_snapshots_.read(out_imu);
  }

  void snapshot_imu(ImuSnapshot* out_imu) const noexcept {
    if (out_imu == nullptr) {
      return;
    }
    ImuSnapshot slot{};
    if (imu_snapshots_.read(&slot)) {
      *out_imu = slot;
    } else {
      *out_imu = ImuSnapshot{};
    }
  }

  void get_diagnostics(FastIoDiagnostics* out_diag, bool reset_window) noexcept {
    if (out_diag == nullptr) {
      return;
    }
    out_diag->joint_rx_count = joint_rx_count_.load(std::memory_order_relaxed);
    out_diag->joint_invalid_count =
        joint_invalid_count_.load(std::memory_order_relaxed);
    out_diag->imu_rx_count = imu_rx_count_.load(std::memory_order_relaxed);
    out_diag->imu_accepted_count =
        imu_accepted_count_.load(std::memory_order_relaxed);
    out_diag->imu_rejected_count =
        imu_rejected_count_.load(std::memory_order_relaxed);
    out_diag->last_imu_entry_mono_ns =
        last_imu_entry_mono_ns_.load(std::memory_order_relaxed);
    out_diag->last_imu_accept_mono_ns =
        last_imu_accept_mono_ns_.load(std::memory_order_relaxed);
    if (reset_window) {
      out_diag->max_imu_gap_ns =
          max_imu_gap_ns_.exchange(0, std::memory_order_relaxed);
    } else {
      out_diag->max_imu_gap_ns =
          max_imu_gap_ns_.load(std::memory_order_relaxed);
    }
    const bool has_age = has_imu_header_age_.load(std::memory_order_acquire);
    out_diag->has_imu_header_age = has_age;
    out_diag->last_imu_header_age_ms =
        has_age
            ? static_cast<double>(
                  last_imu_header_age_ns_.load(std::memory_order_relaxed)) /
                  1e6
            : 0.0;
  }

 private:
  // Writer-only locks serialize concurrent writer calls (if any); readers NEVER lock!
  std::mutex writer_mutex_;
  std::mutex imu_writer_mutex_;

  std::atomic<bool> joint_ready_{false};
  std::atomic<int32_t> canonical_dof_{0};

  // Immutable once `joint_ready_` transitions to true:
  std::vector<std::string> canonical_names_;
  std::unordered_map<std::string, size_t> canonical_index_;

  // Writer-private remap cache:
  std::vector<std::string> last_incoming_names_;
  std::vector<size_t> incoming_remap_;
  bool incoming_is_identity_ = true;
  uint8_t ever_had_effort_ = 0;
  std::array<float, kMaxFastIoDof> last_effort_{};

  // Wait-free SPMC latest-value buffers (4 cache-line-aligned slots):
  LatestSnapshotBuffer<JointSnapshotSlot, 4> joint_snapshots_;
  LatestSnapshotBuffer<TemperatureSnapshotSlot, 4> temp_snapshots_;
  LatestSnapshotBuffer<ImuSnapshot, 4> imu_snapshots_;
  LatestSnapshotBuffer<MotionCommandSample, 4> motion_cmd_snapshots_;
  std::atomic<int64_t> motion_cmd_timeout_ns_{kDefaultMotionCmdTimeoutNs};
  int32_t last_slots_[kMotionCommandSlots]{};
  SpscRingQueue<MotionCommandSample, 128> motion_cmd_edge_queue_;
  NativeMotorOverride motor_override_;

  // Atomic diagnostics counters:
  std::atomic<uint64_t> joint_rx_count_{0};
  std::atomic<uint64_t> joint_invalid_count_{0};
  std::atomic<int64_t> last_joint_rx_mono_ns_{0};
  std::atomic<uint64_t> imu_rx_count_{0};
  std::atomic<uint64_t> imu_accepted_count_{0};
  std::atomic<uint64_t> imu_rejected_count_{0};
  std::atomic<int64_t> last_imu_entry_mono_ns_{0};
  std::atomic<int64_t> last_imu_accept_mono_ns_{0};
  std::atomic<int64_t> max_imu_gap_ns_{0};
  std::atomic<int64_t> last_imu_header_age_ns_{0};
  std::atomic<bool> has_imu_header_age_{false};
};

}  // namespace bxi_fast_io

#endif  // BXI_FAST_IO_STATE_HPP_
