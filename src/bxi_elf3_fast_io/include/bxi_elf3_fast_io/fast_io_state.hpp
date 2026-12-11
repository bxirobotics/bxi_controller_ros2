#ifndef BXI_ELF3_FAST_IO_STATE_HPP_
#define BXI_ELF3_FAST_IO_STATE_HPP_

#include <cmath>
#include <cstdint>
#include <cstring>
#include <mutex>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "bxi_elf3_fast_io/fast_io_c_api.h"

namespace bxi_elf3_fast_io {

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
    const size_t n = names.size();
    if (n == 0 || position.size() != n || velocity.size() != n) {
      std::lock_guard<std::mutex> lock(mutex_);
      ++joint_invalid_count_;
      return false;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    ++joint_rx_count_;

    if (!joint_ready_) {
      std::unordered_set<std::string> seen;
      seen.reserve(n);
      for (const auto& name : names) {
        if (name.empty() || !seen.insert(name).second) {
          ++joint_invalid_count_;
          return false;
        }
      }
      canonical_names_ = names;
      canonical_index_.clear();
      canonical_index_.reserve(n);
      for (size_t i = 0; i < n; ++i) {
        canonical_index_[canonical_names_[i]] = i;
      }
      joined_names_.clear();
      for (size_t i = 0; i < n; ++i) {
        if (i > 0) {
          joined_names_.push_back('\n');
        }
        joined_names_.append(canonical_names_[i]);
      }
      last_incoming_names_ = names;
      incoming_is_identity_ = true;
      incoming_remap_.resize(n);
      for (size_t i = 0; i < n; ++i) {
        incoming_remap_[i] = i;
      }
      pos_.resize(n, 0.0f);
      vel_.resize(n, 0.0f);
      effort_.resize(n, 0.0f);
      joint_ready_ = true;
    } else if (n != canonical_names_.size()) {
      ++joint_invalid_count_;
      return false;
    } else if (names != last_incoming_names_) {
      // Slow path: incoming joint order changed; validate and rebuild remap.
      std::vector<size_t> remap(n, 0);
      std::vector<uint8_t> covered(n, 0);
      bool is_identity = true;
      for (size_t i = 0; i < n; ++i) {
        auto it = canonical_index_.find(names[i]);
        if (it == canonical_index_.end() || covered[it->second]) {
          ++joint_invalid_count_;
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

    const bool has_effort = (effort.size() == n);
    if (incoming_is_identity_) {
      for (size_t i = 0; i < n; ++i) {
        pos_[i] = static_cast<float>(position[i]);
        vel_[i] = static_cast<float>(velocity[i]);
        if (has_effort) {
          effort_[i] = static_cast<float>(effort[i]);
        }
      }
    } else {
      for (size_t i = 0; i < n; ++i) {
        const size_t dst = incoming_remap_[i];
        pos_[dst] = static_cast<float>(position[i]);
        vel_[dst] = static_cast<float>(velocity[i]);
        if (has_effort) {
          effort_[dst] = static_cast<float>(effort[i]);
        }
      }
    }
    if (has_effort) {
      effort_ready_ = true;
    }
    joint_timestamp_ns_ = timestamp_ns;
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

    std::lock_guard<std::mutex> lock(mutex_);
    ++imu_rx_count_;
    if (last_imu_entry_mono_ns_ > 0 && mono_now_ns >= last_imu_entry_mono_ns_) {
      const int64_t gap = mono_now_ns - last_imu_entry_mono_ns_;
      if (gap > max_imu_gap_ns_) {
        max_imu_gap_ns_ = gap;
      }
    }
    last_imu_entry_mono_ns_ = mono_now_ns;
    if (stamp_ns > 0 && wall_now_ns > 0) {
      last_imu_header_age_ms_ = static_cast<double>(wall_now_ns - stamp_ns) / 1e6;
      has_imu_header_age_ = true;
    }

    if (!valid) {
      ++imu_rejected_count_;
      return false;
    }

    imu_.quat_xyzw[0] = qx;
    imu_.quat_xyzw[1] = qy;
    imu_.quat_xyzw[2] = qz;
    imu_.quat_xyzw[3] = qw;
    imu_.gyro[0] = gx;
    imu_.gyro[1] = gy;
    imu_.gyro[2] = gz;
    imu_.accel[0] = ax;
    imu_.accel[1] = ay;
    imu_.accel[2] = az;
    imu_.stamp_ns = stamp_ns;
    imu_.last_rx_mono_ns = mono_now_ns;
    imu_.received = 1;
    ++imu_accepted_count_;
    last_imu_accept_mono_ns_ = mono_now_ns;
    return true;
  }

  int32_t joint_count() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return joint_ready_ ? static_cast<int32_t>(canonical_names_.size()) : 0;
  }

  std::vector<std::string> copy_canonical_names() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return canonical_names_;
  }

  int32_t copy_joint_names(char* out_buf, size_t buf_size) const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!joint_ready_) {
      return 0;
    }
    const size_t len = joined_names_.size();
    if (out_buf == nullptr || buf_size < len + 1) {
      return -static_cast<int32_t>(len + 1);
    }
    std::memcpy(out_buf, joined_names_.data(), len);
    out_buf[len] = '\0';
    return static_cast<int32_t>(len);
  }

  int32_t snapshot_joints(
      float* out_pos,
      float* out_vel,
      int32_t expected_dof,
      int64_t* out_timestamp_ns) const {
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
      int64_t* out_timestamp_ns) const {
    if (expected_dof <= 0) {
      return -1;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (!joint_ready_) {
      if (out_has_effort != nullptr) {
        *out_has_effort = 0;
      }
      return 0;
    }
    if (static_cast<int32_t>(pos_.size()) != expected_dof) {
      return -1;
    }
    const size_t bytes = static_cast<size_t>(expected_dof) * sizeof(float);
    if (out_pos != nullptr) {
      std::memcpy(out_pos, pos_.data(), bytes);
    }
    if (out_vel != nullptr) {
      std::memcpy(out_vel, vel_.data(), bytes);
    }
    if (out_effort != nullptr) {
      std::memcpy(out_effort, effort_.data(), bytes);
    }
    if (out_has_effort != nullptr) {
      *out_has_effort = effort_ready_ ? 1 : 0;
    }
    if (out_timestamp_ns != nullptr) {
      *out_timestamp_ns = joint_timestamp_ns_;
    }
    return 1;
  }

  void snapshot_imu(BxiFastIoImuSnapshot* out_imu) const {
    if (out_imu == nullptr) {
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    *out_imu = imu_;
  }

  void get_diagnostics(BxiFastIoDiagnostics* out_diag, bool reset_window) {
    if (out_diag == nullptr) {
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    out_diag->joint_rx_count = joint_rx_count_;
    out_diag->joint_invalid_count = joint_invalid_count_;
    out_diag->imu_rx_count = imu_rx_count_;
    out_diag->imu_accepted_count = imu_accepted_count_;
    out_diag->imu_rejected_count = imu_rejected_count_;
    out_diag->last_imu_entry_mono_ns = last_imu_entry_mono_ns_;
    out_diag->last_imu_accept_mono_ns = last_imu_accept_mono_ns_;
    out_diag->max_imu_gap_ns = max_imu_gap_ns_;
    out_diag->last_imu_header_age_ms = last_imu_header_age_ms_;
    out_diag->has_imu_header_age = has_imu_header_age_ ? 1 : 0;
    std::memset(out_diag->reserved, 0, sizeof(out_diag->reserved));
    if (reset_window) {
      max_imu_gap_ns_ = 0;
    }
  }

 private:
  mutable std::mutex mutex_;
  bool joint_ready_ = false;
  std::vector<std::string> canonical_names_;
  std::unordered_map<std::string, size_t> canonical_index_;
  std::string joined_names_;
  std::vector<std::string> last_incoming_names_;
  std::vector<size_t> incoming_remap_;
  bool incoming_is_identity_ = true;
  std::vector<float> pos_;
  std::vector<float> vel_;
  std::vector<float> effort_;
  bool effort_ready_ = false;
  int64_t joint_timestamp_ns_ = 0;

  BxiFastIoImuSnapshot imu_{};

  uint64_t joint_rx_count_ = 0;
  uint64_t joint_invalid_count_ = 0;
  uint64_t imu_rx_count_ = 0;
  uint64_t imu_accepted_count_ = 0;
  uint64_t imu_rejected_count_ = 0;
  int64_t last_imu_entry_mono_ns_ = 0;
  int64_t last_imu_accept_mono_ns_ = 0;
  int64_t max_imu_gap_ns_ = 0;
  double last_imu_header_age_ms_ = 0.0;
  bool has_imu_header_age_ = false;
};

}  // namespace bxi_elf3_fast_io

#endif  // BXI_ELF3_FAST_IO_STATE_HPP_
