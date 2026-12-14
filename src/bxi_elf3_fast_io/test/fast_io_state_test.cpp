#include "bxi_elf3_fast_io/fast_io_state.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

#ifdef USE_GTEST
#include <gtest/gtest.h>
#endif

namespace {

bool run_all_checks() {
  using bxi_elf3_fast_io::FastIoState;
  FastIoState state;

  // 1. Not ready initially.
  if (state.joint_count() != 0) return false;
  float pos[3] = {0, 0, 0};
  float vel[3] = {0, 0, 0};
  int64_t ts = 0;
  if (state.snapshot_joints(pos, vel, 3, &ts) != 0) return false;

  // 2. Reject invalid joint frame (mismatched lengths or duplicates).
  if (state.update_joints({"j0", "j1"}, {1.0}, {0.0, 0.0}, 100)) return false;
  if (state.update_joints({"j0", "j0"}, {1.0, 2.0}, {0.0, 0.0}, 101)) return false;

  // 3. First valid frame locks canonical layout.
  if (!state.update_joints({"j0", "j1", "j2"}, {1.0, 2.0, 3.0}, {0.1, 0.2, 0.3}, 1000)) {
    return false;
  }
  if (state.joint_count() != 3) return false;

  char name_buf[32];
  if (state.copy_joint_names(name_buf, sizeof(name_buf)) != 8) return false;
  if (std::string(name_buf) != "j0\nj1\nj2") return false;

  if (state.snapshot_joints(pos, vel, 3, &ts) != 1) return false;
  if (ts != 1000 || std::fabs(pos[0] - 1.0f) > 1e-6f || std::fabs(pos[2] - 3.0f) > 1e-6f) {
    return false;
  }

  // 4. Reordered incoming names remap cleanly into canonical order (including effort).
  float eff[3] = {0, 0, 0};
  uint8_t has_eff = 1;
  if (state.snapshot_joints_full(pos, vel, eff, 3, &has_eff, &ts) != 1 || has_eff != 0) {
    return false;
  }
  if (!state.update_joints({"j2", "j0", "j1"}, {30.0, 10.0, 20.0}, {3.0, 1.0, 2.0}, {300.0, 100.0, 200.0}, 2000)) {
    return false;
  }
  if (state.snapshot_joints_full(pos, vel, eff, 3, &has_eff, &ts) != 1 || has_eff != 1) {
    return false;
  }
  if (ts != 2000 ||
      std::fabs(pos[0] - 10.0f) > 1e-6f ||
      std::fabs(pos[1] - 20.0f) > 1e-6f ||
      std::fabs(pos[2] - 30.0f) > 1e-6f ||
      std::fabs(vel[0] - 1.0f) > 1e-6f ||
      std::fabs(vel[1] - 2.0f) > 1e-6f ||
      std::fabs(vel[2] - 3.0f) > 1e-6f ||
      std::fabs(eff[0] - 100.0f) > 1e-6f ||
      std::fabs(eff[1] - 200.0f) > 1e-6f ||
      std::fabs(eff[2] - 300.0f) > 1e-6f) {
    return false;
  }

  // 5. IMU validation & diagnostics.
  if (state.update_imu(0, 0, 0, 0, 0, 0, 0, 0, 0, 9.8, 100, 105, 1000000)) {
    return false;  // zero quat rejected
  }
  if (state.update_imu(0, 0, 0, 1, std::numeric_limits<double>::quiet_NaN(), 0, 0, 0, 0, 9.8,
                       200, 205, 2000000)) {
    return false;  // NaN gyro rejected
  }
  if (!state.update_imu(0.0, 0.0, 0.0, 1.0, 0.1, 0.2, 0.3, 0.0, 0.0, 9.81,
                        5000000, 6500000, 10000000)) {
    return false;
  }
  BxiFastIoImuSnapshot imu{};
  state.snapshot_imu(&imu);
  if (!imu.received || imu.last_rx_mono_ns != 10000000 ||
      std::fabs(imu.quat_xyzw[3] - 1.0) > 1e-9 ||
      std::fabs(imu.accel[2] - 9.81) > 1e-9) {
    return false;
  }

  BxiFastIoDiagnostics diag{};
  state.get_diagnostics(&diag, true);
  if (diag.imu_rx_count != 3 || diag.imu_accepted_count != 1 ||
      diag.imu_rejected_count != 2 || diag.max_imu_gap_ns != 8000000 ||
      !diag.has_imu_header_age || std::fabs(diag.last_imu_header_age_ms - 1.5) > 1e-6) {
    return false;
  }
  // Reset window clears max_imu_gap_ns.
  state.get_diagnostics(&diag, false);
  if (diag.max_imu_gap_ns != 0) return false;

  return true;
}

}  // namespace

#ifdef USE_GTEST
TEST(FastIoStateTest, JointRemapAndImuValidation) {
  EXPECT_TRUE(run_all_checks());
}
#else
int main() {
  if (!run_all_checks()) {
    std::cerr << "fast_io_state_test FAILED\n";
    return 1;
  }
  std::cout << "fast_io_state_test PASSED\n";
  return 0;
}
#endif
