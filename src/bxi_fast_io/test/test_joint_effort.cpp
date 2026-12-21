#include "bxi_fast_io/fast_io/fast_io_state.hpp"

int main() {
  bxi_fast_io::FastIoState state;
  const std::vector<double> zeros(2);
  const auto matches = [&](uint8_t valid, float a, float b) {
    float effort[2]{-1.0f, -1.0f};
    uint8_t has_effort = 0;
    return state.snapshot_joints_full(nullptr, nullptr, effort, 2, &has_effort, nullptr) == 1 &&
           has_effort == valid && effort[0] == a && effort[1] == b;
  };
  if (!state.update_joints({"a", "b"}, zeros, zeros, 1) || !matches(0, 0, 0)) return 1;
  if (!state.update_joints({"b", "a"}, zeros, zeros, {4, 3}, 2) || !matches(1, 3, 4)) return 2;
  // Frames without effort must preserve the last sample across slot rotations.
  for (int t = 3; t <= 10; ++t) {
    if (!state.update_joints({"a", "b"}, zeros, zeros, t) || !matches(1, 3, 4)) return 3;
  }
  if (!state.update_joints({"a", "b"}, zeros, zeros, {5, 6}, 11)) return 4;
  if (!state.update_joints({"b", "a"}, zeros, zeros, 12) || !matches(1, 5, 6)) return 5;
  return 0;
}
