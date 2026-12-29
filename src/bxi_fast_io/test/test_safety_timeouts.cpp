#include "bxi_fast_io/rt_engine/rt_control_engine.hpp"

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

int main() {
  using namespace bxi_fast_io;

  FastIoState state;
  const std::vector<std::string> names{"j0", "j1"};
  const std::vector<double> pos{0.2, -0.3};
  const std::vector<double> vel{0.0, 0.0};
  const std::vector<double> empty;

  const int64_t now = RtMonotonicNowNs();
  if (!state.update_joints(names, pos, vel, empty, empty, empty, now, now)) {
    std::fprintf(stderr, "update_joints failed\n");
    return 1;
  }

  int frames = 0;
  RtControlEngine engine(
      {}, &state, [&](auto...) { ++frames; }, nullptr);
  if (!engine.configure_robot(2, false, 1.0, 20.0f, 2.0f, 9, 1, false)) {
    return 2;
  }
  engine.configure_safety_timeouts(0.5, 0.3);

  NativeStateSpec spec;
  spec.kind = NativeStateKind::kFixedPose;
  spec.state_id = 3;
  spec.fixed_pos = {0.0f, 0.0f};
  spec.fixed_kp = {10.0f, 10.0f};
  spec.fixed_kd = {1.0f, 1.0f};
  spec.speed_profile.enabled = true;

  NativeActivePlan plan;
  plan.startup_complete = true;
  plan.generation = 1;
  plan.active_state_slot = engine.register_or_update_state(spec);
  engine.commit_plan(plan);

  // 1) 正常新鲜速度指令：telemetry 与直接快照均保持非零，未触发保护
  MotionCommandSample fresh_cmd{};
  fresh_cmd.vel_des[0] = 0.6f;
  fresh_cmd.vel_des[1] = -0.2f;
  fresh_cmd.vel_des[2] = 0.3f;
  fresh_cmd.mono_ns = RtMonotonicNowNs();
  state.update_motion_command(fresh_cmd);

  MotionCommandSample snap{};
  if (!state.snapshot_motion_command(&snap, fresh_cmd.mono_ns + 100000000LL) ||
      std::fabs(snap.vel_des[0] - 0.6f) > 1e-6f ||
      std::fabs(snap.vel_des[1] + 0.2f) > 1e-6f ||
      std::fabs(snap.vel_des[2] - 0.3f) > 1e-6f) {
    std::fprintf(stderr, "fresh motion snapshot did not preserve velocity\n");
    return 3;
  }

  auto out = engine.step_once(20000000);
  RtEngineTelemetry tel{};
  engine.get_telemetry(&tel);
  if (!out.active || tel.imu_protection_latched) {
    std::fprintf(stderr, "unexpected latch on fresh inputs\n");
    return 3;
  }

  // 2) 陈旧速度指令（超过 0.5s）：直接快照与引擎速度均自动归零，不触发下电/保护锁存
  MotionCommandSample stale_cmd = fresh_cmd;
  const int64_t check_now = RtMonotonicNowNs();
  stale_cmd.mono_ns = check_now - 1000000000LL;  // 1.0s ago
  state.update_motion_command(stale_cmd);
  if (!state.snapshot_motion_command(&snap, check_now) ||
      std::fabs(snap.vel_des[0]) > 1e-6f ||
      std::fabs(snap.vel_des[1]) > 1e-6f ||
      std::fabs(snap.vel_des[2]) > 1e-6f) {
    std::fprintf(stderr, "stale motion snapshot did not zero safely\n");
    return 4;
  }
  // 刷新关节时间戳保持新鲜
  const int64_t fresh_j = RtMonotonicNowNs();
  state.update_joints(names, pos, vel, empty, empty, empty, fresh_j, fresh_j);

  out = engine.step_once(20000000);
  engine.get_telemetry(&tel);
  if (!out.active || tel.imu_protection_latched ||
      std::fabs(tel.current_cmd_vel[0]) > 1e-6f ||
      std::fabs(tel.current_cmd_vel[1]) > 1e-6f ||
      std::fabs(tel.current_cmd_vel[2]) > 1e-6f) {
    std::fprintf(stderr, "stale motion command did not zero safely\n");
    return 4;
  }

  // 3) 关节状态断流超过 0.3s：触发原生安全保护锁存（进入保护态 ID=9）
  const int64_t stale_j = RtMonotonicNowNs() - 600000000LL;  // 0.6s ago
  state.update_joints(names, pos, vel, empty, empty, empty, stale_j, stale_j);

  out = engine.step_once(20000000);
  engine.get_telemetry(&tel);
  if (!out.active || !tel.imu_protection_latched || out.state_id != 9) {
    std::fprintf(stderr, "stale actuator_states did not latch protection\n");
    return 5;
  }

  if (tel.protection_reason != ProtectionReason::kActuatorTimeout ||
      engine.clear_imu_protection()) {
    std::fprintf(stderr, "stale joint feedback must block recovery\n");
    return 6;
  }
  const auto restored = RtMonotonicNowNs();
  state.update_joints(names, pos, vel, empty, empty, empty, restored, restored);
  if (!engine.clear_imu_protection()) return 7;
  engine.get_telemetry(&tel);
  if (tel.imu_protection_latched || tel.protection_reason != ProtectionReason::kNone) return 8;

  if (!engine.configure_robot(2, true, 0.3, 20.0f, 2.0f, 9, 1, false)) return 9;
  state.update_imu(0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, stale_j);
  engine.step_once(20000000);
  engine.get_telemetry(&tel);
  if (tel.protection_reason != ProtectionReason::kImuTimeout ||
      engine.clear_imu_protection()) return 10;
  state.update_imu(0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, RtMonotonicNowNs());
  if (!engine.clear_imu_protection()) return 11;

  state.update_joints(names, pos, vel, empty, empty, empty, stale_j, stale_j);
  state.update_imu(0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, stale_j);
  engine.step_once(20000000);
  engine.get_telemetry(&tel);
  if (tel.protection_reason != ProtectionReason::kBothTimeouts) return 12;
  return 0;
}
