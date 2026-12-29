#include "bxi_fast_io/rt_engine/rt_control_engine.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <stdexcept>

namespace bxi_fast_io {

namespace {
constexpr double kTau = 6.28318530717958647692;
}  // namespace

RtControlEngine::RtControlEngine(
    RtSchedulerConfig sched_cfg,
    FastIoState* fast_io_state,
    DirectPublishCallback publish_cb,
    ControlPlaneSyncCallback sync_cb,
    RtScheduler::ScheduleWarningCallback warn_cb,
    RtScheduler::FatalCallback fatal_cb)
    : fast_io_state_(fast_io_state),
      publish_cb_(std::move(publish_cb)),
      sync_cb_(std::move(sync_cb)),
      scheduler_(
          std::move(sched_cfg),
          [this](int64_t p_ns) { return this->step_once(p_ns); },
          std::move(warn_cb),
          std::move(fatal_cb)) {}

RtControlEngine::~RtControlEngine() {
  (void)scheduler_.stop(2.0);
}

bool RtControlEngine::configure_robot(
    int32_t robot_dof,
    bool imu_required,
    double imu_runtime_timeout_sec,
    float imu_prot_kp,
    float imu_prot_kd,
    int32_t imu_prot_state_id,
    int32_t zero_torque_state_id,
    bool override_allow_in_zero_torque) {
  if (robot_dof <= 0 || robot_dof > static_cast<int32_t>(kMaxFastIoDof)) {
    return false;
  }
  std::lock_guard<std::mutex> lock(config_mtx_);
  robot_dof_ = robot_dof;
  imu_required_ = imu_required;
  imu_timeout_ns_ =
      static_cast<int64_t>(std::max(0.001, imu_runtime_timeout_sec) * 1e9);
  imu_prot_kp_ = std::max(0.0f, imu_prot_kp);
  imu_prot_kd_ = std::max(0.0f, imu_prot_kd);
  imu_prot_state_id_ = imu_prot_state_id;
  zero_torque_state_id_ = zero_torque_state_id;
  override_allow_in_zero_torque_ = override_allow_in_zero_torque;

  const auto n = static_cast<size_t>(robot_dof);
  cur_joint_pos_.assign(n, 0.0f);
  cur_joint_vel_.assign(n, 0.0f);
  policy_q_scratch_.assign(n, 0.0f);
  policy_dq_scratch_.assign(n, 0.0f);
  policy_target_scratch_.assign(n, 0.0f);
  blend_velocity_scratch_.assign(n, 0.0f);

  imu_protection_frame_.resize(n);
  last_motor_frame_.resize(n);
  step_output_frame_.resize(n);
  trans_hold_frame_.resize(n);
  trans_to_entry_frame_.resize(n);
  trans_from_frame_.resize(n);
  trans_to_frame_.resize(n);
  trans_kp_start_.assign(n, 0.0f);
  trans_kd_start_.assign(n, 0.0f);

  if (fast_io_state_ != nullptr) {
    int64_t ts = 0;
    if (fast_io_state_->snapshot_joints(
            cur_joint_pos_.data(), cur_joint_vel_.data(), robot_dof_, &ts) == 1) {
      last_motor_frame_.pos = cur_joint_pos_;
    }
  }
  return true;
}

int32_t RtControlEngine::register_policy(std::shared_ptr<RtPolicyKernel> policy) {
  if (!policy) {
    return -1;
  }
  std::lock_guard<std::mutex> lock(config_mtx_);
  const size_t n = num_policies_.load(std::memory_order_relaxed);
  for (size_t i = 0; i < n; ++i) {
    if (policies_[i].get() == policy.get()) {
      return static_cast<int32_t>(i);
    }
  }
  if (n >= kMaxNativePolicies) {
    throw std::runtime_error("RtControlEngine exceeded kMaxNativePolicies");
  }
  policies_[n] = std::move(policy);
  num_policies_.store(n + 1, std::memory_order_release);
  return static_cast<int32_t>(n);
}

RtPolicyKernel* RtControlEngine::get_policy(int32_t policy_id) noexcept {
  const size_t n = num_policies_.load(std::memory_order_acquire);
  if (policy_id < 0 || static_cast<size_t>(policy_id) >= n) {
    return nullptr;
  }
  return policies_[static_cast<size_t>(policy_id)].get();
}

int32_t RtControlEngine::register_or_update_state(const NativeStateSpec& spec) {
  std::lock_guard<std::mutex> lock(config_mtx_);
  const size_t n = num_states_.load(std::memory_order_relaxed);
  const size_t min_blend_dof = std::max<size_t>(1, spec.mapper.policy_dof());
  for (size_t i = 0; i < n; ++i) {
    if (states_[i].state_id == spec.state_id) {
      const bool safe_to_mutate =
          !scheduler_.is_running() ||
          (std::this_thread::get_id() ==
           rt_thread_id_.load(std::memory_order_relaxed));
      if (safe_to_mutate) {
        states_[i] = spec;
        if (state_vars_[i].blend_start_pos.size() < min_blend_dof) {
          state_vars_[i].blend_start_pos.resize(min_blend_dof, 0.0f);
        }
      }
      state_vars_[i].playing.store(spec.playing, std::memory_order_release);
      return static_cast<int32_t>(i);
    }
  }
  if (n >= kMaxNativeStates) {
    throw std::runtime_error("RtControlEngine exceeded kMaxNativeStates");
  }
  states_[n] = spec;
  state_vars_[n].playing.store(spec.playing, std::memory_order_relaxed);
  state_vars_[n].after_rule_sec.store(-1.0, std::memory_order_relaxed);
  state_vars_[n].blend_start_pos.assign(min_blend_dof, 0.0f);
  num_states_.store(n + 1, std::memory_order_release);
  return static_cast<int32_t>(n);
}

void RtControlEngine::set_state_playing(int32_t state_slot, bool playing) noexcept {
  const size_t n = num_states_.load(std::memory_order_acquire);
  if (state_slot >= 0 && static_cast<size_t>(state_slot) < n) {
    state_vars_[static_cast<size_t>(state_slot)].playing.store(
        playing, std::memory_order_release);
  }
}

void RtControlEngine::set_state_after_rule(
    int32_t state_slot, double after_sec) noexcept {
  const size_t n = num_states_.load(std::memory_order_acquire);
  if (state_slot >= 0 && static_cast<size_t>(state_slot) < n) {
    state_vars_[static_cast<size_t>(state_slot)].after_rule_sec.store(
        after_sec, std::memory_order_release);
  }
}

void RtControlEngine::update_navigation_cmd(
    bool enabled, float vx, float vy, float vyaw) noexcept {
  NavigationCmdSlot slot{};
  slot.enabled = enabled;
  slot.cmd[0] = vx;
  slot.cmd[1] = vy;
  slot.cmd[2] = vyaw;
  std::lock_guard<std::mutex> lock(nav_writer_mtx_);
  nav_cmd_buffer_.write(slot);
}

void RtControlEngine::commit_plan(const NativeActivePlan& plan) {
  plan_buffer_.write(plan);
}

void RtControlEngine::sync_last_motor_frame(
    const float* pos,
    const float* vel,
    const float* torque,
    const float* kp,
    const float* kd,
    int32_t dof) noexcept {
  if (dof <= 0 || static_cast<size_t>(dof) != last_motor_frame_.pos.size()) {
    return;
  }
  const size_t bytes = static_cast<size_t>(dof) * sizeof(float);
  if (pos != nullptr) std::memcpy(last_motor_frame_.pos.data(), pos, bytes);
  if (vel != nullptr) std::memcpy(last_motor_frame_.vel.data(), vel, bytes);
  if (torque != nullptr) std::memcpy(last_motor_frame_.torque.data(), torque, bytes);
  if (kp != nullptr) std::memcpy(last_motor_frame_.kp.data(), kp, bytes);
  if (kd != nullptr) std::memcpy(last_motor_frame_.kd.data(), kd, bytes);
}

void RtControlEngine::get_telemetry(RtEngineTelemetry* out) const noexcept {
  if (out == nullptr) {
    return;
  }
  out->loop_count = loop_count_.load(std::memory_order_relaxed);
  out->native_zero_gil_cycles = native_cycles_.load(std::memory_order_relaxed);
  out->python_fallback_cycles = fallback_cycles_.load(std::memory_order_relaxed);
  out->active_state_id = telemetry_state_id_.load(std::memory_order_relaxed);
  out->in_transition = telemetry_in_trans_.load(std::memory_order_relaxed);
  out->protection_reason = protection_reason_.load(std::memory_order_acquire);
  out->imu_protection_latched = out->protection_reason != ProtectionReason::kNone;
  out->state_elapsed_sec = telemetry_state_elapsed_.load(std::memory_order_relaxed);
  out->transition_elapsed_sec = telemetry_transition_elapsed_.load(std::memory_order_relaxed);
  out->current_cmd_vel[0] = telemetry_cmd_vx_.load(std::memory_order_relaxed);
  out->current_cmd_vel[1] = telemetry_cmd_vy_.load(std::memory_order_relaxed);
  out->current_cmd_vel[2] = telemetry_cmd_vyaw_.load(std::memory_order_relaxed);
}

void RtControlEngine::enter_native_state(int32_t slot, bool from_transition) noexcept {
  if (slot < 0 || static_cast<size_t>(slot) >= num_states_.load(std::memory_order_acquire)) {
    return;
  }
  const auto idx = static_cast<size_t>(slot);
  const auto& spec = states_[idx];
  auto& vars = state_vars_[idx];
  state_elapsed_sec_ = 0.0;
  vars.ema_prev_cmd[0] = vars.ema_prev_cmd[1] = vars.ema_prev_cmd[2] = 0.0f;
  // Preserve standing/walking sub-policy state evolved during `advance_to=true`
  // blends into `normal` (matches Python `NormalState.on_enter`).
  if (!(from_transition && spec.kind == NativeStateKind::kNormalWalkStand)) {
    vars.stand_active = false;
    vars.stand_failed = false;
    vars.idle_elapsed = 0.0;
    vars.blend_elapsed = 0.3;
  }
  vars.clip_cursor = 0.0;
  vars.exact_clip_frame = 0;
  vars.clip_exact_50hz = true;
  vars.hello_shaketime = 0;
  vars.hello_head_phase = 0.0;
  vars.playing.store(true, std::memory_order_relaxed);

  if (spec.kind == NativeStateKind::kImuProtection) {
    latch_imu_protection();
  } else if (spec.kind == NativeStateKind::kSinglePolicy &&
             spec.primary_policy_id >= 0 && !spec.has_replay_finish) {
    // Match NormalRunState.on_enter: reset locomotion policy upon entry.
    RtPolicyKernel* pol = get_policy(spec.primary_policy_id);
    if (pol != nullptr && pol->reset_on_state_entry()) {
      spec.mapper.gather_joints(
          cur_joint_pos_.data(),
          cur_joint_vel_.data(),
          policy_q_scratch_.data(),
          policy_dq_scratch_.data());
      RtObservationInput obs{};
      obs.joint_pos = policy_q_scratch_.data();
      obs.joint_vel = policy_dq_scratch_.data();
      std::memcpy(obs.quat_wxyz, cur_quat_wxyz_, sizeof(cur_quat_wxyz_));
      std::memcpy(obs.omega, cur_imu_.gyro, sizeof(cur_imu_.gyro));
      pol->reset(obs);
    }
  }
}

void RtControlEngine::latch_imu_protection(ProtectionReason reason) noexcept {
  if (protection_latched()) return;
  const auto n = static_cast<size_t>(robot_dof_);
  std::memcpy(
      imu_protection_frame_.pos.data(),
      cur_joint_pos_.data(),
      n * sizeof(float));
  std::fill(imu_protection_frame_.kp.begin(), imu_protection_frame_.kp.end(), imu_prot_kp_);
  std::fill(imu_protection_frame_.kd.begin(), imu_protection_frame_.kd.end(), imu_prot_kd_);
  std::fill(imu_protection_frame_.vel.begin(), imu_protection_frame_.vel.end(), 0.0f);
  std::fill(
      imu_protection_frame_.torque.begin(), imu_protection_frame_.torque.end(), 0.0f);
  protection_reason_.store(reason, std::memory_order_release);
}

bool RtControlEngine::clear_imu_protection() noexcept {
  // 解除保护时重新读取输入，不能仅凭上一次控制周期或 Python 侧的 IMU 状态放行。
  if (!fast_io_state_) return false;
  const int64_t now = RtMonotonicNowNs();
  const int64_t joint_rx = fast_io_state_->last_joint_rx_mono_ns();
  if (actuator_timeout_ns_ > 0 && (joint_rx <= 0 || now - joint_rx >= actuator_timeout_ns_)) {
    return false;
  }
  if (imu_required_) {
    ImuSnapshot imu{};
    if (!fast_io_state_->try_snapshot_imu(&imu) || !imu.received ||
        imu.last_rx_mono_ns <= 0 || now - imu.last_rx_mono_ns >= imu_timeout_ns_) {
      return false;
    }
  }
  protection_reason_.store(ProtectionReason::kNone, std::memory_order_release);
  return true;
}

void RtControlEngine::compute_state_cmd_vel(
    int32_t slot,
    const float raw_cmd[3],
    bool advance,
    float out_cmd[3]) noexcept {
  out_cmd[0] = out_cmd[1] = out_cmd[2] = 0.0f;
  if (slot < 0 || static_cast<size_t>(slot) >= num_states_.load(std::memory_order_acquire)) {
    return;
  }
  const auto idx = static_cast<size_t>(slot);
  const auto& spec = states_[idx];
  auto& vars = state_vars_[idx];

  if (spec.kind == NativeStateKind::kNormalWalkStand) {
    const NavigationCmdSlot& nav = nav_cmd_buffer_.read_latest();
    if (nav.enabled) {
      out_cmd[0] = std::min(1.0f, std::max(-1.0f, nav.cmd[0]));
      out_cmd[1] = std::min(0.5f, std::max(-0.5f, nav.cmd[1]));
      out_cmd[2] = std::min(1.5f, std::max(-1.5f, nav.cmd[2]));
      cur_resolved_cmd_[0] = out_cmd[0];
      cur_resolved_cmd_[1] = out_cmd[1];
      cur_resolved_cmd_[2] = out_cmd[2];
      return;
    }
  }

  if (spec.speed_profile.enabled) {
    const auto& sp = spec.speed_profile;
    const float vx = raw_cmd[0] * sp.vx_scale;
    const float vy = raw_cmd[1] * sp.vy_scale;
    const float yw = raw_cmd[2] * sp.yaw_scale;
    out_cmd[0] = std::min(sp.vx_max, std::max(sp.vx_min, vx));
    out_cmd[1] = std::min(sp.vy_max, std::max(sp.vy_min, vy));
    out_cmd[2] = std::min(sp.yaw_max, std::max(sp.yaw_min, yw));
  }

  if (spec.use_xy_ema) {
    const float w_prev = spec.xy_ema_prev_weight;
    const float w_cur = 1.0f - w_prev;
    const float nx = w_prev * vars.ema_prev_cmd[0] + w_cur * out_cmd[0];
    const float ny = w_prev * vars.ema_prev_cmd[1] + w_cur * out_cmd[1];
    out_cmd[0] = nx;
    out_cmd[1] = ny;
    if (advance) {
      vars.ema_prev_cmd[0] = nx;
      vars.ema_prev_cmd[1] = ny;
      vars.ema_prev_cmd[2] = out_cmd[2];
    }
  }

  cur_resolved_cmd_[0] = out_cmd[0];
  cur_resolved_cmd_[1] = out_cmd[1];
  cur_resolved_cmd_[2] = out_cmd[2];
}

bool RtControlEngine::compute_native_entry_frame(
    int32_t slot, RtMotorBuffer* out_robot_frame) noexcept {
  if (slot < 0 || static_cast<size_t>(slot) >= num_states_.load(std::memory_order_acquire) ||
      out_robot_frame == nullptr) {
    return false;
  }
  const auto& spec = states_[static_cast<size_t>(slot)];
  if (spec.kind == NativeStateKind::kPythonFallback) {
    return false;
  }

  const auto rdof = static_cast<size_t>(robot_dof_);
  switch (spec.kind) {
    case NativeStateKind::kZeroTorque:
      std::memcpy(
          out_robot_frame->pos.data(), cur_joint_pos_.data(), rdof * sizeof(float));
      std::fill(out_robot_frame->kp.begin(), out_robot_frame->kp.end(), 0.0f);
      std::fill(out_robot_frame->kd.begin(), out_robot_frame->kd.end(), 0.0f);
      std::fill(out_robot_frame->vel.begin(), out_robot_frame->vel.end(), 0.0f);
      std::fill(out_robot_frame->torque.begin(), out_robot_frame->torque.end(), 0.0f);
      return true;

    case NativeStateKind::kImuProtection:
      if (!protection_latched()) {
        latch_imu_protection();
      }
      out_robot_frame->copy_from(imu_protection_frame_);
      return true;

    case NativeStateKind::kFixedPose:
      spec.mapper.resolve_command(
          spec.fixed_pos.data(),
          spec.fixed_kp.data(),
          spec.fixed_kd.data(),
          nullptr,
          nullptr,
          out_robot_frame->pos.data(),
          out_robot_frame->kp.data(),
          out_robot_frame->kd.data(),
          out_robot_frame->vel.data(),
          out_robot_frame->torque.data());
      return true;

    case NativeStateKind::kSinglePolicy:
    case NativeStateKind::kNormalWalkStand: {
      RtPolicyKernel* pol = get_policy(spec.primary_policy_id);
      if (pol == nullptr) return false;
      spec.mapper.resolve_command(
          pol->target_pos(),
          pol->kp(),
          pol->kd(),
          nullptr,
          nullptr,
          out_robot_frame->pos.data(),
          out_robot_frame->kp.data(),
          out_robot_frame->kd.data(),
          out_robot_frame->vel.data(),
          out_robot_frame->torque.data());
      return true;
    }

    case NativeStateKind::kApplauseOverlay: {
      RtPolicyKernel* pol = get_policy(spec.primary_policy_id);
      if (pol == nullptr) return false;
      const size_t pdof = pol->action_dof();
      std::memcpy(
          policy_target_scratch_.data(), pol->target_pos(), pdof * sizeof(float));
      if (spec.clip_frames > 0 &&
          spec.clip_policy_indices.size() == static_cast<size_t>(spec.clip_dof)) {
        for (int32_t j = 0; j < spec.clip_dof; ++j) {
          const int32_t pidx = spec.clip_policy_indices[static_cast<size_t>(j)];
          if (pidx >= 0 && static_cast<size_t>(pidx) < pdof) {
            policy_target_scratch_[static_cast<size_t>(pidx)] =
                spec.clip_positions[static_cast<size_t>(j)];
          }
        }
      }
      spec.mapper.resolve_command(
          policy_target_scratch_.data(),
          pol->kp(),
          pol->kd(),
          nullptr,
          nullptr,
          out_robot_frame->pos.data(),
          out_robot_frame->kp.data(),
          out_robot_frame->kd.data(),
          out_robot_frame->vel.data(),
          out_robot_frame->torque.data());
      return true;
    }

    case NativeStateKind::kHelloOverlay: {
      RtPolicyKernel* pol = get_policy(spec.primary_policy_id);
      if (pol == nullptr) return false;
      spec.mapper.resolve_command(
          pol->target_pos(),
          pol->kp(),
          pol->kd(),
          nullptr,
          nullptr,
          out_robot_frame->pos.data(),
          out_robot_frame->kp.data(),
          out_robot_frame->kd.data(),
          out_robot_frame->vel.data(),
          out_robot_frame->torque.data());
      const float wave_entry[3]{-0.9f, 0.0f, -0.3f};
      for (size_t k = 0; k < 3; ++k) {
        const int32_t ridx = spec.hello_wave_robot_indices[k];
        if (ridx >= 0 && ridx < robot_dof_) {
          out_robot_frame->pos[static_cast<size_t>(ridx)] = wave_entry[k];
          out_robot_frame->kp[static_cast<size_t>(ridx)] = spec.hello_wave_kp[k];
          out_robot_frame->kd[static_cast<size_t>(ridx)] = spec.hello_wave_kd[k];
        }
      }
      for (size_t k = 0; k < 2; ++k) {
        const int32_t ridx = spec.hello_head_robot_indices[k];
        if (ridx >= 0 && ridx < robot_dof_) {
          out_robot_frame->pos[static_cast<size_t>(ridx)] = 0.0f;
          out_robot_frame->kp[static_cast<size_t>(ridx)] = spec.hello_head_kp;
          out_robot_frame->kd[static_cast<size_t>(ridx)] = spec.hello_head_kd;
        }
      }
      return true;
    }

    case NativeStateKind::kPythonFallback:
      return false;
  }
  return false;
}

bool RtControlEngine::sample_native_state(
    int32_t slot,
    double dt,
    bool advance,
    RtMotorBuffer* out_robot_frame,
    int32_t* out_sync_reason) noexcept {
  if (slot < 0 || static_cast<size_t>(slot) >= num_states_.load(std::memory_order_acquire) ||
      out_robot_frame == nullptr) {
    return false;
  }
  const auto idx = static_cast<size_t>(slot);
  const auto& spec = states_[idx];
  auto& vars = state_vars_[idx];

  if (spec.kind == NativeStateKind::kPythonFallback) {
    return false;
  }
  if (spec.kind == NativeStateKind::kZeroTorque ||
      spec.kind == NativeStateKind::kImuProtection ||
      spec.kind == NativeStateKind::kFixedPose) {
    return compute_native_entry_frame(slot, out_robot_frame);
  }

  float cmd[3]{0.0f, 0.0f, 0.0f};
  compute_state_cmd_vel(slot, cur_raw_cmd_, advance, cmd);

  spec.mapper.gather_joints(
      cur_joint_pos_.data(),
      cur_joint_vel_.data(),
      policy_q_scratch_.data(),
      policy_dq_scratch_.data());

  RtObservationInput obs{};
  obs.joint_pos = policy_q_scratch_.data();
  obs.joint_vel = policy_dq_scratch_.data();
  std::memcpy(obs.quat_wxyz, cur_quat_wxyz_, sizeof(cur_quat_wxyz_));
  std::memcpy(obs.omega, cur_imu_.gyro, sizeof(cur_imu_.gyro));
  obs.command[0] = cmd[0];
  obs.command[1] = cmd[1];
  obs.command[2] = cmd[2];

  const bool is_playing = vars.playing.load(std::memory_order_acquire);

  if (spec.kind == NativeStateKind::kSinglePolicy) {
    RtPolicyKernel* pol = get_policy(spec.primary_policy_id);
    if (pol == nullptr) return false;

    if (advance && spec.has_replay_finish && spec.check_finish_before_step &&
        pol->finished(current_plan_.in_transition ? 0 : spec.end_frame_trim)) {
      if (out_sync_reason != nullptr) *out_sync_reason = kRtSyncReplayFinished;
      return false;
    }

    const bool adv_hist = advance;
    const bool adv_mot = advance && is_playing;
    // Match MotionReplayState vs DanceState semantics:
    // DanceState advances proprioceptive history even while paused (`advance=true, advance_motion=playing`);
    // MotionReplayState passes `advance = playing && advance`.
    const bool eff_adv =
        spec.check_finish_before_step ? adv_hist : (advance && is_playing);
    if (!pol->step(obs, dt, eff_adv, adv_mot, nullptr)) {
      return false;
    }

    spec.mapper.resolve_command(
        pol->target_pos(),
        pol->kp(),
        pol->kd(),
        nullptr,
        nullptr,
        out_robot_frame->pos.data(),
        out_robot_frame->kp.data(),
        out_robot_frame->kd.data(),
        out_robot_frame->vel.data(),
        out_robot_frame->torque.data());

    if (advance && spec.has_replay_finish && !spec.check_finish_before_step &&
        pol->finished(spec.end_frame_trim)) {
      if (out_sync_reason != nullptr) *out_sync_reason = kRtSyncReplayFinished;
    }
    return true;
  }

  if (spec.kind == NativeStateKind::kNormalWalkStand) {
    RtPolicyKernel* walk_pol = get_policy(spec.primary_policy_id);
    if (walk_pol == nullptr) return false;
    RtPolicyKernel* stand_pol = get_policy(spec.secondary_policy_id);

    if (advance) {
      vars.blend_elapsed = std::min(0.3, vars.blend_elapsed + dt);
      const bool non_zero_cmd =
          (cmd[0] != 0.0f || cmd[1] != 0.0f || cmd[2] != 0.0f);
      vars.idle_elapsed =
          non_zero_cmd ? 0.0 : std::min(0.3, vars.idle_elapsed + dt);
      const bool want_stand = stand_pol && !vars.stand_failed && vars.idle_elapsed >= 0.3;
      if (want_stand != vars.stand_active) {
        // Capture current last_motor_frame in policy joint order for 0.3s smoothstep blend:
        spec.mapper.gather_joints(
            last_motor_frame_.pos.data(),
            last_motor_frame_.vel.data(),
            vars.blend_start_pos.data(),
            blend_velocity_scratch_.data());
        RtPolicyKernel* next_pol = want_stand ? stand_pol : walk_pol;
        next_pol->reset(obs);
        vars.stand_active = want_stand;
        vars.blend_elapsed = 0.0;
      }
    }

    RtPolicyKernel* active_pol =
        (vars.stand_active && stand_pol != nullptr) ? stand_pol : walk_pol;
    bool ok = active_pol->step(obs, dt, advance, advance, nullptr);
    if (ok && active_pol == stand_pol) {
      const float* tp = active_pol->target_pos();
      for (size_t j = 0; j < active_pol->action_dof(); ++j) {
        if (!std::isfinite(tp[j])) {
          ok = false;
          break;
        }
      }
    }
    if (!ok && active_pol == stand_pol) {
      if (advance) {
        vars.stand_active = false;
        vars.stand_failed = true;
        spec.mapper.gather_joints(
            last_motor_frame_.pos.data(), last_motor_frame_.vel.data(),
            vars.blend_start_pos.data(), blend_velocity_scratch_.data());
        vars.blend_elapsed = 0.0;
        walk_pol->reset(obs);
      }
      active_pol = walk_pol;
      ok = active_pol->step(obs, dt, advance, advance, nullptr);
    }
    if (!ok) return false;

    const size_t pdof = active_pol->action_dof();
    std::memcpy(
        policy_target_scratch_.data(),
        active_pol->target_pos(),
        pdof * sizeof(float));
    if (vars.blend_elapsed < 0.3 && vars.blend_start_pos.size() >= pdof) {
      const float p = static_cast<float>(vars.blend_elapsed / 0.3);
      const float alpha = p * p * (3.0f - 2.0f * p);
      for (size_t j = 0; j < pdof; ++j) {
        const float s = vars.blend_start_pos[j];
        policy_target_scratch_[j] = s + (policy_target_scratch_[j] - s) * alpha;
      }
    }

    spec.mapper.resolve_command(
        policy_target_scratch_.data(),
        active_pol->kp(),
        active_pol->kd(),
        nullptr,
        nullptr,
        out_robot_frame->pos.data(),
        out_robot_frame->kp.data(),
        out_robot_frame->kd.data(),
        out_robot_frame->vel.data(),
        out_robot_frame->torque.data());
    return true;
  }

  if (spec.kind == NativeStateKind::kApplauseOverlay) {
    RtPolicyKernel* pol = get_policy(spec.primary_policy_id);
    if (pol == nullptr || spec.clip_frames <= 0) return false;

    const int64_t cur_clip_idx =
        vars.clip_exact_50hz
            ? vars.exact_clip_frame
            : static_cast<int64_t>(std::floor(vars.clip_cursor + 1e-9));
    if (advance && !current_plan_.in_transition && cur_clip_idx >= spec.clip_frames) {
      if (out_sync_reason != nullptr) *out_sync_reason = kRtSyncReplayFinished;
      return false;
    }

    if (!pol->step(obs, dt, advance, advance, nullptr)) return false;

    const size_t pdof = pol->action_dof();
    std::memcpy(
        policy_target_scratch_.data(), pol->target_pos(), pdof * sizeof(float));
    const int32_t clamped = static_cast<int32_t>(
        std::min<int64_t>(std::max<int64_t>(0, cur_clip_idx), spec.clip_frames - 1));
    const float* arm_pose =
        &spec.clip_positions[static_cast<size_t>(clamped * spec.clip_dof)];
    for (int32_t j = 0; j < spec.clip_dof; ++j) {
      const int32_t pidx = spec.clip_policy_indices[static_cast<size_t>(j)];
      if (pidx >= 0 && static_cast<size_t>(pidx) < pdof) {
        policy_target_scratch_[static_cast<size_t>(pidx)] =
            arm_pose[static_cast<size_t>(j)];
      }
    }

    if (is_playing && advance) {
      if (vars.clip_exact_50hz &&
          std::fabs(spec.clip_fps * dt - 1.0) <= 1e-7) {
        ++vars.exact_clip_frame;
        vars.clip_cursor = static_cast<double>(vars.exact_clip_frame);
      } else {
        vars.clip_exact_50hz = false;
        vars.clip_cursor += static_cast<double>(spec.clip_fps) * dt;
      }
    }

    spec.mapper.resolve_command(
        policy_target_scratch_.data(),
        pol->kp(),
        pol->kd(),
        nullptr,
        nullptr,
        out_robot_frame->pos.data(),
        out_robot_frame->kp.data(),
        out_robot_frame->kd.data(),
        out_robot_frame->vel.data(),
        out_robot_frame->torque.data());
    return true;
  }

  if (spec.kind == NativeStateKind::kHelloOverlay) {
    RtPolicyKernel* pol = get_policy(spec.primary_policy_id);
    if (pol == nullptr) return false;
    if (!pol->step(obs, dt, advance, advance, nullptr)) return false;

    spec.mapper.resolve_command(
        pol->target_pos(),
        pol->kp(),
        pol->kd(),
        nullptr,
        nullptr,
        out_robot_frame->pos.data(),
        out_robot_frame->kp.data(),
        out_robot_frame->kd.data(),
        out_robot_frame->vel.data(),
        out_robot_frame->torque.data());

    const float wave_pos[3]{
        -0.9f,
        static_cast<float>(
            std::sin(static_cast<double>(vars.hello_shaketime) / 10.0) * 0.5),
        -0.3f};
    const float arm_gain =
        (vars.hello_shaketime < 50)
            ? (static_cast<float>(vars.hello_shaketime) / 50.0f)
            : 1.0f;
    for (size_t k = 0; k < 3; ++k) {
      const int32_t ridx = spec.hello_wave_robot_indices[k];
      if (ridx >= 0 && ridx < robot_dof_) {
        out_robot_frame->pos[static_cast<size_t>(ridx)] = wave_pos[k];
        out_robot_frame->kp[static_cast<size_t>(ridx)] =
            spec.hello_wave_kp[k] * arm_gain;
        out_robot_frame->kd[static_cast<size_t>(ridx)] = spec.hello_wave_kd[k];
      }
    }

    const float head_pos[2]{
        static_cast<float>(0.10 * std::sin(vars.hello_head_phase * 0.5)),
        static_cast<float>(0.20 * std::sin(vars.hello_head_phase))};
    for (size_t k = 0; k < 2; ++k) {
      const int32_t ridx = spec.hello_head_robot_indices[k];
      if (ridx >= 0 && ridx < robot_dof_) {
        out_robot_frame->pos[static_cast<size_t>(ridx)] = head_pos[k];
        out_robot_frame->kp[static_cast<size_t>(ridx)] = spec.hello_head_kp;
        out_robot_frame->kd[static_cast<size_t>(ridx)] = spec.hello_head_kd;
      }
    }

    if (is_playing && advance) {
      ++vars.hello_shaketime;
      vars.hello_head_phase = std::fmod(vars.hello_head_phase + 1.50 * dt, kTau);
    }
    return true;
  }

  return false;
}

void RtControlEngine::begin_native_transition_step(size_t step_idx) noexcept {
  trans_step_elapsed_ = 0.0;
  trans_step_started_ = true;
  if (step_idx >= current_plan_.transition_steps.size()) {
    return;
  }
  const auto& step = current_plan_.transition_steps[step_idx];
  const auto rdof = static_cast<size_t>(robot_dof_);

  if (step.type == NativeTransitionStepType::kHold) {
    trans_hold_frame_.copy_from(last_motor_frame_);
  } else if (step.type == NativeTransitionStepType::kEntryGainRamp) {
    (void)compute_native_entry_frame(
        current_plan_.to_state_slot, &trans_to_entry_frame_);
    auto init_gain = [&](NativeGainStart mode,
                         const std::vector<float>& target_g,
                         const std::vector<float>& current_g,
                         std::vector<float>* out_start) {
      if (mode == NativeGainStart::kTarget) {
        *out_start = target_g;
      } else if (mode == NativeGainStart::kZero) {
        std::fill(out_start->begin(), out_start->end(), 0.0f);
      } else {
        *out_start = current_g;
      }
    };
    init_gain(
        step.kp_from, trans_to_entry_frame_.kp, last_motor_frame_.kp, &trans_kp_start_);
    init_gain(
        step.kd_from, trans_to_entry_frame_.kd, last_motor_frame_.kd, &trans_kd_start_);
  } else if (step.type == NativeTransitionStepType::kRunningBlend) {
    trans_hold_frame_.copy_from(last_motor_frame_);
    (void)compute_native_entry_frame(
        current_plan_.to_state_slot, &trans_to_entry_frame_);
    (void)rdof;
  }
}

bool RtControlEngine::run_native_transition(
    double dt,
    RtMotorBuffer* out_robot_frame,
    bool* out_finished,
    int32_t* out_sync_reason) noexcept {
  *out_finished = false;
  double remaining = std::max(0.0, dt);

  while (trans_step_idx_ < current_plan_.transition_steps.size()) {
    if (!trans_step_started_) {
      begin_native_transition_step(trans_step_idx_);
    }
    const auto& step = current_plan_.transition_steps[trans_step_idx_];
    const double available = std::max(0.0, step.duration_sec - trans_step_elapsed_);
    const double step_dt = std::min(remaining, available);
    trans_step_elapsed_ += step_dt;
    transition_elapsed_ += step_dt;
    const float progress =
        (step.duration_sec <= 0.0)
            ? 1.0f
            : static_cast<float>(
                  std::min(1.0, std::max(0.0, trans_step_elapsed_ / step.duration_sec)));
    const auto rdof = static_cast<size_t>(robot_dof_);

    switch (step.type) {
      case NativeTransitionStepType::kInstant:
        break;

      case NativeTransitionStepType::kHold:
        out_robot_frame->copy_from(trans_hold_frame_);
        break;

      case NativeTransitionStepType::kEntryGainRamp:
        out_robot_frame->copy_from(trans_to_entry_frame_);
        BlendMotorArrays(
            trans_kp_start_.data(),
            trans_to_entry_frame_.kp.data(),
            out_robot_frame->kp.data(),
            rdof,
            progress);
        BlendMotorArrays(
            trans_kd_start_.data(),
            trans_to_entry_frame_.kd.data(),
            out_robot_frame->kd.data(),
            rdof,
            progress);
        break;

      case NativeTransitionStepType::kRunningBlend: {
        const RtMotorBuffer* from_ptr = &trans_hold_frame_;
        if (step.sample_from) {
          int32_t sub_reason = kRtSyncNone;
          if (sample_native_state(
                  current_plan_.from_state_slot,
                  step_dt,
                  step.advance_from,
                  &trans_from_frame_,
                  &sub_reason)) {
            from_ptr = &trans_from_frame_;
          } else if (sub_reason != kRtSyncReplayFinished) {
            return false;
          }
        }
        const RtMotorBuffer* to_ptr = &trans_to_entry_frame_;
        if (step.sample_to) {
          int32_t sub_reason = kRtSyncNone;
          if (sample_native_state(
                  current_plan_.to_state_slot,
                  step_dt,
                  step.advance_to,
                  &trans_to_frame_,
                  &sub_reason)) {
            to_ptr = &trans_to_frame_;
          } else if (sub_reason != kRtSyncReplayFinished) {
            return false;
          }
        }
        const float alpha = EvaluateBlendCurve(step.curve, progress);
        BlendMotorArrays(
            from_ptr->pos.data(), to_ptr->pos.data(), out_robot_frame->pos.data(), rdof, alpha);
        BlendMotorArrays(
            from_ptr->kp.data(), to_ptr->kp.data(), out_robot_frame->kp.data(), rdof, alpha);
        BlendMotorArrays(
            from_ptr->kd.data(), to_ptr->kd.data(), out_robot_frame->kd.data(), rdof, alpha);
        BlendMotorArrays(
            from_ptr->vel.data(), to_ptr->vel.data(), out_robot_frame->vel.data(), rdof, alpha);
        BlendMotorArrays(
            from_ptr->torque.data(),
            to_ptr->torque.data(),
            out_robot_frame->torque.data(),
            rdof,
            alpha);
        break;
      }
    }

    const bool step_done =
        (step.duration_sec <= 0.0) || (trans_step_elapsed_ + 1e-9 >= step.duration_sec);
    if (!step_done) {
      return true;
    }

    // Current transition step completed; copy output into last_motor_frame_ for next step:
    if (step.type != NativeTransitionStepType::kInstant) {
      last_motor_frame_.copy_from(*out_robot_frame);
    }
    ++trans_step_idx_;
    trans_step_started_ = false;
    remaining = std::max(0.0, remaining - step_dt);
  }

  *out_finished = true;
  if (out_sync_reason != nullptr) {
    *out_sync_reason = kRtSyncTransitionFinished;
  }
  return true;
}

double RtControlEngine::read_last_frame(
    float* pos, float* vel, float* torque, float* kp, float* kd, int32_t dof) const noexcept {
  if (dof != robot_dof_ || dof <= 0 || !pos || !vel || !torque || !kp || !kd) {
    return -1.0;
  }
  const auto bytes = static_cast<size_t>(dof) * sizeof(float);
  std::memcpy(pos, last_motor_frame_.pos.data(), bytes);
  std::memcpy(vel, last_motor_frame_.vel.data(), bytes);
  std::memcpy(torque, last_motor_frame_.torque.data(), bytes);
  std::memcpy(kp, last_motor_frame_.kp.data(), bytes);
  std::memcpy(kd, last_motor_frame_.kd.data(), bytes);
  return state_elapsed_sec_;
}

void RtControlEngine::pull_plan() {
  bool updated = false;
  const auto& plan = plan_buffer_.read_latest(&updated);
  if (!updated || plan.generation == active_plan_gen_) return;
  const int32_t prev = current_plan_.active_state_slot;
  const bool was_transition = current_plan_.in_transition;
  active_plan_gen_ = plan.generation;
  current_plan_ = plan;
  transition_elapsed_ = 0.0;
  if (plan.in_transition) {
    trans_step_idx_ = 0;
    trans_step_started_ = false;
    trans_step_elapsed_ = 0.0;
    // Clear stale overlay cursors before sampling a previously visited target.
    if (plan.to_state_slot >= 0 &&
        static_cast<size_t>(plan.to_state_slot) <
            num_states_.load(std::memory_order_acquire)) {
      auto& v = state_vars_[static_cast<size_t>(plan.to_state_slot)];
      v.clip_cursor = 0.0;
      v.exact_clip_frame = 0;
      v.clip_exact_50hz = true;
      v.hello_shaketime = 0;
      v.hello_head_phase = 0.0;
      v.stand_active = false;
      v.stand_failed = false;
      v.idle_elapsed = 0.0;
      v.blend_elapsed = 0.3;
    }
  } else if (plan.active_state_slot != prev || was_transition) {
    enter_native_state(plan.active_state_slot, was_transition);
  }
}

void RtControlEngine::publish_frame() {
  for (int32_t i = 0; i < robot_dof_; ++i) {
    if (!std::isfinite(step_output_frame_.pos[i]) ||
        !std::isfinite(step_output_frame_.vel[i]) ||
        !std::isfinite(step_output_frame_.torque[i]) ||
        !std::isfinite(step_output_frame_.kp[i]) ||
        !std::isfinite(step_output_frame_.kd[i])) {
      throw std::runtime_error("电机指令含非有限值");
    }
  }
  if (publish_cb_) {
    publish_cb_(step_output_frame_.pos.data(), step_output_frame_.vel.data(),
                step_output_frame_.torque.data(), step_output_frame_.kp.data(),
                step_output_frame_.kd.data(), robot_dof_);
  }
}

void RtControlEngine::publish_telemetry(int32_t state_id) noexcept {
  loop_count_.fetch_add(1, std::memory_order_relaxed);
  telemetry_state_id_.store(state_id, std::memory_order_relaxed);
  telemetry_in_trans_.store(current_plan_.in_transition, std::memory_order_relaxed);
  telemetry_state_elapsed_.store(state_elapsed_sec_, std::memory_order_relaxed);
  telemetry_transition_elapsed_.store(transition_elapsed_, std::memory_order_relaxed);
  telemetry_cmd_vx_.store(cur_resolved_cmd_[0], std::memory_order_relaxed);
  telemetry_cmd_vy_.store(cur_resolved_cmd_[1], std::memory_order_relaxed);
  telemetry_cmd_vyaw_.store(cur_resolved_cmd_[2], std::memory_order_relaxed);
}

RtCycleOutcome RtControlEngine::step_once(int64_t cycle_period_ns) {
  rt_thread_id_.store(std::this_thread::get_id(), std::memory_order_relaxed);
  const double dt = static_cast<double>(cycle_period_ns) / 1e9;
  int32_t state_id = 0;
  int64_t next_period = cycle_period_ns;
  bool used_python = false;
  auto sync = [&](int32_t reason, double elapsed) {
    if (!sync_cb_) throw std::runtime_error("缺少控制面同步回调");
    used_python = true;
    const int rc = sync_cb_(
        reason, elapsed, step_output_frame_.pos.data(), step_output_frame_.vel.data(),
        step_output_frame_.torque.data(), step_output_frame_.kp.data(),
        step_output_frame_.kd.data(), robot_dof_, &state_id, &next_period);
    if (rc >= 0) pull_plan();
    return rc;
  };

  pull_plan();
  if (!current_plan_.startup_complete || robot_dof_ <= 0) {
    if (!sync_cb_ || sync(kRtSyncStartup, dt) < 0 ||
        !current_plan_.startup_complete || robot_dof_ <= 0) {
      return RtCycleOutcome{state_id, false, next_period};
    }
  }

  const int64_t now = RtMonotonicNowNs();
  if (fast_io_state_) {
    int64_t timestamp = 0;
    if (fast_io_state_->snapshot_joints(
            cur_joint_pos_.data(), cur_joint_vel_.data(), robot_dof_, &timestamp) > 0) {
      joints_ever_received_ = true;
    }
    if (fast_io_state_->try_snapshot_imu(&cur_imu_) && cur_imu_.received) {
      imu_ever_received_ = true;
      cur_quat_wxyz_[0] = cur_imu_.quat_xyzw[3];
      std::copy_n(cur_imu_.quat_xyzw, 3, cur_quat_wxyz_ + 1);
    }
    MotionCommandSample cmd{};
    if (fast_io_state_->snapshot_motion_command(&cmd, now)) {
      std::copy_n(cmd.vel_des, 3, cur_raw_cmd_);
    }
  }
  std::fill_n(cur_resolved_cmd_, 3, 0.0f);
  const bool imu_timed_out = SafetyWatchdog::IsImuTimedOut(
      imu_required_, imu_ever_received_, cur_imu_.last_rx_mono_ns, now, imu_timeout_ns_);
  const bool actuator_timed_out = fast_io_state_ != nullptr &&
      SafetyWatchdog::IsTimedOut(
          true, joints_ever_received_, fast_io_state_->last_joint_rx_mono_ns(),
          now, actuator_timeout_ns_);
  if (imu_timed_out || actuator_timed_out) {
    const auto reason = imu_timed_out && actuator_timed_out ? ProtectionReason::kBothTimeouts
        : actuator_timed_out ? ProtectionReason::kActuatorTimeout : ProtectionReason::kImuTimeout;
    latch_imu_protection(reason);
  }

  // The maintenance thread observes the latch. Never wait for a Python callback
  // before publishing the first or any subsequent protection frame.
  if (protection_latched()) {
    if (fast_io_state_) fast_io_state_->discard_motion_edges();
    current_plan_.in_transition = false;
    step_output_frame_.copy_from(imu_protection_frame_);
    last_motor_frame_.copy_from(step_output_frame_);
    publish_frame();
    native_cycles_.fetch_add(1, std::memory_order_relaxed);
    publish_telemetry(imu_prot_state_id_);
    return RtCycleOutcome{imu_prot_state_id_, true, cycle_period_ns};
  }

  const auto native = [this](int32_t slot) {
    // sync() can register a new state and replace the plan within this tick.
    return slot >= 0 && static_cast<size_t>(slot) < num_states_.load(std::memory_order_acquire) &&
           states_[static_cast<size_t>(slot)].kind != NativeStateKind::kPythonFallback;
  };
  const auto native_plan = [&]() {
    return current_plan_.in_transition
        ? native(current_plan_.from_state_slot) && native(current_plan_.to_state_slot)
        : native(current_plan_.active_state_slot);
  };

  // At a boundary Python updates the graph. It does not advance a native
  // policy: the selected plan still gets exactly one sample on this tick.
  const bool requested = sync_requested_.exchange(false, std::memory_order_acq_rel);
  int32_t reason = kRtSyncNone;
  if (!native_plan()) {
    reason = kRtSyncPythonStateFallback;
  } else {
    const auto slot = current_plan_.in_transition ? current_plan_.from_state_slot
                                                  : current_plan_.active_state_slot;
    const auto& vars = state_vars_[static_cast<size_t>(slot)];
    if (!current_plan_.in_transition &&
        states_[static_cast<size_t>(slot)].check_orientation_safety &&
        SafetyWatchdog::IsOrientationUnsafe(cur_imu_.quat_xyzw)) {
      // Do not allow a simultaneous input to postpone the zero-torque command.
      step_output_frame_.pos = cur_joint_pos_;
      std::fill_n(step_output_frame_.kp.data(), robot_dof_, 0.0f);
      std::fill_n(step_output_frame_.kd.data(), robot_dof_, 0.0f);
      std::fill_n(step_output_frame_.vel.data(), robot_dof_, 0.0f);
      std::fill_n(step_output_frame_.torque.data(), robot_dof_, 0.0f);
      last_motor_frame_.copy_from(step_output_frame_);
      publish_frame();
      sync(kRtSyncOrientationUnsafe, 0.0);
      fallback_cycles_.fetch_add(1, std::memory_order_relaxed);
      publish_telemetry(zero_torque_state_id_);
      return RtCycleOutcome{zero_torque_state_id_, true, next_period};
    }
    const double after_sec = vars.after_rule_sec.load(std::memory_order_acquire);
    if (fast_io_state_ && fast_io_state_->has_motion_command_edge()) {
      reason = kRtSyncRemoteButtonEdge;
    } else if (requested) {
      reason = kRtSyncControlRequest;
    } else if (!current_plan_.in_transition && after_sec >= 0.0 &&
               state_elapsed_sec_ + dt >= after_sec) {
      reason = kRtSyncAfterRuleDue;
    }
  }

  bool ready = false;
  if (reason != kRtSyncNone) {
    const int rc = sync(reason, dt);
    if (rc < 0) return RtCycleOutcome{state_id, false, next_period};
    ready = rc == 1;
  }

  if (!ready && native_plan()) {
    if (current_plan_.in_transition) {
      const auto& from = states_[current_plan_.from_state_slot];
      const auto& to = states_[current_plan_.to_state_slot];
      state_id = from.state_id;
      next_period = std::min(from.desired_period_ns, to.desired_period_ns);
      bool done = false;
      int32_t finish_reason = kRtSyncNone;
      ready = run_native_transition(dt, &step_output_frame_, &done, &finish_reason);
      if (!ready) throw std::runtime_error("过渡策略推理失败");
      if (done) {
        current_plan_.in_transition = false;
        current_plan_.active_state_slot = current_plan_.to_state_slot;
        state_id = to.state_id;
        next_period = to.desired_period_ns;
        enter_native_state(current_plan_.active_state_slot, true);
        last_motor_frame_.copy_from(step_output_frame_);
        if (sync_cb_ && sync(finish_reason, 0.0) < 0) {
          return RtCycleOutcome{state_id, false, next_period};
        }
      }
    } else {
      const int32_t slot = current_plan_.active_state_slot;
      state_id = states_[slot].state_id;
      next_period = states_[slot].desired_period_ns;
      state_elapsed_sec_ += dt;
      int32_t post = kRtSyncNone;
      ready = sample_native_state(slot, dt, true, &step_output_frame_, &post);
      if (post == kRtSyncReplayFinished) {
        // Preserve the final sample. Pre-step finish checks hold the preceding
        // command for this tick, rather than running the policy a second time.
        if (ready) last_motor_frame_.copy_from(step_output_frame_);
        else step_output_frame_.copy_from(last_motor_frame_);
        if (sync(post, 0.0) < 0) return RtCycleOutcome{state_id, false, next_period};
        ready = true;
      } else if (!ready) {
        throw std::runtime_error("原生策略推理失败 state_id=" + std::to_string(state_id));
      }
    }
  }

  if (ready) {
    last_motor_frame_.copy_from(step_output_frame_);
    if (fast_io_state_) {
      const bool permitted = !protection_latched() && state_id != imu_prot_state_id_ &&
          (override_allow_in_zero_torque_ || state_id != zero_torque_state_id_);
      fast_io_state_->motor_override().apply_in_place(
          step_output_frame_.pos.data(), step_output_frame_.vel.data(),
          step_output_frame_.torque.data(), step_output_frame_.kp.data(),
          step_output_frame_.kd.data(), robot_dof_, RtMonotonicNowNs(), permitted);
    }
    publish_frame();
  }
  if (used_python) fallback_cycles_.fetch_add(1, std::memory_order_relaxed);
  else native_cycles_.fetch_add(1, std::memory_order_relaxed);
  publish_telemetry(state_id);
  return RtCycleOutcome{state_id, ready, next_period};
}

}  // namespace bxi_fast_io
