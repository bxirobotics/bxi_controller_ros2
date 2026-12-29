#ifndef BXI_FAST_IO_RT_CONTROL_ENGINE_HPP_
#define BXI_FAST_IO_RT_CONTROL_ENGINE_HPP_

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "bxi_fast_io/fast_io/fast_io_state.hpp"
#include "bxi_fast_io/rt_engine/rt_policy_kernels.hpp"
#include "bxi_fast_io/rt_engine/rt_scheduler.hpp"
#include "bxi_fast_io/rt_engine/rt_triple_buffer.hpp"

namespace bxi_fast_io {

enum class NativeStateKind : int32_t {
  kPythonFallback = 0,
  kZeroTorque = 1,
  kImuProtection = 2,
  kFixedPose = 3,
  kSinglePolicy = 4,
  kNormalWalkStand = 5,
  kApplauseOverlay = 6,
  kHelloOverlay = 7,
};

struct SpeedProfileSpec {
  bool enabled = false;
  float vx_scale = 1.0f;
  float vx_min = -1e9f;
  float vx_max = 1e9f;
  float vy_scale = 1.0f;
  float vy_min = -1e9f;
  float vy_max = 1e9f;
  float yaw_scale = 1.0f;
  float yaw_min = -1e9f;
  float yaw_max = 1e9f;
};

struct NavigationCmdSlot {
  bool enabled = false;
  float cmd[3]{0.0f, 0.0f, 0.0f};
};

struct NativeStateSpec {
  int32_t state_id = 0;
  NativeStateKind kind = NativeStateKind::kPythonFallback;
  int64_t desired_period_ns = 20000000LL;  // 50 Hz default

  // Primary & secondary (standing) registered C++ policy indices (-1 if none):
  int32_t primary_policy_id = -1;
  int32_t secondary_policy_id = -1;

  // Mapper between robot canonical layout and this state's policy/output layout:
  CompiledJointMapper mapper;

  // Command velocity profile & optional EMA smoothing (e.g. AmpRun 0.98/0.02):
  SpeedProfileSpec speed_profile{};
  bool use_xy_ema = false;
  float xy_ema_prev_weight = 0.98f;

  // Safety & replay completion flags:
  bool check_orientation_safety = false;
  bool has_replay_finish = false;
  bool check_finish_before_step = false;
  int32_t end_frame_trim = 0;
  bool playing = true;

  // Fixed pose / ImuProtection parameters:
  std::vector<float> fixed_pos;
  std::vector<float> fixed_kp;
  std::vector<float> fixed_kd;
  float protection_kp = 20.0f;
  float protection_kd = 2.0f;

  // Applause arm clip overlay ([clip_frames * clip_dof]):
  int32_t clip_frames = 0;
  int32_t clip_dof = 0;
  float clip_fps = 50.0f;
  std::vector<int32_t> clip_policy_indices;
  std::vector<float> clip_positions;

  // Hello wave + head sine overlay indices in robot layout:
  std::array<int32_t, 3> hello_wave_robot_indices{-1, -1, -1};
  std::array<float, 3> hello_wave_kp{0.0f, 0.0f, 0.0f};
  std::array<float, 3> hello_wave_kd{0.0f, 0.0f, 0.0f};
  std::array<int32_t, 2> hello_head_robot_indices{-1, -1};
  float hello_head_kp = 16.747f;
  float hello_head_kd = 1.066f;
};

enum class NativeTransitionStepType : int32_t {
  kInstant = 0,
  kHold = 1,
  kEntryGainRamp = 2,
  kRunningBlend = 3,
};

struct NativeTransitionStepSpec {
  NativeTransitionStepType type = NativeTransitionStepType::kInstant;
  double duration_sec = 0.0;
  NativeBlendCurve curve = NativeBlendCurve::kSmoothstep;
  NativeGainStart kp_from = NativeGainStart::kCurrent;
  NativeGainStart kd_from = NativeGainStart::kTarget;
  bool sample_from = true;
  bool sample_to = true;
  bool advance_from = true;
  bool advance_to = false;
};

struct NativeActivePlan {
  uint64_t generation = 0;
  bool startup_complete = false;
  int32_t active_state_slot = -1;

  bool in_transition = false;
  int32_t from_state_slot = -1;
  int32_t to_state_slot = -1;
  std::vector<NativeTransitionStepSpec> transition_steps;
};

enum RtControlSyncReason : int32_t {
  kRtSyncNone = 0,
  kRtSyncStartup = 1,
  kRtSyncPythonStateFallback = 2,
  kRtSyncRemoteButtonEdge = 3,
  kRtSyncReplayFinished = 4,
  kRtSyncOrientationUnsafe = 5,
  kRtSyncImuTimeout = 6,
  kRtSyncTransitionFinished = 7,
  kRtSyncAfterRuleDue = 8,
  kRtSyncControlRequest = 9,
};

struct RtMotorBuffer {
  std::vector<float> pos;
  std::vector<float> vel;
  std::vector<float> torque;
  std::vector<float> kp;
  std::vector<float> kd;

  void resize(size_t dof) {
    pos.assign(dof, 0.0f);
    vel.assign(dof, 0.0f);
    torque.assign(dof, 0.0f);
    kp.assign(dof, 0.0f);
    kd.assign(dof, 0.0f);
  }

  void copy_from(const RtMotorBuffer& other) noexcept {
    const size_t bytes = pos.size() * sizeof(float);
    std::memcpy(pos.data(), other.pos.data(), bytes);
    std::memcpy(vel.data(), other.vel.data(), bytes);
    std::memcpy(torque.data(), other.torque.data(), bytes);
    std::memcpy(kp.data(), other.kp.data(), bytes);
    std::memcpy(kd.data(), other.kd.data(), bytes);
  }
};

/**
 * Callback invoked ONLY on control-plane boundary ticks (startup, button press,
 * replay end, safety trigger, or external non-native custom Python Mod state).
 * Steady-state 50 Hz ticks in native states NEVER invoke this callback (0-GIL).
 *
 * Returns 1 if Python produced an explicit motor frame in `out_*` for this tick,
 * 0 if C++ should continue executing the newly updated native plan, or -1 if
 * inactive (startup).
 */
using ControlPlaneSyncCallback = std::function<int32_t(
    int32_t reason,
    double dt_sec,
    float* out_pos,
    float* out_vel,
    float* out_torque,
    float* out_kp,
    float* out_kd,
    int32_t dof,
    int32_t* out_state_id,
    int64_t* out_next_period_ns)>;

using DirectPublishCallback = std::function<void(
    const float* pos,
    const float* vel,
    const float* torque,
    const float* kp,
    const float* kd,
    int32_t dof)>;

enum class ProtectionReason : uint8_t {
  kNone, kRequested, kImuTimeout, kActuatorTimeout, kBothTimeouts
};

struct RtEngineTelemetry {
  uint64_t loop_count = 0;
  uint64_t native_zero_gil_cycles = 0;
  uint64_t python_fallback_cycles = 0;
  int32_t active_state_id = 0;
  bool in_transition = false;
  bool imu_protection_latched = false;
  ProtectionReason protection_reason = ProtectionReason::kNone;
  double state_elapsed_sec = 0.0;
  double transition_elapsed_sec = 0.0;
  float current_cmd_vel[3]{0.0f, 0.0f, 0.0f};
};

class RtControlEngine {
 public:
  RtControlEngine(
      RtSchedulerConfig sched_cfg,
      FastIoState* fast_io_state,
      DirectPublishCallback publish_cb,
      ControlPlaneSyncCallback sync_cb = nullptr,
      RtScheduler::ScheduleWarningCallback warn_cb = nullptr,
      RtScheduler::FatalCallback fatal_cb = nullptr);

  ~RtControlEngine();

  bool configure_robot(
      int32_t robot_dof,
      bool imu_required,
      double imu_runtime_timeout_sec,
      float imu_prot_kp,
      float imu_prot_kd,
      int32_t imu_prot_state_id,
      int32_t zero_torque_state_id,
      bool override_allow_in_zero_torque);

  void configure_safety_timeouts(
      double motion_cmd_timeout_sec,
      double actuator_timeout_sec) noexcept {
    if (fast_io_state_ != nullptr) {
      fast_io_state_->set_motion_command_timeout_ns(
          motion_cmd_timeout_sec > 0.0
              ? static_cast<int64_t>(motion_cmd_timeout_sec * 1e9)
              : 0);
    }
    actuator_timeout_ns_ = actuator_timeout_sec > 0.0
        ? static_cast<int64_t>(actuator_timeout_sec * 1e9)
        : 0;
  }

  int32_t register_policy(std::shared_ptr<RtPolicyKernel> policy);
  RtPolicyKernel* get_policy(int32_t policy_id) noexcept;

  int32_t register_or_update_state(const NativeStateSpec& spec);
  void set_state_playing(int32_t state_slot, bool playing) noexcept;
  void set_state_after_rule(int32_t state_slot, double after_sec) noexcept;
  void update_navigation_cmd(bool enabled, float vx, float vy, float vyaw) noexcept;

  void commit_plan(const NativeActivePlan& plan);
  void sync_last_motor_frame(
      const float* pos,
      const float* vel,
      const float* torque,
      const float* kp,
      const float* kd,
      int32_t dof) noexcept;

  // Only the cycle callback (or a stopped engine) may access the live frame.
  double read_last_frame(float* pos, float* vel, float* torque, float* kp,
                         float* kd, int32_t dof) const noexcept;
  void request_sync() noexcept { sync_requested_.store(true, std::memory_order_release); }
  bool clear_imu_protection() noexcept;

  bool start() { return scheduler_.start(); }
  void request_stop() noexcept { scheduler_.request_stop(); }
  bool stop(double timeout_sec = 5.0) { return scheduler_.stop(timeout_sec); }

  RtScheduler& scheduler() noexcept { return scheduler_; }
  const RtScheduler& scheduler() const noexcept { return scheduler_; }

  void get_telemetry(RtEngineTelemetry* out) const noexcept;

  // Execute one deterministic control tick manually (also useful for unit tests).
  RtCycleOutcome step_once(int64_t cycle_period_ns);

 private:
  static constexpr size_t kMaxNativePolicies = 128;
  static constexpr size_t kMaxNativeStates = 128;

  struct StateRuntimeVars {
    float ema_prev_cmd[3]{0.0f, 0.0f, 0.0f};
    bool stand_active = false;
    bool stand_failed = false;
    double idle_elapsed = 0.0;
    double blend_elapsed = 0.3;
    std::vector<float> blend_start_pos;
    double clip_cursor = 0.0;
    int64_t exact_clip_frame = 0;
    bool clip_exact_50hz = true;
    int32_t hello_shaketime = 0;
    double hello_head_phase = 0.0;
    std::atomic<double> after_rule_sec{-1.0};
    std::atomic<bool> playing{true};
  };

  void enter_native_state(int32_t slot, bool from_transition = false) noexcept;
  void pull_plan();
  void publish_frame();
  void publish_telemetry(int32_t state_id) noexcept;
  void compute_state_cmd_vel(
      int32_t slot,
      const float raw_cmd[3],
      bool advance,
      float out_cmd[3]) noexcept;
  bool sample_native_state(
      int32_t slot,
      double dt,
      bool advance,
      RtMotorBuffer* out_robot_frame,
      int32_t* out_sync_reason) noexcept;
  bool compute_native_entry_frame(
      int32_t slot,
      RtMotorBuffer* out_robot_frame) noexcept;
  void begin_native_transition_step(size_t step_idx) noexcept;
  bool run_native_transition(
      double dt,
      RtMotorBuffer* out_robot_frame,
      bool* out_finished,
      int32_t* out_sync_reason) noexcept;
  void latch_imu_protection(ProtectionReason reason = ProtectionReason::kRequested) noexcept;
  bool protection_latched() const noexcept {
    return protection_reason_.load(std::memory_order_acquire) != ProtectionReason::kNone;
  }

  FastIoState* fast_io_state_ = nullptr;
  DirectPublishCallback publish_cb_;
  ControlPlaneSyncCallback sync_cb_;
  RtScheduler scheduler_;

  int32_t robot_dof_ = 0;
  bool imu_required_ = false;
  int64_t imu_timeout_ns_ = 1000000000LL;
  int64_t actuator_timeout_ns_ = 500000000LL;     // 0.5 s 关节状态断流触发原生安全保护
  float imu_prot_kp_ = 20.0f;
  float imu_prot_kd_ = 2.0f;
  int32_t imu_prot_state_id_ = -1;
  int32_t zero_torque_state_id_ = -1;
  bool override_allow_in_zero_torque_ = false;

  std::mutex config_mtx_;
  std::atomic<std::thread::id> rt_thread_id_{};
  std::array<std::shared_ptr<RtPolicyKernel>, kMaxNativePolicies> policies_{};
  std::atomic<size_t> num_policies_{0};
  std::array<NativeStateSpec, kMaxNativeStates> states_{};
  std::array<StateRuntimeVars, kMaxNativeStates> state_vars_{};
  std::atomic<size_t> num_states_{0};

  TripleBuffer<NativeActivePlan> plan_buffer_;
  std::mutex nav_writer_mtx_;
  TripleBuffer<NavigationCmdSlot> nav_cmd_buffer_;
  uint64_t active_plan_gen_ = 0;
  NativeActivePlan current_plan_{};

  // Control-thread local pre-allocated workspaces (zero heap allocs at 50 Hz):
  std::vector<float> cur_joint_pos_;
  std::vector<float> cur_joint_vel_;
  std::vector<float> policy_q_scratch_;
  std::vector<float> policy_dq_scratch_;
  std::vector<float> policy_target_scratch_;
  std::vector<float> blend_velocity_scratch_;
  ImuSnapshot cur_imu_{};
  double cur_quat_wxyz_[4]{1.0, 0.0, 0.0, 0.0};
  float cur_raw_cmd_[3]{0.0f, 0.0f, 0.0f};
  float cur_resolved_cmd_[3]{0.0f, 0.0f, 0.0f};
  std::atomic<bool> sync_requested_{false};

  bool imu_ever_received_ = false;
  bool joints_ever_received_ = false;
  std::atomic<ProtectionReason> protection_reason_{ProtectionReason::kNone};
  RtMotorBuffer imu_protection_frame_;

  RtMotorBuffer last_motor_frame_;
  RtMotorBuffer step_output_frame_;
  RtMotorBuffer trans_hold_frame_;
  RtMotorBuffer trans_to_entry_frame_;
  RtMotorBuffer trans_from_frame_;
  RtMotorBuffer trans_to_frame_;
  std::vector<float> trans_kp_start_;
  std::vector<float> trans_kd_start_;

  size_t trans_step_idx_ = 0;
  bool trans_step_started_ = false;
  double trans_step_elapsed_ = 0.0;
  double transition_elapsed_ = 0.0;
  double state_elapsed_sec_ = 0.0;

  std::atomic<uint64_t> loop_count_{0};
  std::atomic<uint64_t> native_cycles_{0};
  std::atomic<uint64_t> fallback_cycles_{0};
  std::atomic<int32_t> telemetry_state_id_{0};
  std::atomic<bool> telemetry_in_trans_{false};
  std::atomic<double> telemetry_state_elapsed_{0.0};
  std::atomic<double> telemetry_transition_elapsed_{0.0};
  std::atomic<float> telemetry_cmd_vx_{0.0f};
  std::atomic<float> telemetry_cmd_vy_{0.0f};
  std::atomic<float> telemetry_cmd_vyaw_{0.0f};
};

}  // namespace bxi_fast_io

#endif  // BXI_FAST_IO_RT_CONTROL_ENGINE_HPP_
