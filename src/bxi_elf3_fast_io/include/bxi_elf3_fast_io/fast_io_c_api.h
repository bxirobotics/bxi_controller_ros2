#ifndef BXI_ELF3_FAST_IO_C_API_H_
#define BXI_ELF3_FAST_IO_C_API_H_

#include <stddef.h>
#include <stdint.h>

#ifdef _WIN32
#define BXI_API_EXPORT __declspec(dllexport)
#else
#define BXI_API_EXPORT __attribute__((visibility("default")))
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef struct BxiFastIoHandle BxiFastIoHandle;
typedef struct BxiRtSchedulerHandle BxiRtSchedulerHandle;
typedef struct BxiRtPolicyHandle BxiRtPolicyHandle;
typedef struct BxiRtEngineHandle BxiRtEngineHandle;
typedef struct BxiPxreaReaderHandle BxiPxreaReaderHandle;

typedef struct BxiFastIoImuSnapshot {
  double quat_xyzw[4];
  double gyro[3];
  double accel[3];
  int64_t stamp_ns;
  int64_t last_rx_mono_ns;
  uint8_t received;
  uint8_t reserved[7];
} BxiFastIoImuSnapshot;

typedef struct BxiFastIoDiagnostics {
  uint64_t joint_rx_count;
  uint64_t joint_invalid_count;
  uint64_t imu_rx_count;
  uint64_t imu_accepted_count;
  uint64_t imu_rejected_count;
  int64_t last_imu_entry_mono_ns;
  int64_t last_imu_accept_mono_ns;
  int64_t max_imu_gap_ns;
  double last_imu_header_age_ms;
  uint8_t has_imu_header_age;
  uint8_t reserved[7];
} BxiFastIoDiagnostics;

typedef struct BxiFastIoMotionSnapshot {
  float vel_des[3];
  int32_t slots[21];
  int64_t mono_ns;
} BxiFastIoMotionSnapshot;

/* ------------------- Legacy & Extended Fast I/O C API -------------------- */

BXI_API_EXPORT BxiFastIoHandle* bxi_fast_io_create(
    const char* node_name,
    const char* topic_prefix,
    const char* frame_id,
    const char* owner_id,
    int io_cpu);

BXI_API_EXPORT void bxi_fast_io_destroy(BxiFastIoHandle* handle);

BXI_API_EXPORT int32_t bxi_fast_io_enable_remote_and_override(
    BxiFastIoHandle* handle,
    const char* motion_topic,
    const char* override_topic,
    double override_timeout_sec,
    double override_release_blend_sec);

BXI_API_EXPORT int32_t bxi_fast_io_joint_count(const BxiFastIoHandle* handle);

BXI_API_EXPORT int32_t bxi_fast_io_copy_joint_names(
    const BxiFastIoHandle* handle,
    char* out_buf,
    size_t buf_size);

BXI_API_EXPORT int32_t bxi_fast_io_snapshot_joints(
    const BxiFastIoHandle* handle,
    float* out_pos,
    float* out_vel,
    int32_t expected_dof,
    int64_t* out_timestamp_ns);

BXI_API_EXPORT int32_t bxi_fast_io_snapshot_joints_full(
    const BxiFastIoHandle* handle,
    float* out_pos,
    float* out_vel,
    float* out_effort,
    int32_t expected_dof,
    uint8_t* out_has_effort,
    int64_t* out_timestamp_ns);

BXI_API_EXPORT int32_t bxi_fast_io_snapshot_imu(
    const BxiFastIoHandle* handle,
    BxiFastIoImuSnapshot* out_imu);

BXI_API_EXPORT int32_t bxi_fast_io_snapshot_motion(
    const BxiFastIoHandle* handle,
    BxiFastIoMotionSnapshot* out_motion);

BXI_API_EXPORT int32_t bxi_fast_io_pop_motion_edge(
    BxiFastIoHandle* handle,
    BxiFastIoMotionSnapshot* out_motion);

BXI_API_EXPORT int32_t bxi_fast_io_get_diagnostics(
    BxiFastIoHandle* handle,
    BxiFastIoDiagnostics* out_diag,
    int32_t reset_window);

BXI_API_EXPORT int32_t bxi_fast_io_publish_cmd(
    BxiFastIoHandle* handle,
    const float* pos,
    const float* vel,
    const float* torque,
    const float* kp,
    const float* kd,
    int32_t dof,
    int32_t stamp_sec,
    uint32_t stamp_nanosec);

/* Optional zero-GIL CANFD passthrough bridge (opt-in, disabled by default). */
BXI_API_EXPORT int32_t bxi_fast_io_enable_canfd(
    BxiFastIoHandle* handle,
    const char* tx_topic,
    const char* rx_topic);

BXI_API_EXPORT int32_t bxi_fast_io_send_canfd(
    BxiFastIoHandle* handle,
    uint8_t bus,
    uint32_t can_id,
    uint8_t flags,
    const uint8_t* data,
    uint8_t len);

BXI_API_EXPORT int32_t bxi_fast_io_read_canfd_rx(
    const BxiFastIoHandle* handle,
    uint8_t bus,
    uint32_t* out_can_id,
    uint8_t* out_flags,
    uint8_t* out_len,
    uint8_t out_data64[64],
    int64_t* out_mono_ns,
    uint64_t* out_sequence);

/* ---------------- Absolute-Time Scheduler & Ring Stats C API -------------- */

typedef struct BxiRtTimingCSnapshot {
  double period_ms;
  double compute_budget_ms;
  uint64_t window_cycles;
  uint64_t window_budget_overruns;
  uint64_t window_deadline_misses;
  uint64_t window_skipped_periods;
  uint64_t total_cycles;
  uint64_t total_budget_overruns;
  uint64_t total_deadline_misses;
  uint64_t total_skipped_periods;
  int32_t last_state_id;
  int32_t has_last_miss;
  int32_t last_miss_state_id;
  int32_t reserved0;
  double last_miss_period_ms;
  double last_miss_wake_late_ms;
  double last_miss_cycle_ms;
  double last_miss_finish_late_ms;
  uint64_t last_miss_count;
  double wake_p50_ms, wake_p95_ms, wake_p99_ms, wake_max_ms;
  double cycle_p50_ms, cycle_p95_ms, cycle_p99_ms, cycle_max_ms;
  double interval_p50_ms, interval_p95_ms, interval_p99_ms, interval_max_ms;
  double finish_p50_ms, finish_p95_ms, finish_p99_ms, finish_max_ms;
} BxiRtTimingCSnapshot;

typedef struct BxiRtDeadlineMissCEvent {
  int32_t state_id;
  int32_t reserved0;
  double period_ms;
  double wake_late_ms;
  double cycle_ms;
  double finish_late_ms;
  uint64_t count;
} BxiRtDeadlineMissCEvent;

BXI_API_EXPORT int64_t bxi_rt_monotonic_now_ns(void);

BXI_API_EXPORT BxiRtSchedulerHandle* bxi_rt_scheduler_create(
    int64_t period_ns,
    int64_t compute_budget_ns,
    int64_t deadline_tolerance_ns);

BXI_API_EXPORT void bxi_rt_scheduler_destroy(BxiRtSchedulerHandle* sched);

BXI_API_EXPORT void bxi_rt_scheduler_request_stop(BxiRtSchedulerHandle* sched);

BXI_API_EXPORT int32_t bxi_rt_scheduler_wait_until_ns(
    BxiRtSchedulerHandle* sched,
    int64_t target_ns);

BXI_API_EXPORT void bxi_rt_scheduler_record_cycle(
    BxiRtSchedulerHandle* sched,
    int32_t state_id,
    int64_t period_ns,
    int64_t wake_late_ns,
    int64_t cycle_ns,
    int64_t frame_interval_ns,
    int64_t finish_late_ns,
    int64_t skipped_periods);

BXI_API_EXPORT void bxi_rt_scheduler_reset_window(BxiRtSchedulerHandle* sched);

BXI_API_EXPORT void bxi_rt_scheduler_get_timing(
    BxiRtSchedulerHandle* sched,
    BxiRtTimingCSnapshot* out_snap,
    int32_t reset_window);

BXI_API_EXPORT void bxi_rt_scheduler_get_status(
    const BxiRtSchedulerHandle* sched,
    BxiRtTimingCSnapshot* out_snap);

/* ----------------- Native Policy Kernels & Dual Backends ------------------ */

/* backend_type: 1 = ONNX Runtime C API, 2 = RKNN C API (librknnrt.so) */
enum {
  BXI_RT_BACKEND_ONNX = 1,
  BXI_RT_BACKEND_RKNN = 2
};

typedef struct BxiRtMotionCConfig {
  int32_t is_history_mode;
  int32_t include_gravity;
  int32_t reference_residual;
  int32_t fixed_pos;
  int32_t start_frame;
  int32_t num_frames;
  int32_t dof;
  int32_t num_window_offsets;
  const int32_t* window_offsets;
  int32_t num_features;
  const uint8_t* feature_kinds;
  const int32_t* feature_history_lengths;
} BxiRtMotionCConfig;

BXI_API_EXPORT BxiRtPolicyHandle* bxi_rt_policy_create_normal(
    int32_t backend_type,
    const char* model_path,
    const char* lib_path,
    int32_t intra_op_threads,
    int32_t rknn_core_mask,
    int32_t dof,
    const float* default_pos,
    const float* kp,
    const float* kd,
    const float* action_scale,
    char* err_buf,
    size_t err_buf_size);

BXI_API_EXPORT BxiRtPolicyHandle* bxi_rt_policy_create_amp(
    int32_t backend_type,
    const char* model_path,
    const char* lib_path,
    int32_t intra_op_threads,
    int32_t rknn_core_mask,
    int32_t full_dof,
    const float* default_pos,
    const float* kp,
    const float* kd,
    const float* action_scale,
    const int32_t* subset_indices,
    int32_t subset_count,
    char* err_buf,
    size_t err_buf_size);

BXI_API_EXPORT BxiRtPolicyHandle* bxi_rt_policy_create_motion(
    int32_t backend_type,
    const char* model_path,
    const char* lib_path,
    int32_t intra_op_threads,
    int32_t rknn_core_mask,
    const BxiRtMotionCConfig* cfg,
    const float* default_pos,
    const float* kp,
    const float* kd,
    const float* action_scale,
    const float* motion_quat_wxyz,
    const float* motion_joint_pos,
    const float* motion_joint_vel,
    char* err_buf,
    size_t err_buf_size);

BXI_API_EXPORT void bxi_rt_policy_destroy(BxiRtPolicyHandle* pol);

BXI_API_EXPORT void bxi_rt_policy_reset(
    BxiRtPolicyHandle* pol,
    const float* joint_pos,
    const float* joint_vel,
    const double* quat_wxyz,
    const double* omega,
    const float* cmd_vel);

BXI_API_EXPORT void bxi_rt_policy_configure_range(
    BxiRtPolicyHandle* pol,
    int32_t start_frame,
    int32_t end_frame);

BXI_API_EXPORT int32_t bxi_rt_policy_finished(
    const BxiRtPolicyHandle* pol,
    int32_t trim);

BXI_API_EXPORT int32_t bxi_rt_policy_step(
    BxiRtPolicyHandle* pol,
    const float* joint_pos,
    const float* joint_vel,
    const double* quat_wxyz,
    const double* omega,
    const float* cmd_vel,
    const float* base_lin_vel,
    double dt_sec,
    int32_t advance,
    int32_t advance_motion,
    float* out_target_pos,
    float* out_est_vel,
    char* err_buf,
    size_t err_buf_size);

/* ------------------ 50 Hz Zero-GIL Control Engine C API ------------------- */

typedef int32_t (*BxiRtSyncCallbackFn)(
    int32_t reason,
    double dt_sec,
    float* out_pos,
    float* out_vel,
    float* out_torque,
    float* out_kp,
    float* out_kd,
    int32_t dof,
    int32_t* out_state_id,
    int64_t* out_next_period_ns);

typedef void (*BxiRtMessageCallbackFn)(const char* message);

typedef struct BxiRtStateCSpec {
  int32_t state_id;
  int32_t kind;
  int64_t desired_period_ns;
  int32_t primary_policy_id;
  int32_t secondary_policy_id;

  int32_t robot_dof;
  int32_t policy_dof;
  const int32_t* gather_indices;

  int32_t scatter_source_dof;
  int32_t num_selected;
  const int32_t* selected_source_indices;
  const int32_t* selected_robot_indices;
  int32_t num_missing;
  const int32_t* missing_robot_indices;
  const float* missing_pos;
  const float* missing_kp;
  const float* missing_kd;

  int32_t has_speed_profile;
  float speed_profile[9];  /* vx_s, vx_min, vx_max, vy_s, vy_min, vy_max, yw_s, yw_min, yw_max */
  int32_t use_xy_ema;
  float xy_ema_prev_weight;

  int32_t check_orientation_safety;
  int32_t has_replay_finish;
  int32_t check_finish_before_step;
  int32_t end_frame_trim;
  int32_t playing;

  const float* fixed_pos;
  const float* fixed_kp;
  const float* fixed_kd;
  float protection_kp;
  float protection_kd;

  int32_t clip_frames;
  int32_t clip_dof;
  float clip_fps;
  const int32_t* clip_policy_indices;
  const float* clip_positions;

  int32_t hello_wave_robot_indices[3];
  float hello_wave_kp[3];
  float hello_wave_kd[3];
  int32_t hello_head_robot_indices[2];
  float hello_head_kp;
  float hello_head_kd;
} BxiRtStateCSpec;

typedef struct BxiRtTransitionStepCSpec {
  int32_t type;
  int32_t curve;
  int32_t kp_from;
  int32_t kd_from;
  double duration_sec;
  int32_t sample_from;
  int32_t sample_to;
  int32_t advance_from;
  int32_t advance_to;
} BxiRtTransitionStepCSpec;

typedef struct BxiRtEngineCTelemetry {
  uint64_t loop_count;
  uint64_t native_zero_gil_cycles;
  uint64_t python_fallback_cycles;
  int32_t active_state_id;
  int32_t in_transition;
  int32_t imu_protection_latched;
  int32_t reserved0;
  double state_elapsed_sec;
  float current_cmd_vel[3];
  float transition_elapsed_sec;
} BxiRtEngineCTelemetry;

BXI_API_EXPORT BxiRtEngineHandle* bxi_rt_engine_create(
    BxiFastIoHandle* fast_io,
    int64_t period_ns,
    int64_t compute_budget_ns,
    int64_t deadline_tolerance_ns,
    const int32_t* cpu_affinity,
    int32_t num_cpus,
    int32_t realtime_priority,
    BxiRtSyncCallbackFn sync_cb,
    BxiRtMessageCallbackFn warn_cb,
    BxiRtMessageCallbackFn fatal_cb);

BXI_API_EXPORT void bxi_rt_engine_destroy(BxiRtEngineHandle* eng);

BXI_API_EXPORT int32_t bxi_rt_engine_configure_robot(
    BxiRtEngineHandle* eng,
    int32_t robot_dof,
    int32_t imu_required,
    double imu_timeout_sec,
    float imu_prot_kp,
    float imu_prot_kd,
    int32_t imu_prot_state_id,
    int32_t zero_torque_state_id,
    int32_t override_allow_in_zero_torque);

BXI_API_EXPORT int32_t bxi_rt_engine_attach_policy(
    BxiRtEngineHandle* eng,
    BxiRtPolicyHandle* pol);

BXI_API_EXPORT int32_t bxi_rt_engine_register_state(
    BxiRtEngineHandle* eng,
    const BxiRtStateCSpec* spec);

BXI_API_EXPORT void bxi_rt_engine_set_state_playing(
    BxiRtEngineHandle* eng,
    int32_t state_slot,
    int32_t playing);

BXI_API_EXPORT void bxi_rt_engine_set_state_after_rule(
    BxiRtEngineHandle* eng,
    int32_t state_slot,
    double after_sec);

BXI_API_EXPORT void bxi_rt_engine_update_nav_cmd(
    BxiRtEngineHandle* eng,
    int32_t enabled,
    float vx,
    float vy,
    float vyaw);

BXI_API_EXPORT void bxi_rt_engine_commit_plan(
    BxiRtEngineHandle* eng,
    uint64_t generation,
    int32_t startup_complete,
    int32_t active_state_slot,
    int32_t in_transition,
    int32_t from_state_slot,
    int32_t to_state_slot,
    const BxiRtTransitionStepCSpec* steps,
    int32_t num_steps);

BXI_API_EXPORT void bxi_rt_engine_sync_last_frame(
    BxiRtEngineHandle* eng,
    const float* pos,
    const float* vel,
    const float* torque,
    const float* kp,
    const float* kd,
    int32_t dof);

/* Read from the synchronous control callback or while stopped. */
BXI_API_EXPORT double bxi_rt_engine_read_last_frame(
    const BxiRtEngineHandle* eng, float* pos, float* vel, float* torque,
    float* kp, float* kd, int32_t dof);
BXI_API_EXPORT void bxi_rt_engine_request_sync(BxiRtEngineHandle* eng);
BXI_API_EXPORT void bxi_rt_engine_clear_imu_protection(BxiRtEngineHandle* eng);

BXI_API_EXPORT int32_t bxi_rt_engine_start(BxiRtEngineHandle* eng);

BXI_API_EXPORT void bxi_rt_engine_request_stop(BxiRtEngineHandle* eng);

BXI_API_EXPORT int32_t bxi_rt_engine_stop(BxiRtEngineHandle* eng, double timeout_sec);

BXI_API_EXPORT int64_t bxi_rt_engine_maintenance_wait_ns(
    const BxiRtEngineHandle* eng,
    int64_t minimum_ns);

BXI_API_EXPORT void bxi_rt_engine_get_timing(
    BxiRtEngineHandle* eng,
    BxiRtTimingCSnapshot* out_snap,
    int32_t reset_window);

BXI_API_EXPORT void bxi_rt_engine_get_status(
    const BxiRtEngineHandle* eng,
    BxiRtTimingCSnapshot* out_snap);

BXI_API_EXPORT int32_t bxi_rt_engine_pop_miss(
    BxiRtEngineHandle* eng,
    BxiRtDeadlineMissCEvent* out_miss);

BXI_API_EXPORT void bxi_rt_engine_get_telemetry(
    const BxiRtEngineHandle* eng,
    BxiRtEngineCTelemetry* out_tel);

/* --------------- Extension: Zero-GIL SONIC Teleop Policy API -------------- */

typedef struct BxiRtSonicCConfig {
  int32_t require_live_reference;
  int32_t reserved0;
  double yaw_bias_rad;
  double live_reference_timeout_s;
  double source_blend_seconds;
  float action_clip;
  float reserved1;
} BxiRtSonicCConfig;

typedef struct BxiRtSonicReferenceC {
  float term1_local[720];
  float root_quat[40];
  float wrist[60];
  float head_joint_pos[2];
  float anchor_quat[4];
  uint32_t has_anchor_quat;
  uint32_t reserved1;
  int64_t frame_index;
  int64_t received_mono_ns;
  uint32_t valid;
  uint32_t reserved0;
} BxiRtSonicReferenceC;

typedef struct BxiRtSonicTelemetryC {
  uint64_t inference_sequence;
  int64_t active_frame_index;
  uint8_t source;
  uint8_t motion_token_valid;
  uint8_t source_blend_active;
  uint8_t reserved0[5];
  float yaw_offset_rad;
  float head_joint_target[2];
  float motion_token[64];
} BxiRtSonicTelemetryC;

BXI_API_EXPORT BxiRtPolicyHandle* bxi_rt_policy_create_sonic(
    int32_t backend_type,
    const char* model_path,
    const char* lib_path,
    int32_t intra_op_threads,
    int32_t rknn_core_mask,
    const BxiRtSonicCConfig* cfg,
    const float* default_pos,
    const float* kp,
    const float* kd,
    const float* action_scale,
    const BxiRtSonicReferenceC* idle_frame,
    char* err_buf,
    size_t err_buf_size);

BXI_API_EXPORT int32_t bxi_rt_policy_sonic_push_reference(
    BxiRtPolicyHandle* pol,
    const BxiRtSonicReferenceC* frame);

BXI_API_EXPORT int32_t bxi_rt_policy_sonic_reset_yaw(
    BxiRtPolicyHandle* pol);

BXI_API_EXPORT int32_t bxi_rt_policy_sonic_get_telemetry(
    const BxiRtPolicyHandle* pol,
    BxiRtSonicTelemetryC* out_tel);

/* ------------ Extension: Event-Driven PICO PXREA Reader C API ------------- */

typedef struct BxiPxreaControllerCState {
  float pose[7];
  float trigger;
  float grip;
  float axis_x;
  float axis_y;
  uint8_t primary_button;
  uint8_t secondary_button;
  uint8_t menu_button;
  uint8_t axis_click;
} BxiPxreaControllerCState;

typedef struct BxiPxreaPicoCSample {
  int64_t device_timestamp_ns;
  int64_t received_mono_ns;
  uint64_t sequence;
  uint8_t body_available;
  uint8_t controller_available;
  uint8_t head_available;
  uint8_t reserved0;
  float head_pose[7];
  float body_poses[24 * 7];
  BxiPxreaControllerCState left_ctrl;
  BxiPxreaControllerCState right_ctrl;
} BxiPxreaPicoCSample;

BXI_API_EXPORT BxiPxreaReaderHandle* bxi_pxrea_reader_create(void);
BXI_API_EXPORT void bxi_pxrea_reader_destroy(BxiPxreaReaderHandle* reader);

BXI_API_EXPORT int32_t bxi_pxrea_reader_open(
    BxiPxreaReaderHandle* reader,
    const char* sdk_library_path,
    char* err_buf,
    size_t err_buf_size);

BXI_API_EXPORT void bxi_pxrea_reader_close(BxiPxreaReaderHandle* reader);

BXI_API_EXPORT int32_t bxi_pxrea_reader_is_connected(
    const BxiPxreaReaderHandle* reader);

BXI_API_EXPORT int32_t bxi_pxrea_reader_feed_json(
    BxiPxreaReaderHandle* reader,
    const char* json_str,
    int64_t received_mono_ns);

BXI_API_EXPORT int32_t bxi_pxrea_reader_read_latest(
    const BxiPxreaReaderHandle* reader,
    BxiPxreaPicoCSample* out_sample);

BXI_API_EXPORT int32_t bxi_pxrea_reader_wait_next(
    BxiPxreaReaderHandle* reader,
    uint64_t last_sequence,
    int32_t timeout_ms,
    BxiPxreaPicoCSample* out_sample);

BXI_API_EXPORT int32_t bxi_pxrea_reader_send_control_json(
    BxiPxreaReaderHandle* reader,
    const char* dev_id,
    const char* json_str);

#ifdef __cplusplus
}
#endif

#endif  // BXI_ELF3_FAST_IO_C_API_H_
