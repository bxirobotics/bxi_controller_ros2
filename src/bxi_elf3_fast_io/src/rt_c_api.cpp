#include "bxi_elf3_fast_io/fast_io_c_api.h"
#include "bxi_elf3_fast_io/pxrea_pico_reader.hpp"
#include "bxi_elf3_fast_io/rt_control_engine.hpp"
#include "bxi_elf3_fast_io/rt_inference.hpp"
#include "bxi_elf3_fast_io/rt_policy_kernels.hpp"
#include "bxi_elf3_fast_io/rt_scheduler.hpp"
#include "bxi_elf3_fast_io/rt_sonic_policy.hpp"

#include <algorithm>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace bxi_elf3_fast_io {
// Internal hooks provided by fast_io_bridge.cpp when linked with ROS 2 rclcpp,
// or null stubs in standalone ROS-free unit test builds.
FastIoState* GetFastIoInternalState(BxiFastIoHandle* handle) noexcept;
bool FastIoDirectPublishRaw(
    BxiFastIoHandle* handle,
    const float* pos,
    const float* vel,
    const float* torque,
    const float* kp,
    const float* kd,
    int32_t dof) noexcept;
}  // namespace bxi_elf3_fast_io

struct BxiRtSchedulerHandle {
  bxi_elf3_fast_io::RtScheduler scheduler;

  explicit BxiRtSchedulerHandle(bxi_elf3_fast_io::RtSchedulerConfig cfg)
      : scheduler(
            std::move(cfg),
            [](int64_t p_ns) {
              return bxi_elf3_fast_io::RtCycleOutcome{0, false, p_ns};
            }) {}
};

struct BxiRtPolicyHandle {
  std::shared_ptr<bxi_elf3_fast_io::RtPolicyKernel> kernel;
};

struct BxiRtEngineHandle {
  std::unique_ptr<bxi_elf3_fast_io::RtControlEngine> engine;
};

struct BxiPxreaReaderHandle {
  bxi_elf3_fast_io::PxreaPicoReader reader;
};

namespace {

void WriteErrorBuffer(const std::string& msg, char* buf, size_t size) noexcept {
  if (buf == nullptr || size == 0) {
    return;
  }
  const size_t n = std::min(msg.size(), size - 1);
  std::memcpy(buf, msg.data(), n);
  buf[n] = '\0';
}

void CopyTimingToC(
    const bxi_elf3_fast_io::RtTimingSnapshot& src,
    BxiRtTimingCSnapshot* dst) noexcept {
  if (dst == nullptr) return;
  std::memset(dst, 0, sizeof(*dst));
  dst->period_ms = src.period_ms;
  dst->compute_budget_ms = src.compute_budget_ms;
  dst->window_cycles = src.window_cycles;
  dst->window_budget_overruns = src.window_budget_overruns;
  dst->window_deadline_misses = src.window_deadline_misses;
  dst->window_skipped_periods = src.window_skipped_periods;
  dst->total_cycles = src.total_cycles;
  dst->total_budget_overruns = src.total_budget_overruns;
  dst->total_deadline_misses = src.total_deadline_misses;
  dst->total_skipped_periods = src.total_skipped_periods;
  dst->last_state_id = src.last_state_id;
  dst->has_last_miss = src.has_last_miss ? 1 : 0;
  dst->last_miss_state_id = src.last_miss.state_id;
  dst->last_miss_period_ms = src.last_miss.period_ms;
  dst->last_miss_wake_late_ms = src.last_miss.wake_late_ms;
  dst->last_miss_cycle_ms = src.last_miss.cycle_ms;
  dst->last_miss_finish_late_ms = src.last_miss.finish_late_ms;
  dst->last_miss_count = src.last_miss.count;

  dst->wake_p50_ms = src.wake_late_ms.p50;
  dst->wake_p95_ms = src.wake_late_ms.p95;
  dst->wake_p99_ms = src.wake_late_ms.p99;
  dst->wake_max_ms = src.wake_late_ms.max;

  dst->cycle_p50_ms = src.cycle_ms.p50;
  dst->cycle_p95_ms = src.cycle_ms.p95;
  dst->cycle_p99_ms = src.cycle_ms.p99;
  dst->cycle_max_ms = src.cycle_ms.max;

  dst->interval_p50_ms = src.frame_interval_ms.p50;
  dst->interval_p95_ms = src.frame_interval_ms.p95;
  dst->interval_p99_ms = src.frame_interval_ms.p99;
  dst->interval_max_ms = src.frame_interval_ms.max;

  dst->finish_p50_ms = src.finish_late_ms.p50;
  dst->finish_p95_ms = src.finish_late_ms.p95;
  dst->finish_p99_ms = src.finish_late_ms.p99;
  dst->finish_max_ms = src.finish_late_ms.max;
}

std::unique_ptr<bxi_elf3_fast_io::RtInferenceSession> OpenBackendByType(
    int32_t backend_type,
    const char* model_path,
    const char* lib_path,
    int32_t intra_op_threads,
    int32_t rknn_core_mask,
    std::string* out_err) {
  if (model_path == nullptr || model_path[0] == '\0') {
    if (out_err != nullptr) *out_err = "empty model_path";
    return nullptr;
  }
  const std::string mpath(model_path);
  const std::string lpath = (lib_path != nullptr) ? std::string(lib_path) : std::string();
  if (backend_type == BXI_RT_BACKEND_ONNX) {
    bxi_elf3_fast_io::OnnxOpenOptions opts;
    opts.model_path = mpath;
    opts.library_path = lpath;
    opts.intra_op_threads = intra_op_threads;
    return bxi_elf3_fast_io::OpenOnnxSession(opts, out_err);
  }
  if (backend_type == BXI_RT_BACKEND_RKNN) {
    bxi_elf3_fast_io::RknnOpenOptions opts;
    opts.model_path = mpath;
    opts.library_path = lpath;
    opts.core_mask = rknn_core_mask;
    return bxi_elf3_fast_io::OpenRknnSession(opts, out_err);
  }
  if (out_err != nullptr) {
    *out_err = "unsupported backend_type=" + std::to_string(backend_type);
  }
  return nullptr;
}

}  // namespace

extern "C" {

int64_t bxi_rt_monotonic_now_ns(void) {
  return bxi_elf3_fast_io::RtMonotonicNowNs();
}

BxiRtSchedulerHandle* bxi_rt_scheduler_create(
    int64_t period_ns,
    int64_t compute_budget_ns,
    int64_t deadline_tolerance_ns) {
  if (period_ns <= 0 || compute_budget_ns < 0 || compute_budget_ns >= period_ns ||
      deadline_tolerance_ns < 0) {
    return nullptr;
  }
  try {
    bxi_elf3_fast_io::RtSchedulerConfig cfg;
    cfg.period_ns = period_ns;
    cfg.compute_budget_ns = compute_budget_ns;
    cfg.deadline_tolerance_ns = deadline_tolerance_ns;
    return new BxiRtSchedulerHandle(std::move(cfg));
  } catch (...) {
    return nullptr;
  }
}

void bxi_rt_scheduler_destroy(BxiRtSchedulerHandle* sched) {
  delete sched;
}

void bxi_rt_scheduler_request_stop(BxiRtSchedulerHandle* sched) {
  if (sched != nullptr) {
    sched->scheduler.request_stop();
  }
}

int32_t bxi_rt_scheduler_wait_until_ns(
    BxiRtSchedulerHandle* sched,
    int64_t target_ns) {
  if (sched == nullptr) return 0;
  return sched->scheduler.wait_until_ns(target_ns) ? 1 : 0;
}

void bxi_rt_scheduler_record_cycle(
    BxiRtSchedulerHandle* sched,
    int32_t state_id,
    int64_t period_ns,
    int64_t wake_late_ns,
    int64_t cycle_ns,
    int64_t frame_interval_ns,
    int64_t finish_late_ns,
    int64_t skipped_periods) {
  if (sched == nullptr) return;
  sched->scheduler.record_external_cycle(
      state_id,
      period_ns,
      wake_late_ns,
      cycle_ns,
      frame_interval_ns,
      finish_late_ns,
      skipped_periods);
}

void bxi_rt_scheduler_reset_window(BxiRtSchedulerHandle* sched) {
  if (sched != nullptr) {
    sched->scheduler.reset_window();
  }
}

void bxi_rt_scheduler_get_timing(
    BxiRtSchedulerHandle* sched,
    BxiRtTimingCSnapshot* out_snap,
    int32_t reset_window) {
  if (sched == nullptr || out_snap == nullptr) return;
  bxi_elf3_fast_io::RtTimingSnapshot snap{};
  sched->scheduler.get_timing_snapshot(&snap, reset_window != 0);
  CopyTimingToC(snap, out_snap);
}

void bxi_rt_scheduler_get_status(
    const BxiRtSchedulerHandle* sched,
    BxiRtTimingCSnapshot* out_snap) {
  if (sched == nullptr || out_snap == nullptr) return;
  bxi_elf3_fast_io::RtTimingSnapshot snap{};
  sched->scheduler.get_status_snapshot(&snap);
  CopyTimingToC(snap, out_snap);
}

/* --------------------- Native Policy Kernels C API ------------------------ */

BxiRtPolicyHandle* bxi_rt_policy_create_normal(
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
    size_t err_buf_size) {
  if (dof <= 0 || default_pos == nullptr || kp == nullptr || kd == nullptr ||
      action_scale == nullptr) {
    WriteErrorBuffer("invalid Normal policy arrays", err_buf, err_buf_size);
    return nullptr;
  }
  try {
    std::string err;
    auto sess = OpenBackendByType(
        backend_type, model_path, lib_path, intra_op_threads, rknn_core_mask, &err);
    if (!sess) {
      WriteErrorBuffer(err, err_buf, err_buf_size);
      return nullptr;
    }
    auto kernel = std::make_shared<bxi_elf3_fast_io::NormalPolicyKernel>();
    if (!kernel->init(
            std::move(sess),
            std::vector<float>(default_pos, default_pos + dof),
            std::vector<float>(kp, kp + dof),
            std::vector<float>(kd, kd + dof),
            std::vector<float>(action_scale, action_scale + dof),
            &err)) {
      WriteErrorBuffer(err, err_buf, err_buf_size);
      return nullptr;
    }
    return new BxiRtPolicyHandle{std::move(kernel)};
  } catch (const std::exception& exc) {
    WriteErrorBuffer(exc.what(), err_buf, err_buf_size);
    return nullptr;
  } catch (...) {
    WriteErrorBuffer("unknown C++ exception in create_normal", err_buf, err_buf_size);
    return nullptr;
  }
}

BxiRtPolicyHandle* bxi_rt_policy_create_amp(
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
    size_t err_buf_size) {
  if (full_dof <= 0 || default_pos == nullptr || kp == nullptr || kd == nullptr ||
      action_scale == nullptr) {
    WriteErrorBuffer("invalid AMP policy arrays", err_buf, err_buf_size);
    return nullptr;
  }
  try {
    std::string err;
    auto sess = OpenBackendByType(
        backend_type, model_path, lib_path, intra_op_threads, rknn_core_mask, &err);
    if (!sess) {
      WriteErrorBuffer(err, err_buf, err_buf_size);
      return nullptr;
    }
    std::vector<int32_t> subset;
    if (subset_indices != nullptr && subset_count > 0) {
      subset.assign(subset_indices, subset_indices + subset_count);
    }
    auto kernel = std::make_shared<bxi_elf3_fast_io::AmpPolicyKernel>();
    if (!kernel->init(
            std::move(sess),
            std::vector<float>(default_pos, default_pos + full_dof),
            std::vector<float>(kp, kp + full_dof),
            std::vector<float>(kd, kd + full_dof),
            std::vector<float>(action_scale, action_scale + full_dof),
            subset,
            &err)) {
      WriteErrorBuffer(err, err_buf, err_buf_size);
      return nullptr;
    }
    return new BxiRtPolicyHandle{std::move(kernel)};
  } catch (const std::exception& exc) {
    WriteErrorBuffer(exc.what(), err_buf, err_buf_size);
    return nullptr;
  } catch (...) {
    WriteErrorBuffer("unknown C++ exception in create_amp", err_buf, err_buf_size);
    return nullptr;
  }
}

BxiRtPolicyHandle* bxi_rt_policy_create_motion(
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
    size_t err_buf_size) {
  if (cfg == nullptr || cfg->dof <= 0 || cfg->num_frames <= 0 ||
      default_pos == nullptr || kp == nullptr || kd == nullptr ||
      action_scale == nullptr || motion_quat_wxyz == nullptr ||
      motion_joint_pos == nullptr || motion_joint_vel == nullptr) {
    WriteErrorBuffer("invalid Motion policy arguments", err_buf, err_buf_size);
    return nullptr;
  }
  try {
    std::string err;
    auto sess = OpenBackendByType(
        backend_type, model_path, lib_path, intra_op_threads, rknn_core_mask, &err);
    if (!sess) {
      WriteErrorBuffer(err, err_buf, err_buf_size);
      return nullptr;
    }
    bxi_elf3_fast_io::MotionKernelConfig mcfg;
    mcfg.is_history_mode = (cfg->is_history_mode != 0);
    mcfg.include_gravity = (cfg->include_gravity != 0);
    mcfg.reference_residual = (cfg->reference_residual != 0);
    mcfg.fixed_pos = (cfg->fixed_pos != 0);
    mcfg.start_frame = cfg->start_frame;
    mcfg.num_frames = cfg->num_frames;
    mcfg.dof = cfg->dof;
    if (cfg->window_offsets != nullptr && cfg->num_window_offsets > 0) {
      mcfg.command_window_offsets.assign(
          cfg->window_offsets, cfg->window_offsets + cfg->num_window_offsets);
    }
    if (cfg->feature_kinds != nullptr && cfg->feature_history_lengths != nullptr &&
        cfg->num_features > 0) {
      mcfg.features.resize(static_cast<size_t>(cfg->num_features));
      for (int32_t i = 0; i < cfg->num_features; ++i) {
        mcfg.features[static_cast<size_t>(i)].kind =
            static_cast<bxi_elf3_fast_io::MotionFeatureKind>(cfg->feature_kinds[i]);
        mcfg.features[static_cast<size_t>(i)].history_length =
            cfg->feature_history_lengths[i];
      }
    }

    const int32_t dof = cfg->dof;
    auto kernel = std::make_shared<bxi_elf3_fast_io::MotionPolicyKernel>();
    if (!kernel->init(
            std::move(sess),
            mcfg,
            std::vector<float>(default_pos, default_pos + dof),
            std::vector<float>(kp, kp + dof),
            std::vector<float>(kd, kd + dof),
            std::vector<float>(action_scale, action_scale + dof),
            motion_quat_wxyz,
            motion_joint_pos,
            motion_joint_vel,
            &err)) {
      WriteErrorBuffer(err, err_buf, err_buf_size);
      return nullptr;
    }
    return new BxiRtPolicyHandle{std::move(kernel)};
  } catch (const std::exception& exc) {
    WriteErrorBuffer(exc.what(), err_buf, err_buf_size);
    return nullptr;
  } catch (...) {
    WriteErrorBuffer("unknown C++ exception in create_motion", err_buf, err_buf_size);
    return nullptr;
  }
}

void bxi_rt_policy_destroy(BxiRtPolicyHandle* pol) {
  delete pol;
}

void bxi_rt_policy_reset(
    BxiRtPolicyHandle* pol,
    const float* joint_pos,
    const float* joint_vel,
    const double* quat_wxyz,
    const double* omega,
    const float* cmd_vel) {
  if (pol == nullptr || !pol->kernel || joint_pos == nullptr || joint_vel == nullptr) {
    return;
  }
  bxi_elf3_fast_io::RtObservationInput obs{};
  obs.joint_pos = joint_pos;
  obs.joint_vel = joint_vel;
  if (quat_wxyz != nullptr) std::memcpy(obs.quat_wxyz, quat_wxyz, 4 * sizeof(double));
  if (omega != nullptr) std::memcpy(obs.omega, omega, 3 * sizeof(double));
  if (cmd_vel != nullptr) std::memcpy(obs.command, cmd_vel, 3 * sizeof(float));
  pol->kernel->reset(obs);
}

void bxi_rt_policy_configure_range(
    BxiRtPolicyHandle* pol,
    int32_t start_frame,
    int32_t end_frame) {
  if (pol != nullptr && pol->kernel) {
    pol->kernel->configure_range(start_frame, end_frame);
  }
}

int32_t bxi_rt_policy_finished(
    const BxiRtPolicyHandle* pol,
    int32_t trim) {
  if (pol == nullptr || !pol->kernel) return 0;
  return pol->kernel->finished(trim) ? 1 : 0;
}

int32_t bxi_rt_policy_step(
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
    size_t err_buf_size) {
  if (pol == nullptr || !pol->kernel || joint_pos == nullptr ||
      joint_vel == nullptr || out_target_pos == nullptr) {
    WriteErrorBuffer("null pointer passed to bxi_rt_policy_step", err_buf, err_buf_size);
    return 0;
  }
  bxi_elf3_fast_io::RtObservationInput obs{};
  obs.joint_pos = joint_pos;
  obs.joint_vel = joint_vel;
  if (quat_wxyz != nullptr) std::memcpy(obs.quat_wxyz, quat_wxyz, 4 * sizeof(double));
  if (omega != nullptr) std::memcpy(obs.omega, omega, 3 * sizeof(double));
  if (cmd_vel != nullptr) std::memcpy(obs.command, cmd_vel, 3 * sizeof(float));
  obs.base_lin_vel = base_lin_vel;

  std::string err;
  if (!pol->kernel->step(
          obs, dt_sec, advance != 0, advance_motion != 0, &err)) {
    WriteErrorBuffer(err, err_buf, err_buf_size);
    return 0;
  }
  std::memcpy(
      out_target_pos,
      pol->kernel->target_pos(),
      pol->kernel->action_dof() * sizeof(float));
  if (out_est_vel != nullptr) {
    std::memcpy(out_est_vel, pol->kernel->estimated_vel(), 3 * sizeof(float));
  }
  return 1;
}

/* --------------------- 50 Hz Control Engine C API ------------------------- */

BxiRtEngineHandle* bxi_rt_engine_create(
    BxiFastIoHandle* fast_io,
    int64_t period_ns,
    int64_t compute_budget_ns,
    int64_t deadline_tolerance_ns,
    const int32_t* cpu_affinity,
    int32_t num_cpus,
    int32_t realtime_priority,
    BxiRtSyncCallbackFn sync_cb,
    BxiRtMessageCallbackFn warn_cb,
    BxiRtMessageCallbackFn fatal_cb) {
  if (period_ns <= 0 || compute_budget_ns < 0 || compute_budget_ns >= period_ns ||
      deadline_tolerance_ns < 0) {
    return nullptr;
  }
  try {
    bxi_elf3_fast_io::RtSchedulerConfig scfg;
    scfg.period_ns = period_ns;
    scfg.compute_budget_ns = compute_budget_ns;
    scfg.deadline_tolerance_ns = deadline_tolerance_ns;
    if (cpu_affinity != nullptr && num_cpus > 0) {
      scfg.cpu_affinity.assign(cpu_affinity, cpu_affinity + num_cpus);
    }
    scfg.realtime_priority = realtime_priority;

    bxi_elf3_fast_io::FastIoState* fio_state =
        bxi_elf3_fast_io::GetFastIoInternalState(fast_io);

    bxi_elf3_fast_io::DirectPublishCallback pub_fn = nullptr;
    if (fast_io != nullptr) {
      pub_fn = [fast_io](
                   const float* pos,
                   const float* vel,
                   const float* torque,
                   const float* kp,
                   const float* kd,
                   int32_t dof) {
        if (!bxi_elf3_fast_io::FastIoDirectPublishRaw(
                fast_io, pos, vel, torque, kp, kd, dof)) {
          throw std::runtime_error("电机指令发布失败");
        }
      };
    }

    bxi_elf3_fast_io::ControlPlaneSyncCallback s_fn = nullptr;
    if (sync_cb != nullptr) {
      s_fn = [sync_cb](
                 int32_t reason,
                 double dt_sec,
                 float* out_pos,
                 float* out_vel,
                 float* out_torque,
                 float* out_kp,
                 float* out_kd,
                 int32_t dof,
                 int32_t* out_state_id,
                 int64_t* out_next_period_ns) -> int32_t {
        return sync_cb(
            reason,
            dt_sec,
            out_pos,
            out_vel,
            out_torque,
            out_kp,
            out_kd,
            dof,
            out_state_id,
            out_next_period_ns);
      };
    }

    bxi_elf3_fast_io::RtScheduler::ScheduleWarningCallback w_fn = nullptr;
    if (warn_cb != nullptr) {
      w_fn = [warn_cb](const bxi_elf3_fast_io::RtThreadScheduleResult& res) {
        warn_cb(res.warning_message.c_str());
      };
    }

    bxi_elf3_fast_io::RtScheduler::FatalCallback f_fn = nullptr;
    if (fatal_cb != nullptr) {
      f_fn = [fatal_cb](const std::string& msg) { fatal_cb(msg.c_str()); };
    }

    auto eng = std::make_unique<bxi_elf3_fast_io::RtControlEngine>(
        std::move(scfg),
        fio_state,
        std::move(pub_fn),
        std::move(s_fn),
        std::move(w_fn),
        std::move(f_fn));
    return new BxiRtEngineHandle{std::move(eng)};
  } catch (...) {
    return nullptr;
  }
}

void bxi_rt_engine_destroy(BxiRtEngineHandle* eng) {
  delete eng;
}

int32_t bxi_rt_engine_configure_robot(
    BxiRtEngineHandle* eng,
    int32_t robot_dof,
    int32_t imu_required,
    double imu_timeout_sec,
    float imu_prot_kp,
    float imu_prot_kd,
    int32_t imu_prot_state_id,
    int32_t zero_torque_state_id,
    int32_t override_allow_in_zero_torque) {
  if (eng == nullptr || !eng->engine) return 0;
  return eng->engine->configure_robot(
             robot_dof,
             imu_required != 0,
             imu_timeout_sec,
             imu_prot_kp,
             imu_prot_kd,
             imu_prot_state_id,
             zero_torque_state_id,
             override_allow_in_zero_torque != 0)
             ? 1
             : 0;
}

int32_t bxi_rt_engine_attach_policy(
    BxiRtEngineHandle* eng,
    BxiRtPolicyHandle* pol) {
  if (eng == nullptr || !eng->engine || pol == nullptr || !pol->kernel) {
    return -1;
  }
  return eng->engine->register_policy(pol->kernel);
}

int32_t bxi_rt_engine_register_state(
    BxiRtEngineHandle* eng,
    const BxiRtStateCSpec* c) {
  if (eng == nullptr || !eng->engine || c == nullptr) {
    return -1;
  }
  try {
    bxi_elf3_fast_io::NativeStateSpec s;
    s.state_id = c->state_id;
    s.kind = static_cast<bxi_elf3_fast_io::NativeStateKind>(c->kind);
    s.desired_period_ns = c->desired_period_ns > 0 ? c->desired_period_ns : 20000000LL;
    s.primary_policy_id = c->primary_policy_id;
    s.secondary_policy_id = c->secondary_policy_id;

    std::vector<int32_t> gather_idx;
    if (c->gather_indices != nullptr && c->policy_dof > 0) {
      gather_idx.assign(c->gather_indices, c->gather_indices + c->policy_dof);
    }
    s.mapper.configure_gather(
        static_cast<size_t>(std::max(0, c->robot_dof)), gather_idx);

    std::vector<int32_t> sel_src, sel_dst, miss_idx;
    std::vector<float> miss_p, miss_kp, miss_kd;
    if (c->num_selected > 0 && c->selected_source_indices != nullptr &&
        c->selected_robot_indices != nullptr) {
      sel_src.assign(
          c->selected_source_indices, c->selected_source_indices + c->num_selected);
      sel_dst.assign(
          c->selected_robot_indices, c->selected_robot_indices + c->num_selected);
    }
    if (c->num_missing > 0 && c->missing_robot_indices != nullptr &&
        c->missing_pos != nullptr && c->missing_kp != nullptr &&
        c->missing_kd != nullptr) {
      miss_idx.assign(
          c->missing_robot_indices, c->missing_robot_indices + c->num_missing);
      miss_p.assign(c->missing_pos, c->missing_pos + c->num_missing);
      miss_kp.assign(c->missing_kp, c->missing_kp + c->num_missing);
      miss_kd.assign(c->missing_kd, c->missing_kd + c->num_missing);
    }
    s.mapper.configure_scatter(
        static_cast<size_t>(std::max(0, c->scatter_source_dof)),
        static_cast<size_t>(std::max(0, c->robot_dof)),
        sel_src,
        sel_dst,
        miss_idx,
        miss_p,
        miss_kp,
        miss_kd);

    s.speed_profile.enabled = (c->has_speed_profile != 0);
    if (s.speed_profile.enabled) {
      s.speed_profile.vx_scale = c->speed_profile[0];
      s.speed_profile.vx_min = c->speed_profile[1];
      s.speed_profile.vx_max = c->speed_profile[2];
      s.speed_profile.vy_scale = c->speed_profile[3];
      s.speed_profile.vy_min = c->speed_profile[4];
      s.speed_profile.vy_max = c->speed_profile[5];
      s.speed_profile.yaw_scale = c->speed_profile[6];
      s.speed_profile.yaw_min = c->speed_profile[7];
      s.speed_profile.yaw_max = c->speed_profile[8];
    }
    s.use_xy_ema = (c->use_xy_ema != 0);
    s.xy_ema_prev_weight = c->xy_ema_prev_weight;
    s.check_orientation_safety = (c->check_orientation_safety != 0);
    s.has_replay_finish = (c->has_replay_finish != 0);
    s.check_finish_before_step = (c->check_finish_before_step != 0);
    s.end_frame_trim = c->end_frame_trim;
    s.playing = (c->playing != 0);

    if (c->scatter_source_dof > 0 && c->fixed_pos != nullptr &&
        c->fixed_kp != nullptr && c->fixed_kd != nullptr) {
      s.fixed_pos.assign(c->fixed_pos, c->fixed_pos + c->scatter_source_dof);
      s.fixed_kp.assign(c->fixed_kp, c->fixed_kp + c->scatter_source_dof);
      s.fixed_kd.assign(c->fixed_kd, c->fixed_kd + c->scatter_source_dof);
    }
    s.protection_kp = c->protection_kp;
    s.protection_kd = c->protection_kd;

    if (c->clip_frames > 0 && c->clip_dof > 0 &&
        c->clip_policy_indices != nullptr && c->clip_positions != nullptr) {
      s.clip_frames = c->clip_frames;
      s.clip_dof = c->clip_dof;
      s.clip_fps = c->clip_fps;
      s.clip_policy_indices.assign(
          c->clip_policy_indices, c->clip_policy_indices + c->clip_dof);
      const size_t total = static_cast<size_t>(c->clip_frames) *
                           static_cast<size_t>(c->clip_dof);
      s.clip_positions.assign(c->clip_positions, c->clip_positions + total);
    }

    for (int k = 0; k < 3; ++k) {
      s.hello_wave_robot_indices[static_cast<size_t>(k)] = c->hello_wave_robot_indices[k];
      s.hello_wave_kp[static_cast<size_t>(k)] = c->hello_wave_kp[k];
      s.hello_wave_kd[static_cast<size_t>(k)] = c->hello_wave_kd[k];
    }
    for (int k = 0; k < 2; ++k) {
      s.hello_head_robot_indices[static_cast<size_t>(k)] = c->hello_head_robot_indices[k];
    }
    s.hello_head_kp = c->hello_head_kp;
    s.hello_head_kd = c->hello_head_kd;

    return eng->engine->register_or_update_state(s);
  } catch (...) {
    return -1;
  }
}

void bxi_rt_engine_set_state_playing(
    BxiRtEngineHandle* eng,
    int32_t state_slot,
    int32_t playing) {
  if (eng != nullptr && eng->engine) {
    eng->engine->set_state_playing(state_slot, playing != 0);
  }
}

void bxi_rt_engine_set_state_after_rule(
    BxiRtEngineHandle* eng,
    int32_t state_slot,
    double after_sec) {
  if (eng != nullptr && eng->engine) {
    eng->engine->set_state_after_rule(state_slot, after_sec);
  }
}

void bxi_rt_engine_update_nav_cmd(
    BxiRtEngineHandle* eng,
    int32_t enabled,
    float vx,
    float vy,
    float vyaw) {
  if (eng != nullptr && eng->engine) {
    eng->engine->update_navigation_cmd(enabled != 0, vx, vy, vyaw);
  }
}

void bxi_rt_engine_commit_plan(
    BxiRtEngineHandle* eng,
    uint64_t generation,
    int32_t startup_complete,
    int32_t active_state_slot,
    int32_t in_transition,
    int32_t from_state_slot,
    int32_t to_state_slot,
    const BxiRtTransitionStepCSpec* steps,
    int32_t num_steps) {
  if (eng == nullptr || !eng->engine) return;
  bxi_elf3_fast_io::NativeActivePlan plan;
  plan.generation = generation;
  plan.startup_complete = (startup_complete != 0);
  plan.active_state_slot = active_state_slot;
  plan.in_transition = (in_transition != 0);
  plan.from_state_slot = from_state_slot;
  plan.to_state_slot = to_state_slot;
  if (steps != nullptr && num_steps > 0) {
    plan.transition_steps.resize(static_cast<size_t>(num_steps));
    for (int32_t i = 0; i < num_steps; ++i) {
      auto& dst = plan.transition_steps[static_cast<size_t>(i)];
      const auto& src = steps[i];
      dst.type = static_cast<bxi_elf3_fast_io::NativeTransitionStepType>(src.type);
      dst.curve = static_cast<bxi_elf3_fast_io::NativeBlendCurve>(src.curve);
      dst.kp_from = static_cast<bxi_elf3_fast_io::NativeGainStart>(src.kp_from);
      dst.kd_from = static_cast<bxi_elf3_fast_io::NativeGainStart>(src.kd_from);
      dst.duration_sec = src.duration_sec;
      dst.sample_from = (src.sample_from != 0);
      dst.sample_to = (src.sample_to != 0);
      dst.advance_from = (src.advance_from != 0);
      dst.advance_to = (src.advance_to != 0);
    }
  }
  eng->engine->commit_plan(plan);
}

void bxi_rt_engine_sync_last_frame(
    BxiRtEngineHandle* eng,
    const float* pos,
    const float* vel,
    const float* torque,
    const float* kp,
    const float* kd,
    int32_t dof) {
  if (eng != nullptr && eng->engine) {
    eng->engine->sync_last_motor_frame(pos, vel, torque, kp, kd, dof);
  }
}

double bxi_rt_engine_read_last_frame(
    const BxiRtEngineHandle* eng, float* pos, float* vel, float* torque,
    float* kp, float* kd, int32_t dof) {
  if (!eng || !eng->engine) return -1.0;
  return eng->engine->read_last_frame(pos, vel, torque, kp, kd, dof);
}

void bxi_rt_engine_request_sync(BxiRtEngineHandle* eng) {
  if (eng && eng->engine) eng->engine->request_sync();
}

void bxi_rt_engine_clear_imu_protection(BxiRtEngineHandle* eng) {
  if (eng && eng->engine) eng->engine->clear_imu_protection();
}

int32_t bxi_rt_engine_start(BxiRtEngineHandle* eng) {
  if (eng == nullptr || !eng->engine) return 0;
  return eng->engine->start() ? 1 : 0;
}

void bxi_rt_engine_request_stop(BxiRtEngineHandle* eng) {
  if (eng != nullptr && eng->engine) {
    eng->engine->request_stop();
  }
}

int32_t bxi_rt_engine_stop(BxiRtEngineHandle* eng, double timeout_sec) {
  if (eng == nullptr || !eng->engine) return 1;
  return eng->engine->stop(timeout_sec) ? 1 : 0;
}

int64_t bxi_rt_engine_maintenance_wait_ns(
    const BxiRtEngineHandle* eng,
    int64_t minimum_ns) {
  if (eng == nullptr || !eng->engine) return 0;
  return eng->engine->scheduler().maintenance_wait_ns(minimum_ns);
}

void bxi_rt_engine_get_timing(
    BxiRtEngineHandle* eng,
    BxiRtTimingCSnapshot* out_snap,
    int32_t reset_window) {
  if (eng == nullptr || !eng->engine || out_snap == nullptr) return;
  bxi_elf3_fast_io::RtTimingSnapshot snap{};
  eng->engine->scheduler().get_timing_snapshot(&snap, reset_window != 0);
  CopyTimingToC(snap, out_snap);
}

void bxi_rt_engine_get_status(
    const BxiRtEngineHandle* eng,
    BxiRtTimingCSnapshot* out_snap) {
  if (eng == nullptr || !eng->engine || out_snap == nullptr) return;
  bxi_elf3_fast_io::RtTimingSnapshot snap{};
  eng->engine->scheduler().get_status_snapshot(&snap);
  CopyTimingToC(snap, out_snap);
}

int32_t bxi_rt_engine_pop_miss(
    BxiRtEngineHandle* eng,
    BxiRtDeadlineMissCEvent* out_miss) {
  if (eng == nullptr || !eng->engine || out_miss == nullptr) return 0;
  bxi_elf3_fast_io::RtDeadlineMissEvent ev{};
  if (!eng->engine->scheduler().pop_completion_miss(&ev)) {
    return 0;
  }
  out_miss->state_id = ev.state_id;
  out_miss->reserved0 = 0;
  out_miss->period_ms = ev.period_ms;
  out_miss->wake_late_ms = ev.wake_late_ms;
  out_miss->cycle_ms = ev.cycle_ms;
  out_miss->finish_late_ms = ev.finish_late_ms;
  out_miss->count = ev.count;
  return 1;
}

void bxi_rt_engine_get_telemetry(
    const BxiRtEngineHandle* eng,
    BxiRtEngineCTelemetry* out_tel) {
  if (eng == nullptr || !eng->engine || out_tel == nullptr) return;
  bxi_elf3_fast_io::RtEngineTelemetry tel{};
  eng->engine->get_telemetry(&tel);
  std::memset(out_tel, 0, sizeof(*out_tel));
  out_tel->loop_count = tel.loop_count;
  out_tel->native_zero_gil_cycles = tel.native_zero_gil_cycles;
  out_tel->python_fallback_cycles = tel.python_fallback_cycles;
  out_tel->active_state_id = tel.active_state_id;
  out_tel->in_transition = tel.in_transition ? 1 : 0;
  out_tel->imu_protection_latched = tel.imu_protection_latched ? 1 : 0;
  out_tel->state_elapsed_sec = tel.state_elapsed_sec;
  out_tel->transition_elapsed_sec = static_cast<float>(tel.transition_elapsed_sec);
  out_tel->current_cmd_vel[0] = tel.current_cmd_vel[0];
  out_tel->current_cmd_vel[1] = tel.current_cmd_vel[1];
  out_tel->current_cmd_vel[2] = tel.current_cmd_vel[2];
}

/* --------------- Extension: Zero-GIL SONIC Teleop Policy API -------------- */

namespace {

void CopySonicRefFromC(
    const BxiRtSonicReferenceC& src,
    bxi_elf3_fast_io::SonicReferenceFrame* dst) noexcept {
  std::memcpy(dst->term1_local, src.term1_local, sizeof(dst->term1_local));
  std::memcpy(dst->root_quat, src.root_quat, sizeof(dst->root_quat));
  std::memcpy(dst->wrist, src.wrist, sizeof(dst->wrist));
  dst->head_joint_pos[0] = src.head_joint_pos[0];
  dst->head_joint_pos[1] = src.head_joint_pos[1];
  std::memcpy(dst->anchor_quat, src.anchor_quat, sizeof(dst->anchor_quat));
  dst->has_anchor_quat = src.has_anchor_quat;
  dst->frame_index = src.frame_index;
  dst->received_mono_ns = src.received_mono_ns;
  dst->valid = src.valid;
}

void CopyPxreaSampleToC(
    const bxi_elf3_fast_io::PxreaPicoSample& src,
    BxiPxreaPicoCSample* dst) noexcept {
  std::memset(dst, 0, sizeof(*dst));
  dst->device_timestamp_ns = src.device_timestamp_ns;
  dst->received_mono_ns = src.received_mono_ns;
  dst->sequence = src.sequence;
  dst->body_available = src.body_available;
  dst->controller_available = src.controller_available;
  dst->head_available = src.head_available;
  std::memcpy(dst->head_pose, src.head_pose, sizeof(dst->head_pose));
  std::memcpy(dst->body_poses, src.body_poses, sizeof(dst->body_poses));
  auto copy_ctrl = [](const bxi_elf3_fast_io::PxreaControllerState& c,
                      BxiPxreaControllerCState* out) {
    std::memcpy(out->pose, c.pose, sizeof(out->pose));
    out->trigger = c.trigger;
    out->grip = c.grip;
    out->axis_x = c.axis_x;
    out->axis_y = c.axis_y;
    out->primary_button = c.primary_button;
    out->secondary_button = c.secondary_button;
    out->menu_button = c.menu_button;
    out->axis_click = c.axis_click;
  };
  copy_ctrl(src.left_ctrl, &dst->left_ctrl);
  copy_ctrl(src.right_ctrl, &dst->right_ctrl);
}

}  // namespace

BxiRtPolicyHandle* bxi_rt_policy_create_sonic(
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
    size_t err_buf_size) {
  if (default_pos == nullptr || kp == nullptr || kd == nullptr ||
      action_scale == nullptr || idle_frame == nullptr) {
    WriteErrorBuffer("invalid SONIC policy arguments", err_buf, err_buf_size);
    return nullptr;
  }
  try {
    std::string err;
    auto sess = OpenBackendByType(
        backend_type, model_path, lib_path, intra_op_threads, rknn_core_mask, &err);
    if (!sess) {
      WriteErrorBuffer(err, err_buf, err_buf_size);
      return nullptr;
    }
    bxi_elf3_fast_io::SonicKernelConfig scfg;
    if (cfg != nullptr) {
      scfg.require_live_reference = (cfg->require_live_reference != 0);
      scfg.yaw_bias_rad = cfg->yaw_bias_rad;
      scfg.live_reference_timeout_s = cfg->live_reference_timeout_s;
      scfg.source_blend_seconds = cfg->source_blend_seconds;
      scfg.action_clip = cfg->action_clip > 0.0f ? cfg->action_clip : 20.0f;
    }
    bxi_elf3_fast_io::SonicReferenceFrame idle{};
    CopySonicRefFromC(*idle_frame, &idle);

    const size_t dof = bxi_elf3_fast_io::kSonicDof;
    auto kernel = std::make_shared<bxi_elf3_fast_io::SonicPolicyKernel>();
    if (!kernel->init(
            std::move(sess),
            scfg,
            std::vector<float>(default_pos, default_pos + dof),
            std::vector<float>(kp, kp + dof),
            std::vector<float>(kd, kd + dof),
            std::vector<float>(action_scale, action_scale + dof),
            idle,
            &err)) {
      WriteErrorBuffer(err, err_buf, err_buf_size);
      return nullptr;
    }
    return new BxiRtPolicyHandle{std::move(kernel)};
  } catch (const std::exception& exc) {
    WriteErrorBuffer(exc.what(), err_buf, err_buf_size);
    return nullptr;
  } catch (...) {
    WriteErrorBuffer("unknown C++ exception in create_sonic", err_buf, err_buf_size);
    return nullptr;
  }
}

int32_t bxi_rt_policy_sonic_push_reference(
    BxiRtPolicyHandle* pol,
    const BxiRtSonicReferenceC* frame) {
  if (pol == nullptr || !pol->kernel || frame == nullptr) return 0;
  auto* sonic = dynamic_cast<bxi_elf3_fast_io::SonicPolicyKernel*>(pol->kernel.get());
  if (sonic == nullptr) return 0;
  bxi_elf3_fast_io::SonicReferenceFrame ref{};
  CopySonicRefFromC(*frame, &ref);
  sonic->push_live_reference(ref);
  return 1;
}

int32_t bxi_rt_policy_sonic_reset_yaw(BxiRtPolicyHandle* pol) {
  if (pol == nullptr || !pol->kernel) return 0;
  auto* sonic = dynamic_cast<bxi_elf3_fast_io::SonicPolicyKernel*>(pol->kernel.get());
  if (sonic == nullptr) return 0;
  sonic->request_yaw_reset();
  return 1;
}

int32_t bxi_rt_policy_sonic_get_telemetry(
    const BxiRtPolicyHandle* pol,
    BxiRtSonicTelemetryC* out_tel) {
  if (pol == nullptr || !pol->kernel || out_tel == nullptr) return 0;
  const auto* sonic =
      dynamic_cast<const bxi_elf3_fast_io::SonicPolicyKernel*>(pol->kernel.get());
  if (sonic == nullptr) return 0;
  bxi_elf3_fast_io::SonicTelemetry tel{};
  sonic->get_telemetry(&tel);
  std::memset(out_tel, 0, sizeof(*out_tel));
  out_tel->inference_sequence = tel.inference_sequence;
  out_tel->active_frame_index = tel.active_frame_index;
  out_tel->source = static_cast<uint8_t>(tel.source);
  out_tel->motion_token_valid = tel.motion_token_valid ? 1 : 0;
  out_tel->source_blend_active = tel.source_blend_active ? 1 : 0;
  out_tel->yaw_offset_rad = tel.yaw_offset_rad;
  out_tel->head_joint_target[0] = tel.head_joint_target[0];
  out_tel->head_joint_target[1] = tel.head_joint_target[1];
  std::memcpy(out_tel->motion_token, tel.motion_token, sizeof(out_tel->motion_token));
  return 1;
}

/* ------------ Extension: Event-Driven PICO PXREA Reader C API ------------- */

BxiPxreaReaderHandle* bxi_pxrea_reader_create(void) {
  try {
    return new BxiPxreaReaderHandle();
  } catch (...) {
    return nullptr;
  }
}

void bxi_pxrea_reader_destroy(BxiPxreaReaderHandle* reader) {
  delete reader;
}

int32_t bxi_pxrea_reader_open(
    BxiPxreaReaderHandle* reader,
    const char* sdk_library_path,
    char* err_buf,
    size_t err_buf_size) {
  if (reader == nullptr) {
    WriteErrorBuffer("null reader handle", err_buf, err_buf_size);
    return 0;
  }
  std::string err;
  const std::string path = sdk_library_path ? std::string(sdk_library_path) : std::string();
  if (!reader->reader.open(path, &err)) {
    WriteErrorBuffer(err, err_buf, err_buf_size);
    return 0;
  }
  return 1;
}

void bxi_pxrea_reader_close(BxiPxreaReaderHandle* reader) {
  if (reader != nullptr) {
    reader->reader.close();
  }
}

int32_t bxi_pxrea_reader_is_connected(const BxiPxreaReaderHandle* reader) {
  if (reader == nullptr) return 0;
  return reader->reader.is_connected() ? 1 : 0;
}

int32_t bxi_pxrea_reader_feed_json(
    BxiPxreaReaderHandle* reader,
    const char* json_str,
    int64_t received_mono_ns) {
  if (reader == nullptr || json_str == nullptr) return 0;
  return reader->reader.feed_state_json(json_str, received_mono_ns) ? 1 : 0;
}

int32_t bxi_pxrea_reader_read_latest(
    const BxiPxreaReaderHandle* reader,
    BxiPxreaPicoCSample* out_sample) {
  if (reader == nullptr || out_sample == nullptr) return 0;
  CopyPxreaSampleToC(reader->reader.read_latest(), out_sample);
  return 1;
}

int32_t bxi_pxrea_reader_wait_next(
    BxiPxreaReaderHandle* reader,
    uint64_t last_sequence,
    int32_t timeout_ms,
    BxiPxreaPicoCSample* out_sample) {
  if (reader == nullptr || out_sample == nullptr) return 0;
  bxi_elf3_fast_io::PxreaPicoSample sample{};
  if (!reader->reader.wait_for_next(last_sequence, timeout_ms, &sample)) {
    return 0;
  }
  CopyPxreaSampleToC(sample, out_sample);
  return 1;
}

int32_t bxi_pxrea_reader_send_control_json(
    BxiPxreaReaderHandle* reader,
    const char* dev_id,
    const char* json_str) {
  if (reader == nullptr) return 0;
  return reader->reader.send_control_json(dev_id, json_str) ? 1 : 0;
}

}  // extern "C"
