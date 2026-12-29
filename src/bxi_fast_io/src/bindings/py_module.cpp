#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "bxi_fast_io/fast_io/fast_io_bridge.hpp"
#include "bxi_fast_io/rt_engine/rt_control_engine.hpp"
#include "bxi_fast_io/rt_engine/rt_inference.hpp"
#include "bxi_fast_io/rt_engine/rt_policy_kernels.hpp"
#include "bxi_fast_io/rt_engine/rt_scheduler.hpp"

namespace py = pybind11;

namespace bxi_fast_io {
namespace {

constexpr int32_t kBackendOnnx = 1;
constexpr int32_t kBackendRknn = 2;

using F32In = py::array_t<float, py::array::c_style | py::array::forcecast>;
using F64In = py::array_t<double, py::array::c_style | py::array::forcecast>;
using I32In = py::array_t<int32_t, py::array::c_style | py::array::forcecast>;

template <typename T>
T* RequireWritable1D(py::array_t<T>& arr, size_t min_len, const char* name) {
  if (arr.ndim() != 1) {
    throw std::invalid_argument(std::string(name) + " must be a 1D array");
  }
  if (!(arr.flags() & py::array::c_style)) {
    throw std::invalid_argument(std::string(name) + " must be C-contiguous");
  }
  if (!arr.writeable()) {
    throw std::invalid_argument(std::string(name) + " must be writeable");
  }
  if (static_cast<size_t>(arr.shape(0)) < min_len) {
    throw std::invalid_argument(std::string(name) + " length is too small");
  }
  return arr.mutable_data();
}

template <typename T>
const T* RequireRead1D(
    const py::array_t<T, py::array::c_style | py::array::forcecast>& arr,
    size_t exact_len,
    const char* name) {
  if (arr.ndim() != 1 || static_cast<size_t>(arr.shape(0)) != exact_len) {
    throw std::invalid_argument(
        std::string(name) + " must be 1D with length " + std::to_string(exact_len));
  }
  return arr.data();
}

template <typename T>
std::vector<T> Copy1D(
    const py::array_t<T, py::array::c_style | py::array::forcecast>& arr,
    const char* name) {
  if (arr.size() == 0) {
    return {};
  }
  if (arr.ndim() != 1) {
    throw std::invalid_argument(std::string(name) + " must be a 1D array");
  }
  const auto n = static_cast<size_t>(arr.shape(0));
  return std::vector<T>(arr.data(), arr.data() + n);
}

py::array_t<float> MakeNonOwningF32View(float* ptr, int32_t len) {
  if (ptr == nullptr || len <= 0) {
    return py::array_t<float>(py::ssize_t{0});
  }
  const py::ssize_t n = static_cast<py::ssize_t>(len);
  py::capsule no_free(ptr, [](void*) {});
  return py::array_t<float>({n}, {static_cast<py::ssize_t>(sizeof(float))}, ptr, no_free);
}

std::unique_ptr<RtInferenceSession> OpenBackendByType(
    int32_t backend_type,
    const std::string& model_path,
    const std::string& lib_path,
    int32_t intra_op_threads,
    int32_t rknn_core_mask,
    std::string* out_err) {
  if (model_path.empty()) {
    if (out_err != nullptr) *out_err = "empty model_path";
    return nullptr;
  }
  if (backend_type == kBackendOnnx) {
    OnnxOpenOptions opts;
    opts.model_path = model_path;
    opts.library_path = lib_path;
    opts.intra_op_threads = intra_op_threads;
    return OpenOnnxSession(opts, out_err);
  }
  if (backend_type == kBackendRknn) {
    RknnOpenOptions opts;
    opts.model_path = model_path;
    opts.library_path = lib_path;
    opts.core_mask = rknn_core_mask;
    return OpenRknnSession(opts, out_err);
  }
  if (out_err != nullptr) {
    *out_err = "unsupported backend_type=" + std::to_string(backend_type);
  }
  return nullptr;
}

py::dict PercentilesToDict(const RtPercentilesMs& p) {
  py::dict d;
  d["p50"] = p.p50;
  d["p95"] = p.p95;
  d["p99"] = p.p99;
  d["max"] = p.max;
  return d;
}

py::dict MissToDict(const RtDeadlineMissEvent& m) {
  py::dict d;
  d["state_id"] = m.state_id;
  d["period_ms"] = m.period_ms;
  d["wake_late_ms"] = m.wake_late_ms;
  d["cycle_ms"] = m.cycle_ms;
  d["finish_late_ms"] = m.finish_late_ms;
  d["count"] = m.count;
  return d;
}

py::dict TimingToDict(const RtTimingSnapshot& s, bool status_only) {
  py::dict d;
  d["period_ms"] = s.period_ms;
  d["compute_budget_ms"] = s.compute_budget_ms;
  d["total_cycles"] = s.total_cycles;
  d["total_budget_overruns"] = s.total_budget_overruns;
  d["total_deadline_misses"] = s.total_deadline_misses;
  d["total_skipped_periods"] = s.total_skipped_periods;
  d["last_state_id"] = s.last_state_id;
  if (s.has_last_miss) {
    d["last_miss"] = MissToDict(s.last_miss);
  } else {
    d["last_miss"] = py::none();
  }
  if (!status_only) {
    d["cycles"] = s.window_cycles;
    d["budget_overruns"] = s.window_budget_overruns;
    d["deadline_misses"] = s.window_deadline_misses;
    d["skipped_periods"] = s.window_skipped_periods;
    d["wake_late_ms"] = PercentilesToDict(s.wake_late_ms);
    d["cycle_ms"] = PercentilesToDict(s.cycle_ms);
    d["frame_interval_ms"] = PercentilesToDict(s.frame_interval_ms);
    d["finish_late_ms"] = PercentilesToDict(s.finish_late_ms);
  }
  return d;
}

class PyPolicyKernel {
 public:
  PyPolicyKernel(
      std::shared_ptr<RtPolicyKernel> kernel,
      std::string backend_label,
      std::string fallback_reason = "")
      : kernel_(std::move(kernel)),
        backend_label_(std::move(backend_label)),
        fallback_reason_(std::move(fallback_reason)) {}

  const std::shared_ptr<RtPolicyKernel>& kernel() const noexcept { return kernel_; }
  const std::string& backend_label() const noexcept { return backend_label_; }
  const std::string& fallback_reason() const noexcept { return fallback_reason_; }
  size_t action_dof() const noexcept { return kernel_ ? kernel_->action_dof() : 0; }

  template <typename KernelT, typename InitFn>
  static std::shared_ptr<PyPolicyKernel> BuildWithFallback(
      int32_t backend_type,
      const std::string& model_path,
      const std::string& lib_path,
      int32_t intra_op_threads,
      int32_t rknn_core_mask,
      const std::string& fallback_onnx_path,
      const std::string& fallback_ort_lib_path,
      InitFn&& init_fn) {
    std::string err;
    std::string fallback_reason;
    int32_t actual_backend = backend_type;
    std::shared_ptr<KernelT> kernel;
    {
      py::gil_scoped_release release;
      auto try_build = [&](int32_t btype,
                           const std::string& mpath,
                           const std::string& lpath,
                           std::string* out_e) -> std::shared_ptr<KernelT> {
        auto sess = OpenBackendByType(
            btype, mpath, lpath, intra_op_threads, rknn_core_mask, out_e);
        if (!sess) {
          return nullptr;
        }
        auto k = std::make_shared<KernelT>();
        if (!init_fn(*k, std::move(sess), out_e)) {
          return nullptr;
        }
        return k;
      };

      kernel = try_build(backend_type, model_path, lib_path, &err);
      if (!kernel && backend_type == kBackendRknn && !fallback_onnx_path.empty()) {
        const std::string rknn_err = err;
        std::string onnx_err;
        kernel = try_build(
            kBackendOnnx, fallback_onnx_path, fallback_ort_lib_path, &onnx_err);
        if (kernel) {
          actual_backend = kBackendOnnx;
          fallback_reason = rknn_err;
        } else {
          err = "RKNN failed (" + rknn_err + "); ONNX fallback failed (" + onnx_err + ")";
        }
      }
      if (!kernel) {
        throw std::runtime_error(err);
      }
    }
    return std::make_shared<PyPolicyKernel>(
        std::move(kernel),
        actual_backend == kBackendRknn ? "rknn_c" : "onnx_c",
        std::move(fallback_reason));
  }

  static std::shared_ptr<PyPolicyKernel> create_normal(
      int32_t backend_type,
      const std::string& model_path,
      const std::string& lib_path,
      int32_t intra_op_threads,
      int32_t rknn_core_mask,
      const F32In& default_pos,
      const F32In& kp,
      const F32In& kd,
      const F32In& action_scale,
      const std::string& fallback_onnx_path = "",
      const std::string& fallback_ort_lib_path = "") {
    auto def_v = Copy1D(default_pos, "default_pos");
    auto kp_v = Copy1D(kp, "kp");
    auto kd_v = Copy1D(kd, "kd");
    auto sc_v = Copy1D(action_scale, "action_scale");
    if (def_v.empty() || kp_v.size() != def_v.size() ||
        kd_v.size() != def_v.size() || sc_v.size() != def_v.size()) {
      throw std::invalid_argument("normal policy arrays must be non-empty and same length");
    }

    return BuildWithFallback<NormalPolicyKernel>(
        backend_type,
        model_path,
        lib_path,
        intra_op_threads,
        rknn_core_mask,
        fallback_onnx_path,
        fallback_ort_lib_path,
        [&](NormalPolicyKernel& k,
            std::unique_ptr<RtInferenceSession> sess,
            std::string* out_e) {
          return k.init(std::move(sess), def_v, kp_v, kd_v, sc_v, out_e);
        });
  }

  static std::shared_ptr<PyPolicyKernel> create_amp(
      int32_t backend_type,
      const std::string& model_path,
      const std::string& lib_path,
      int32_t intra_op_threads,
      int32_t rknn_core_mask,
      const F32In& default_pos,
      const F32In& kp,
      const F32In& kd,
      const F32In& action_scale,
      const I32In& subset_indices,
      const std::string& fallback_onnx_path = "",
      const std::string& fallback_ort_lib_path = "") {
    auto def_v = Copy1D(default_pos, "default_pos");
    auto kp_v = Copy1D(kp, "kp");
    auto kd_v = Copy1D(kd, "kd");
    auto sc_v = Copy1D(action_scale, "action_scale");
    auto sub_v = Copy1D(subset_indices, "subset_indices");
    if (def_v.empty() || kp_v.size() != def_v.size() ||
        kd_v.size() != def_v.size() || sc_v.size() != def_v.size()) {
      throw std::invalid_argument("AMP policy arrays must be non-empty and same length");
    }

    return BuildWithFallback<AmpPolicyKernel>(
        backend_type,
        model_path,
        lib_path,
        intra_op_threads,
        rknn_core_mask,
        fallback_onnx_path,
        fallback_ort_lib_path,
        [&](AmpPolicyKernel& k,
            std::unique_ptr<RtInferenceSession> sess,
            std::string* out_e) {
          return k.init(std::move(sess), def_v, kp_v, kd_v, sc_v, sub_v, out_e);
        });
  }

  static std::shared_ptr<PyPolicyKernel> create_motion(
      int32_t backend_type,
      const std::string& model_path,
      const std::string& lib_path,
      int32_t intra_op_threads,
      int32_t rknn_core_mask,
      bool is_history_mode,
      bool include_gravity,
      bool reference_residual,
      bool fixed_pos,
      int32_t start_frame,
      const F32In& default_pos,
      const F32In& kp,
      const F32In& kd,
      const F32In& action_scale,
      const F32In& motion_quat_wxyz,
      const F32In& motion_joint_pos,
      const F32In& motion_joint_vel,
      const std::vector<int32_t>& window_offsets,
      const std::vector<uint8_t>& feature_kinds,
      const std::vector<int32_t>& feature_history_lengths,
      const std::string& fallback_onnx_path = "",
      const std::string& fallback_ort_lib_path = "") {
    auto def_v = Copy1D(default_pos, "default_pos");
    auto kp_v = Copy1D(kp, "kp");
    auto kd_v = Copy1D(kd, "kd");
    auto sc_v = Copy1D(action_scale, "action_scale");
    const size_t dof = def_v.size();
    if (dof == 0 || kp_v.size() != dof || kd_v.size() != dof || sc_v.size() != dof) {
      throw std::invalid_argument("motion policy arrays must be non-empty and same length");
    }
    if (motion_joint_pos.ndim() != 2 || motion_joint_vel.ndim() != 2 ||
        motion_quat_wxyz.ndim() != 2) {
      throw std::invalid_argument(
          "motion_quat_wxyz [T,4], motion_joint_pos [T,dof], motion_joint_vel [T,dof] must be 2D");
    }
    const auto num_frames = static_cast<int32_t>(motion_joint_pos.shape(0));
    if (num_frames <= 0 || static_cast<size_t>(motion_joint_pos.shape(1)) != dof ||
        motion_joint_vel.shape(0) != num_frames ||
        static_cast<size_t>(motion_joint_vel.shape(1)) != dof ||
        motion_quat_wxyz.shape(0) != num_frames || motion_quat_wxyz.shape(1) != 4) {
      throw std::invalid_argument("motion trajectory array shapes mismatch");
    }
    if (feature_kinds.size() != feature_history_lengths.size()) {
      throw std::invalid_argument(
          "feature_kinds and feature_history_lengths must have equal length");
    }

    MotionKernelConfig cfg;
    cfg.is_history_mode = is_history_mode;
    cfg.include_gravity = include_gravity;
    cfg.reference_residual = reference_residual;
    cfg.fixed_pos = fixed_pos;
    cfg.start_frame = start_frame;
    cfg.num_frames = num_frames;
    cfg.dof = static_cast<int32_t>(dof);
    cfg.command_window_offsets = window_offsets;
    cfg.features.resize(feature_kinds.size());
    for (size_t i = 0; i < feature_kinds.size(); ++i) {
      cfg.features[i].kind = static_cast<MotionFeatureKind>(feature_kinds[i]);
      cfg.features[i].history_length = feature_history_lengths[i];
    }

    const float* mq_ptr = motion_quat_wxyz.data();
    const float* mp_ptr = motion_joint_pos.data();
    const float* mv_ptr = motion_joint_vel.data();

    return BuildWithFallback<MotionPolicyKernel>(
        backend_type,
        model_path,
        lib_path,
        intra_op_threads,
        rknn_core_mask,
        fallback_onnx_path,
        fallback_ort_lib_path,
        [&](MotionPolicyKernel& k,
            std::unique_ptr<RtInferenceSession> sess,
            std::string* out_e) {
          return k.init(
              std::move(sess), cfg, def_v, kp_v, kd_v, sc_v, mq_ptr, mp_ptr, mv_ptr, out_e);
        });
  }

  void reset(
      const F32In& joint_pos,
      const F32In& joint_vel,
      const F64In& quat_wxyz,
      const F64In& omega,
      const py::object& cmd_vel_obj) {
    if (!kernel_) return;
    const size_t dof = kernel_->action_dof();
    const double* q_ptr = RequireRead1D(quat_wxyz, 4, "quat_wxyz");
    const double* w_ptr = RequireRead1D(omega, 3, "omega");

    RtObservationInput obs{};
    obs.joint_pos = RequireRead1D(joint_pos, dof, "joint_pos");
    obs.joint_vel = RequireRead1D(joint_vel, dof, "joint_vel");
    std::memcpy(obs.quat_wxyz, q_ptr, 4 * sizeof(double));
    std::memcpy(obs.omega, w_ptr, 3 * sizeof(double));

    if (!cmd_vel_obj.is_none()) {
      auto cmd = cmd_vel_obj.cast<F32In>();
      const float* c_ptr = RequireRead1D(cmd, 3, "cmd_vel");
      std::memcpy(obs.command, c_ptr, 3 * sizeof(float));
    }
    kernel_->reset(obs);
  }

  void configure_range(int32_t start_frame, int32_t end_frame) {
    if (kernel_) {
      kernel_->configure_range(start_frame, end_frame);
    }
  }

  bool finished(int32_t trim) const {
    return kernel_ ? kernel_->finished(trim) : false;
  }

  void step_into(
      const F32In& joint_pos,
      const F32In& joint_vel,
      const F64In& quat_wxyz,
      const F64In& omega,
      const py::object& cmd_vel_obj,
      const py::object& base_lin_vel_obj,
      double dt,
      bool advance,
      bool advance_motion,
      py::array_t<float>& out_target_pos,
      const py::object& out_est_vel_obj) {
    if (!kernel_) {
      throw std::runtime_error("PolicyKernel is null");
    }
    const size_t dof = kernel_->action_dof();
    const double* q_ptr = RequireRead1D(quat_wxyz, 4, "quat_wxyz");
    const double* w_ptr = RequireRead1D(omega, 3, "omega");

    RtObservationInput obs{};
    obs.joint_pos = RequireRead1D(joint_pos, dof, "joint_pos");
    obs.joint_vel = RequireRead1D(joint_vel, dof, "joint_vel");
    std::memcpy(obs.quat_wxyz, q_ptr, 4 * sizeof(double));
    std::memcpy(obs.omega, w_ptr, 3 * sizeof(double));

    F32In cmd_keep;
    if (!cmd_vel_obj.is_none()) {
      cmd_keep = cmd_vel_obj.cast<F32In>();
      const float* c_ptr = RequireRead1D(cmd_keep, 3, "cmd_vel");
      std::memcpy(obs.command, c_ptr, 3 * sizeof(float));
    }
    F32In lin_keep;
    if (!base_lin_vel_obj.is_none()) {
      lin_keep = base_lin_vel_obj.cast<F32In>();
      obs.base_lin_vel = RequireRead1D(lin_keep, 3, "base_lin_vel");
    }

    float* dst_target = RequireWritable1D(out_target_pos, dof, "out_target_pos");
    float* dst_est = nullptr;
    py::array_t<float> est_keep;
    if (!out_est_vel_obj.is_none()) {
      est_keep = out_est_vel_obj.cast<py::array_t<float>>();
      dst_est = RequireWritable1D(est_keep, 3, "out_est_vel");
    }

    std::string err;
    bool ok = false;
    {
      py::gil_scoped_release release;
      ok = kernel_->step(obs, dt, advance, advance_motion, &err);
    }
    if (!ok) {
      throw std::runtime_error("native C++ policy step failed: " + err);
    }
    std::memcpy(dst_target, kernel_->target_pos(), dof * sizeof(float));
    if (dst_est != nullptr) {
      std::memcpy(dst_est, kernel_->estimated_vel(), 3 * sizeof(float));
    }
  }

  py::array_t<float> step(
      const F32In& joint_pos,
      const F32In& joint_vel,
      const F64In& quat_wxyz,
      const F64In& omega,
      const py::object& cmd_vel_obj,
      const py::object& base_lin_vel_obj,
      double dt,
      bool advance,
      bool advance_motion) {
    if (!kernel_) {
      throw std::runtime_error("PolicyKernel is null");
    }
    py::array_t<float> out(static_cast<py::ssize_t>(kernel_->action_dof()));
    step_into(
        joint_pos,
        joint_vel,
        quat_wxyz,
        omega,
        cmd_vel_obj,
        base_lin_vel_obj,
        dt,
        advance,
        advance_motion,
        out,
        py::none());
    return out;
  }

 private:
  std::shared_ptr<RtPolicyKernel> kernel_;
  std::string backend_label_;
  std::string fallback_reason_;
};

class PyRtControlEngine {
 public:
  PyRtControlEngine(
      std::shared_ptr<FastIoBridge> fast_io,
      int64_t period_ns,
      int64_t compute_budget_ns,
      int64_t deadline_tolerance_ns,
      const std::vector<int>& cpu_affinity,
      int32_t realtime_priority,
      py::object sync_cb,
      py::object warn_cb,
      py::object fatal_cb)
      : fast_io_(std::move(fast_io)),
        sync_cb_(std::move(sync_cb)),
        warn_cb_(std::move(warn_cb)),
        fatal_cb_(std::move(fatal_cb)) {
    if (period_ns <= 0 || compute_budget_ns < 0 || compute_budget_ns >= period_ns ||
        deadline_tolerance_ns < 0) {
      throw std::invalid_argument("invalid RtControlEngine scheduler timing parameters");
    }

    RtSchedulerConfig scfg;
    scfg.period_ns = period_ns;
    scfg.compute_budget_ns = compute_budget_ns;
    scfg.deadline_tolerance_ns = deadline_tolerance_ns;
    scfg.cpu_affinity = cpu_affinity;
    scfg.realtime_priority = realtime_priority;

    FastIoState* fio_state = fast_io_ ? fast_io_->state() : nullptr;

    DirectPublishCallback pub_fn = nullptr;
    if (fast_io_) {
      auto fio_ref = fast_io_;
      pub_fn = [fio_ref](
                   const float* pos,
                   const float* vel,
                   const float* torque,
                   const float* kp,
                   const float* kd,
                   int32_t dof) {
        if (!fio_ref->publish_cmd(pos, vel, torque, kp, kd, dof, -1, 0)) {
          throw std::runtime_error("电机指令发布失败");
        }
      };
    }

    ControlPlaneSyncCallback s_fn = nullptr;
    if (!sync_cb_.is_none()) {
      s_fn = [this](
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
        if (!Py_IsInitialized()) {
          return -1;
        }
        py::gil_scoped_acquire gil;
        try {
          auto pos_v = MakeNonOwningF32View(out_pos, dof);
          auto vel_v = MakeNonOwningF32View(out_vel, dof);
          auto trq_v = MakeNonOwningF32View(out_torque, dof);
          auto kp_v = MakeNonOwningF32View(out_kp, dof);
          auto kd_v = MakeNonOwningF32View(out_kd, dof);
          py::object res =
              sync_cb_(reason, dt_sec, pos_v, vel_v, trq_v, kp_v, kd_v);
          auto tup = res.cast<std::tuple<int32_t, int32_t, int64_t>>();
          if (out_state_id != nullptr) *out_state_id = std::get<1>(tup);
          if (out_next_period_ns != nullptr) *out_next_period_ns = std::get<2>(tup);
          return std::get<0>(tup);
        } catch (py::error_already_set& e) {
          std::string msg = e.what();
          e.restore();
          PyErr_Clear();
          throw std::runtime_error(msg);
        }
      };
    }

    RtScheduler::ScheduleWarningCallback w_fn = nullptr;
    if (!warn_cb_.is_none()) {
      w_fn = [this](const RtThreadScheduleResult& res) {
        if (!Py_IsInitialized()) return;
        py::gil_scoped_acquire gil;
        try {
          warn_cb_(res.warning_message);
        } catch (py::error_already_set& e) {
          e.restore();
          PyErr_Clear();
        }
      };
    }

    RtScheduler::FatalCallback f_fn = nullptr;
    if (!fatal_cb_.is_none()) {
      f_fn = [this](const std::string& msg) {
        if (!Py_IsInitialized()) return;
        py::gil_scoped_acquire gil;
        try {
          fatal_cb_(msg);
        } catch (py::error_already_set& e) {
          e.restore();
          PyErr_Clear();
        }
      };
    }

    engine_ = std::make_unique<RtControlEngine>(
        std::move(scfg),
        fio_state,
        std::move(pub_fn),
        std::move(s_fn),
        std::move(w_fn),
        std::move(f_fn));
  }

  ~PyRtControlEngine() { close(); }

  void close() {
    if (engine_) {
      {
        py::gil_scoped_release release;
        (void)engine_->stop(3.0);
      }
      engine_.reset();
    }
    if (Py_IsInitialized()) {
      sync_cb_ = py::none();
      warn_cb_ = py::none();
      fatal_cb_ = py::none();
    }
    fast_io_.reset();
  }

  bool is_running() const noexcept {
    return engine_ && engine_->scheduler().is_running();
  }

  bool configure_robot(
      int32_t robot_dof,
      bool imu_required,
      double imu_timeout_sec,
      float imu_prot_kp,
      float imu_prot_kd,
      int32_t imu_prot_state_id,
      int32_t zero_torque_state_id,
      bool override_allow_in_zero_torque) {
    if (!engine_) return false;
    return engine_->configure_robot(
        robot_dof,
        imu_required,
        imu_timeout_sec,
        imu_prot_kp,
        imu_prot_kd,
        imu_prot_state_id,
        zero_torque_state_id,
        override_allow_in_zero_torque);
  }

  int32_t attach_policy(const std::shared_ptr<PyPolicyKernel>& pol) {
    if (!engine_ || !pol || !pol->kernel()) return -1;
    return engine_->register_policy(pol->kernel());
  }

  int32_t register_state(const NativeStateSpec& spec) {
    if (!engine_) return -1;
    return engine_->register_or_update_state(spec);
  }

  void set_state_playing(int32_t state_slot, bool playing) {
    if (engine_) engine_->set_state_playing(state_slot, playing);
  }

  void set_state_after_rule(int32_t state_slot, double after_sec) {
    if (engine_) engine_->set_state_after_rule(state_slot, after_sec);
  }

  void update_nav_cmd(bool enabled, float vx, float vy, float vyaw) {
    if (engine_) engine_->update_navigation_cmd(enabled, vx, vy, vyaw);
  }

  void commit_plan(
      uint64_t generation,
      bool startup_complete,
      int32_t active_state_slot,
      bool in_transition,
      int32_t from_state_slot,
      int32_t to_state_slot,
      const std::vector<NativeTransitionStepSpec>& steps) {
    if (!engine_) return;
    NativeActivePlan plan;
    plan.generation = generation;
    plan.startup_complete = startup_complete;
    plan.active_state_slot = active_state_slot;
    plan.in_transition = in_transition;
    plan.from_state_slot = from_state_slot;
    plan.to_state_slot = to_state_slot;
    plan.transition_steps = steps;
    engine_->commit_plan(plan);
  }

  void sync_last_frame(
      const F32In& pos,
      const F32In& vel,
      const F32In& torque,
      const F32In& kp,
      const F32In& kd) {
    if (!engine_) return;
    if (pos.ndim() != 1) throw std::invalid_argument("pos must be 1D");
    const auto dof = static_cast<size_t>(pos.shape(0));
    const float* v_p = RequireRead1D(vel, dof, "vel");
    const float* t_p = RequireRead1D(torque, dof, "torque");
    const float* kp_p = RequireRead1D(kp, dof, "kp");
    const float* kd_p = RequireRead1D(kd, dof, "kd");
    engine_->sync_last_motor_frame(
        pos.data(), v_p, t_p, kp_p, kd_p, static_cast<int32_t>(dof));
  }

  double read_last_frame(
      py::array_t<float>& out_pos,
      py::array_t<float>& out_vel,
      py::array_t<float>& out_torque,
      py::array_t<float>& out_kp,
      py::array_t<float>& out_kd) const {
    if (!engine_) return -1.0;
    if (out_pos.ndim() != 1) throw std::invalid_argument("out_pos must be 1D");
    const auto dof = static_cast<size_t>(out_pos.shape(0));
    float* p = RequireWritable1D(out_pos, dof, "out_pos");
    float* v = RequireWritable1D(out_vel, dof, "out_vel");
    float* t = RequireWritable1D(out_torque, dof, "out_torque");
    float* kp = RequireWritable1D(out_kp, dof, "out_kp");
    float* kd = RequireWritable1D(out_kd, dof, "out_kd");
    return engine_->read_last_frame(p, v, t, kp, kd, static_cast<int32_t>(dof));
  }

  void request_sync() {
    if (engine_) engine_->request_sync();
  }

  bool clear_imu_protection() {
    return engine_ && engine_->clear_imu_protection();
  }

  bool start() {
    if (!engine_) return false;
    py::gil_scoped_release release;
    return engine_->start();
  }

  void request_stop() {
    if (engine_) engine_->request_stop();
  }

  bool stop(double timeout_sec) {
    if (!engine_) return true;
    py::gil_scoped_release release;
    return engine_->stop(timeout_sec);
  }

  int64_t maintenance_wait_ns(int64_t minimum_ns) const {
    if (!engine_) return 0;
    return engine_->scheduler().maintenance_wait_ns(minimum_ns);
  }

  py::dict get_timing(bool reset_window) {
    RtTimingSnapshot snap{};
    if (engine_) {
      py::gil_scoped_release release;
      engine_->scheduler().get_timing_snapshot(&snap, reset_window);
    }
    return TimingToDict(snap, false);
  }

  py::dict get_status() const {
    RtTimingSnapshot snap{};
    if (engine_) {
      engine_->scheduler().get_status_snapshot(&snap);
    }
    return TimingToDict(snap, true);
  }

  py::list pop_misses() {
    py::list out;
    if (!engine_) return out;
    RtDeadlineMissEvent ev{};
    while (engine_->scheduler().pop_completion_miss(&ev)) {
      out.append(MissToDict(ev));
    }
    return out;
  }

  py::dict get_telemetry() const {
    RtEngineTelemetry tel{};
    if (engine_) {
      engine_->get_telemetry(&tel);
    }
    py::dict d;
    d["loop_count"] = tel.loop_count;
    d["native_zero_gil_cycles"] = tel.native_zero_gil_cycles;
    d["python_fallback_cycles"] = tel.python_fallback_cycles;
    d["active_state_id"] = tel.active_state_id;
    d["in_transition"] = tel.in_transition;
    d["imu_protection_latched"] = tel.imu_protection_latched;
    if (tel.imu_protection_latched) {
      switch (tel.protection_reason) {
        case ProtectionReason::kActuatorTimeout: d["protection_reason"] = "actuator_timeout"; break;
        case ProtectionReason::kImuTimeout: d["protection_reason"] = "imu_timeout"; break;
        case ProtectionReason::kBothTimeouts: d["protection_reason"] = "imu_and_actuator_timeout"; break;
        default: d["protection_reason"] = "protection_requested"; break;
      }
    }
    d["state_elapsed_sec"] = tel.state_elapsed_sec;
    d["transition_elapsed_sec"] = tel.transition_elapsed_sec;
    d["current_cmd_vel"] = py::make_tuple(
        tel.current_cmd_vel[0], tel.current_cmd_vel[1], tel.current_cmd_vel[2]);
    return d;
  }

 private:
  std::shared_ptr<FastIoBridge> fast_io_;
  py::object sync_cb_;
  py::object warn_cb_;
  py::object fatal_cb_;
  std::unique_ptr<RtControlEngine> engine_;
};

}  // namespace
}  // namespace bxi_fast_io

PYBIND11_MODULE(bxi_rt_native, m) {
  using namespace bxi_fast_io;

  m.doc() = "Native zero-GIL C++17 Fast I/O and 50 Hz RT Control Engine bindings";

  m.def("monotonic_now_ns", &RtMonotonicNowNs);

  // Backend constants
  m.attr("BACKEND_ONNX") = kBackendOnnx;
  m.attr("BACKEND_RKNN") = kBackendRknn;

  // NativeStateKind constants
  m.attr("STATE_PYTHON_FALLBACK") = static_cast<int32_t>(NativeStateKind::kPythonFallback);
  m.attr("STATE_ZERO_TORQUE") = static_cast<int32_t>(NativeStateKind::kZeroTorque);
  m.attr("STATE_IMU_PROTECTION") = static_cast<int32_t>(NativeStateKind::kImuProtection);
  m.attr("STATE_FIXED_POSE") = static_cast<int32_t>(NativeStateKind::kFixedPose);
  m.attr("STATE_SINGLE_POLICY") = static_cast<int32_t>(NativeStateKind::kSinglePolicy);
  m.attr("STATE_NORMAL_WALK_STAND") = static_cast<int32_t>(NativeStateKind::kNormalWalkStand);
  m.attr("STATE_APPLAUSE_OVERLAY") = static_cast<int32_t>(NativeStateKind::kApplauseOverlay);
  m.attr("STATE_HELLO_OVERLAY") = static_cast<int32_t>(NativeStateKind::kHelloOverlay);

  // RtControlSyncReason constants
  m.attr("SYNC_NONE") = static_cast<int32_t>(kRtSyncNone);
  m.attr("SYNC_STARTUP") = static_cast<int32_t>(kRtSyncStartup);
  m.attr("SYNC_PYTHON_FALLBACK") = static_cast<int32_t>(kRtSyncPythonStateFallback);
  m.attr("SYNC_REMOTE_EDGE") = static_cast<int32_t>(kRtSyncRemoteButtonEdge);
  m.attr("SYNC_REPLAY_FINISHED") = static_cast<int32_t>(kRtSyncReplayFinished);
  m.attr("SYNC_ORIENTATION_UNSAFE") = static_cast<int32_t>(kRtSyncOrientationUnsafe);
  m.attr("SYNC_IMU_TIMEOUT") = static_cast<int32_t>(kRtSyncImuTimeout);
  m.attr("SYNC_TRANSITION_FINISHED") = static_cast<int32_t>(kRtSyncTransitionFinished);
  m.attr("SYNC_AFTER_RULE_DUE") = static_cast<int32_t>(kRtSyncAfterRuleDue);
  m.attr("SYNC_CONTROL_REQUEST") = static_cast<int32_t>(kRtSyncControlRequest);

  // Transition / blend constants
  m.attr("TRANSITION_INSTANT") = static_cast<int32_t>(NativeTransitionStepType::kInstant);
  m.attr("TRANSITION_HOLD") = static_cast<int32_t>(NativeTransitionStepType::kHold);
  m.attr("TRANSITION_ENTRY_GAIN_RAMP") =
      static_cast<int32_t>(NativeTransitionStepType::kEntryGainRamp);
  m.attr("TRANSITION_RUNNING_BLEND") =
      static_cast<int32_t>(NativeTransitionStepType::kRunningBlend);
  m.attr("CURVE_LINEAR") = static_cast<int32_t>(NativeBlendCurve::kLinear);
  m.attr("CURVE_SMOOTHSTEP") = static_cast<int32_t>(NativeBlendCurve::kSmoothstep);
  m.attr("CURVE_SMOOTHERSTEP") = static_cast<int32_t>(NativeBlendCurve::kSmootherstep);
  m.attr("GAIN_START_CURRENT") = static_cast<int32_t>(NativeGainStart::kCurrent);
  m.attr("GAIN_START_ZERO") = static_cast<int32_t>(NativeGainStart::kZero);
  m.attr("GAIN_START_TARGET") = static_cast<int32_t>(NativeGainStart::kTarget);

  // Motion feature constants
  m.attr("FEATURE_COMMAND") = static_cast<uint8_t>(MotionFeatureKind::kCommand);
  m.attr("FEATURE_MOTION_ANCHOR_ORI_B") =
      static_cast<uint8_t>(MotionFeatureKind::kMotionAnchorOriB);
  m.attr("FEATURE_PROJECTED_GRAVITY") =
      static_cast<uint8_t>(MotionFeatureKind::kProjectedGravity);
  m.attr("FEATURE_BASE_ANG_VEL") = static_cast<uint8_t>(MotionFeatureKind::kBaseAngVel);
  m.attr("FEATURE_BASE_LIN_VEL") = static_cast<uint8_t>(MotionFeatureKind::kBaseLinVel);
  m.attr("FEATURE_JOINT_POS") = static_cast<uint8_t>(MotionFeatureKind::kJointPos);
  m.attr("FEATURE_JOINT_VEL") = static_cast<uint8_t>(MotionFeatureKind::kJointVel);
  m.attr("FEATURE_ACTIONS") = static_cast<uint8_t>(MotionFeatureKind::kActions);

  // -------------------------- FastIo snapshots ------------------------------

  py::class_<ImuSnapshot>(m, "ImuSnapshot")
      .def_property_readonly("quat_xyzw", [](const ImuSnapshot& s) {
        return py::make_tuple(
            s.quat_xyzw[0], s.quat_xyzw[1], s.quat_xyzw[2], s.quat_xyzw[3]);
      })
      .def_property_readonly("gyro", [](const ImuSnapshot& s) {
        return py::make_tuple(s.gyro[0], s.gyro[1], s.gyro[2]);
      })
      .def_property_readonly("accel", [](const ImuSnapshot& s) {
        return py::make_tuple(s.accel[0], s.accel[1], s.accel[2]);
      })
      .def_readonly("stamp_ns", &ImuSnapshot::stamp_ns)
      .def_readonly("last_rx_mono_ns", &ImuSnapshot::last_rx_mono_ns)
      .def_readonly("received", &ImuSnapshot::received);

  py::class_<MotionCommandSample>(m, "MotionSnapshot")
      .def_property_readonly("vel_des", [](const MotionCommandSample& s) {
        return py::make_tuple(s.vel_des[0], s.vel_des[1], s.vel_des[2]);
      })
      .def_property_readonly("slots", [](const MotionCommandSample& s) {
        py::tuple t(kMotionCommandSlots);
        for (size_t i = 0; i < kMotionCommandSlots; ++i) {
          t[i] = py::int_(s.slots[i]);
        }
        return t;
      })
      .def_readonly("mono_ns", &MotionCommandSample::mono_ns);

  // ----------------------------- FastIoBridge -------------------------------

  py::class_<FastIoBridge, std::shared_ptr<FastIoBridge>>(m, "FastIoBridge")
      .def(
          py::init<
              const std::string&,
              const std::string&,
              const std::string&,
              const std::string&,
              int>(),
          py::arg("node_name"),
          py::arg("topic_prefix"),
          py::arg("frame_id") = "",
          py::arg("owner_id") = "",
          py::arg("io_cpu") = -1,
          py::call_guard<py::gil_scoped_release>())
      .def_property_readonly("active", &FastIoBridge::active)
      .def_property_readonly("has_published_cmd", &FastIoBridge::has_published_cmd)
      .def_property_readonly("io_cpu", &FastIoBridge::io_cpu)
      .def("close", &FastIoBridge::close, py::call_guard<py::gil_scoped_release>())
      .def(
          "enable_remote_and_override",
          &FastIoBridge::enable_remote_and_override,
          py::arg("motion_topic") = "motion_commands",
          py::arg("override_topic") = "",
          py::arg("override_timeout_sec") = 0.2,
          py::arg("override_release_blend_sec") = 0.2,
          py::call_guard<py::gil_scoped_release>())
      .def("joint_count", &FastIoBridge::joint_count)
      .def("joint_names", [](const FastIoBridge& self) -> py::object {
        auto names = self.joint_names();
        if (names.empty()) return py::none();
        py::tuple out(names.size());
        for (size_t i = 0; i < names.size(); ++i) {
          out[i] = py::str(names[i]);
        }
        return out;
      })
      .def(
          "snapshot_joints_into",
          [](const FastIoBridge& self,
             py::array_t<float>& out_pos,
             py::array_t<float>& out_vel) -> py::object {
            if (out_pos.ndim() != 1) {
              throw std::invalid_argument("out_pos must be 1D");
            }
            const auto dof = static_cast<size_t>(out_pos.shape(0));
            float* p = RequireWritable1D(out_pos, dof, "out_pos");
            float* v = RequireWritable1D(out_vel, dof, "out_vel");
            int64_t ts_ns = 0;
            const int32_t rc =
                self.snapshot_joints(p, v, static_cast<int32_t>(dof), &ts_ns);
            if (rc != 1) return py::none();
            return py::int_(ts_ns);
          },
          py::arg("out_pos"),
          py::arg("out_vel"))
      .def(
          "snapshot_joints_full_into",
          [](const FastIoBridge& self,
             const py::object& out_pos_obj,
             const py::object& out_vel_obj,
             const py::object& out_effort_obj,
             int32_t expected_dof) -> py::tuple {
            if (expected_dof <= 0) {
              return py::make_tuple(py::none(), false);
            }
            const auto dof = static_cast<size_t>(expected_dof);
            float* p = nullptr;
            float* v = nullptr;
            float* e = nullptr;
            py::array_t<float> keep_p, keep_v, keep_e;
            if (!out_pos_obj.is_none()) {
              keep_p = out_pos_obj.cast<py::array_t<float>>();
              p = RequireWritable1D(keep_p, dof, "out_pos");
            }
            if (!out_vel_obj.is_none()) {
              keep_v = out_vel_obj.cast<py::array_t<float>>();
              v = RequireWritable1D(keep_v, dof, "out_vel");
            }
            if (!out_effort_obj.is_none()) {
              keep_e = out_effort_obj.cast<py::array_t<float>>();
              e = RequireWritable1D(keep_e, dof, "out_effort");
            }
            uint8_t has_effort = 0;
            int64_t ts_ns = 0;
            const int32_t rc = self.snapshot_joints_full(
                p, v, e, expected_dof, &has_effort, &ts_ns);
            if (rc != 1) {
              return py::make_tuple(py::none(), false);
            }
            return py::make_tuple(py::int_(ts_ns), has_effort != 0);
          },
          py::arg("out_pos"),
          py::arg("out_vel"),
          py::arg("out_effort"),
          py::arg("expected_dof"))
      .def(
          "snapshot_temperatures_into",
          [](const FastIoBridge& self,
             py::array_t<float>& out_motor_c,
             py::array_t<float>& out_driver_c,
             int32_t expected_dof) -> py::object {
            if (expected_dof <= 0) {
              return py::none();
            }
            const auto dof = static_cast<size_t>(expected_dof);
            float* motor_ptr = RequireWritable1D(out_motor_c, dof, "out_motor_c");
            float* driver_ptr = RequireWritable1D(out_driver_c, dof, "out_driver_c");
            int64_t mono_ns = 0;
            const int32_t rc = self.snapshot_temperatures(
                motor_ptr, driver_ptr, expected_dof, &mono_ns);
            if (rc != 1) {
              return py::none();
            }
            return py::float_(static_cast<double>(mono_ns) / 1e9);
          },
          py::arg("out_motor_c"),
          py::arg("out_driver_c"),
          py::arg("expected_dof"))
      .def("snapshot_imu", [](const FastIoBridge& self) {
        ImuSnapshot snap{};
        self.snapshot_imu(&snap);
        return snap;
      })
      .def(
          "snapshot_imu_into",
          [](const FastIoBridge& self,
             py::array_t<double>& quat_xyzw,
             py::array_t<double>& quat_wxyz,
             py::array_t<double>& omega,
             py::array_t<double>& linear_acceleration) -> py::tuple {
            double* qxyzw = RequireWritable1D(quat_xyzw, 4, "quat_xyzw");
            double* qwxyz = RequireWritable1D(quat_wxyz, 4, "quat_wxyz");
            double* omg = RequireWritable1D(omega, 3, "omega");
            double* acc = RequireWritable1D(linear_acceleration, 3, "linear_acceleration");
            ImuSnapshot snap{};
            self.snapshot_imu(&snap);
            if (!snap.received) {
              return py::make_tuple(false, py::none());
            }
            std::memcpy(qxyzw, snap.quat_xyzw, 4 * sizeof(double));
            qwxyz[0] = snap.quat_xyzw[3];
            qwxyz[1] = snap.quat_xyzw[0];
            qwxyz[2] = snap.quat_xyzw[1];
            qwxyz[3] = snap.quat_xyzw[2];
            std::memcpy(omg, snap.gyro, 3 * sizeof(double));
            std::memcpy(acc, snap.accel, 3 * sizeof(double));
            return py::make_tuple(true, static_cast<double>(snap.last_rx_mono_ns) / 1e9);
          },
          py::arg("quat_xyzw"),
          py::arg("quat_wxyz"),
          py::arg("omega"),
          py::arg("linear_acceleration"))
      .def("snapshot_motion", [](const FastIoBridge& self) -> py::object {
        MotionCommandSample s{};
        if (!self.snapshot_motion(&s)) return py::none();
        return py::cast(s);
      })
      .def("pop_motion_edge", [](FastIoBridge& self) -> py::object {
        MotionCommandSample s{};
        if (!self.pop_motion_edge(&s)) return py::none();
        return py::cast(s);
      })
      .def(
          "publish_cmd",
          [](FastIoBridge& self,
             const F32In& pos,
             const F32In& vel,
             const F32In& torque,
             const F32In& kp,
             const F32In& kd,
             int32_t stamp_sec,
             uint32_t stamp_nanosec) {
            if (pos.ndim() != 1) throw std::invalid_argument("pos must be 1D");
            const auto dof = static_cast<size_t>(pos.shape(0));
            const float* p = pos.data();
            const float* v = RequireRead1D(vel, dof, "vel");
            const float* t = RequireRead1D(torque, dof, "torque");
            const float* kp_p = RequireRead1D(kp, dof, "kp");
            const float* kd_p = RequireRead1D(kd, dof, "kd");
            py::gil_scoped_release release;
            return self.publish_cmd(
                p, v, t, kp_p, kd_p, static_cast<int32_t>(dof), stamp_sec, stamp_nanosec);
          },
          py::arg("pos"),
          py::arg("vel"),
          py::arg("torque"),
          py::arg("kp"),
          py::arg("kd"),
          py::arg("stamp_sec") = -1,
          py::arg("stamp_nanosec") = 0)
      .def(
          "diagnostics",
          [](FastIoBridge& self, bool reset_window) {
            FastIoDiagnostics d{};
            self.get_diagnostics(&d, reset_window);
            py::dict out;
            out["joint_rx_count"] = d.joint_rx_count;
            out["joint_invalid_count"] = d.joint_invalid_count;
            out["imu_rx_count"] = d.imu_rx_count;
            out["imu_accepted_count"] = d.imu_accepted_count;
            out["imu_rejected_count"] = d.imu_rejected_count;
            out["last_imu_entry_mono_ns"] = d.last_imu_entry_mono_ns;
            out["last_imu_accept_mono_ns"] = d.last_imu_accept_mono_ns;
            out["max_imu_gap_ns"] = d.max_imu_gap_ns;
            out["last_imu_header_age_ms"] = d.last_imu_header_age_ms;
            out["has_imu_header_age"] = d.has_imu_header_age;
            return out;
          },
          py::arg("reset_window") = false);

  // ----------------------------- PolicyKernel -------------------------------

  py::class_<PyPolicyKernel, std::shared_ptr<PyPolicyKernel>>(m, "PolicyKernel")
      .def_static(
          "create_normal",
          &PyPolicyKernel::create_normal,
          py::arg("backend_type"),
          py::arg("model_path"),
          py::arg("lib_path"),
          py::arg("intra_op_threads"),
          py::arg("rknn_core_mask"),
          py::arg("default_pos"),
          py::arg("kp"),
          py::arg("kd"),
          py::arg("action_scale"),
          py::arg("fallback_onnx_path") = std::string(),
          py::arg("fallback_ort_lib_path") = std::string())
      .def_static(
          "create_amp",
          &PyPolicyKernel::create_amp,
          py::arg("backend_type"),
          py::arg("model_path"),
          py::arg("lib_path"),
          py::arg("intra_op_threads"),
          py::arg("rknn_core_mask"),
          py::arg("default_pos"),
          py::arg("kp"),
          py::arg("kd"),
          py::arg("action_scale"),
          py::arg("subset_indices") = I32In{},
          py::arg("fallback_onnx_path") = std::string(),
          py::arg("fallback_ort_lib_path") = std::string())
      .def_static(
          "create_motion",
          &PyPolicyKernel::create_motion,
          py::arg("backend_type"),
          py::arg("model_path"),
          py::arg("lib_path"),
          py::arg("intra_op_threads"),
          py::arg("rknn_core_mask"),
          py::arg("is_history_mode"),
          py::arg("include_gravity"),
          py::arg("reference_residual"),
          py::arg("fixed_pos"),
          py::arg("start_frame"),
          py::arg("default_pos"),
          py::arg("kp"),
          py::arg("kd"),
          py::arg("action_scale"),
          py::arg("motion_quat_wxyz"),
          py::arg("motion_joint_pos"),
          py::arg("motion_joint_vel"),
          py::arg("window_offsets") = std::vector<int32_t>{},
          py::arg("feature_kinds") = std::vector<uint8_t>{},
          py::arg("feature_history_lengths") = std::vector<int32_t>{},
          py::arg("fallback_onnx_path") = std::string(),
          py::arg("fallback_ort_lib_path") = std::string())
      .def_property_readonly("action_dof", &PyPolicyKernel::action_dof)
      .def_property_readonly("backend_label", &PyPolicyKernel::backend_label)
      .def_property_readonly("fallback_reason", &PyPolicyKernel::fallback_reason)
      .def(
          "reset",
          &PyPolicyKernel::reset,
          py::arg("joint_pos"),
          py::arg("joint_vel"),
          py::arg("quat_wxyz"),
          py::arg("omega"),
          py::arg("cmd_vel") = py::none())
      .def(
          "configure_range",
          &PyPolicyKernel::configure_range,
          py::arg("start_frame") = -1,
          py::arg("end_frame") = -1)
      .def("finished", &PyPolicyKernel::finished, py::arg("trim") = 0)
      .def(
          "step_into",
          &PyPolicyKernel::step_into,
          py::arg("joint_pos"),
          py::arg("joint_vel"),
          py::arg("quat_wxyz"),
          py::arg("omega"),
          py::arg("cmd_vel"),
          py::arg("base_lin_vel"),
          py::arg("dt"),
          py::arg("advance") = true,
          py::arg("advance_motion") = true,
          py::arg("out_target_pos"),
          py::arg("out_est_vel") = py::none())
      .def(
          "step",
          &PyPolicyKernel::step,
          py::arg("joint_pos"),
          py::arg("joint_vel"),
          py::arg("quat_wxyz"),
          py::arg("omega"),
          py::arg("cmd_vel") = py::none(),
          py::arg("base_lin_vel") = py::none(),
          py::arg("dt") = 0.02,
          py::arg("advance") = true,
          py::arg("advance_motion") = true);

  // -------------------------- Engine Config Specs ---------------------------

  py::class_<SpeedProfileSpec>(m, "SpeedProfile")
      .def(
          py::init([](bool enabled,
                      float vx_scale,
                      float vx_min,
                      float vx_max,
                      float vy_scale,
                      float vy_min,
                      float vy_max,
                      float yaw_scale,
                      float yaw_min,
                      float yaw_max) {
            SpeedProfileSpec s;
            s.enabled = enabled;
            s.vx_scale = vx_scale;
            s.vx_min = vx_min;
            s.vx_max = vx_max;
            s.vy_scale = vy_scale;
            s.vy_min = vy_min;
            s.vy_max = vy_max;
            s.yaw_scale = yaw_scale;
            s.yaw_min = yaw_min;
            s.yaw_max = yaw_max;
            return s;
          }),
          py::arg("enabled") = false,
          py::arg("vx_scale") = 1.0f,
          py::arg("vx_min") = -1e9f,
          py::arg("vx_max") = 1e9f,
          py::arg("vy_scale") = 1.0f,
          py::arg("vy_min") = -1e9f,
          py::arg("vy_max") = 1e9f,
          py::arg("yaw_scale") = 1.0f,
          py::arg("yaw_min") = -1e9f,
          py::arg("yaw_max") = 1e9f)
      .def_readwrite("enabled", &SpeedProfileSpec::enabled)
      .def_readwrite("vx_scale", &SpeedProfileSpec::vx_scale)
      .def_readwrite("vx_min", &SpeedProfileSpec::vx_min)
      .def_readwrite("vx_max", &SpeedProfileSpec::vx_max)
      .def_readwrite("vy_scale", &SpeedProfileSpec::vy_scale)
      .def_readwrite("vy_min", &SpeedProfileSpec::vy_min)
      .def_readwrite("vy_max", &SpeedProfileSpec::vy_max)
      .def_readwrite("yaw_scale", &SpeedProfileSpec::yaw_scale)
      .def_readwrite("yaw_min", &SpeedProfileSpec::yaw_min)
      .def_readwrite("yaw_max", &SpeedProfileSpec::yaw_max);

  py::class_<NativeStateSpec>(m, "StateSpec")
      .def(py::init<>())
      .def_readwrite("state_id", &NativeStateSpec::state_id)
      .def_property(
          "kind",
          [](const NativeStateSpec& s) { return static_cast<int32_t>(s.kind); },
          [](NativeStateSpec& s, int32_t k) { s.kind = static_cast<NativeStateKind>(k); })
      .def_readwrite("desired_period_ns", &NativeStateSpec::desired_period_ns)
      .def_readwrite("primary_policy_id", &NativeStateSpec::primary_policy_id)
      .def_readwrite("secondary_policy_id", &NativeStateSpec::secondary_policy_id)
      .def_readwrite("speed_profile", &NativeStateSpec::speed_profile)
      .def_readwrite("use_xy_ema", &NativeStateSpec::use_xy_ema)
      .def_readwrite("xy_ema_prev_weight", &NativeStateSpec::xy_ema_prev_weight)
      .def_readwrite("check_orientation_safety", &NativeStateSpec::check_orientation_safety)
      .def_readwrite("has_replay_finish", &NativeStateSpec::has_replay_finish)
      .def_readwrite("check_finish_before_step", &NativeStateSpec::check_finish_before_step)
      .def_readwrite("end_frame_trim", &NativeStateSpec::end_frame_trim)
      .def_readwrite("playing", &NativeStateSpec::playing)
      .def_readwrite("protection_kp", &NativeStateSpec::protection_kp)
      .def_readwrite("protection_kd", &NativeStateSpec::protection_kd)
      .def_readwrite("hello_wave_robot_indices", &NativeStateSpec::hello_wave_robot_indices)
      .def_readwrite("hello_wave_kp", &NativeStateSpec::hello_wave_kp)
      .def_readwrite("hello_wave_kd", &NativeStateSpec::hello_wave_kd)
      .def_readwrite("hello_head_robot_indices", &NativeStateSpec::hello_head_robot_indices)
      .def_readwrite("hello_head_kp", &NativeStateSpec::hello_head_kp)
      .def_readwrite("hello_head_kd", &NativeStateSpec::hello_head_kd)
      .def(
          "set_gather",
          [](NativeStateSpec& s, int32_t robot_dof, const I32In& indices) {
            s.mapper.configure_gather(
                static_cast<size_t>(std::max(0, robot_dof)),
                Copy1D(indices, "gather_indices"));
          },
          py::arg("robot_dof"),
          py::arg("gather_indices"))
      .def(
          "set_scatter",
          [](NativeStateSpec& s,
             int32_t source_dof,
             int32_t robot_dof,
             const I32In& selected_source_indices,
             const I32In& selected_robot_indices,
             const I32In& missing_robot_indices,
             const F32In& missing_pos,
             const F32In& missing_kp,
             const F32In& missing_kd) {
            s.mapper.configure_scatter(
                static_cast<size_t>(std::max(0, source_dof)),
                static_cast<size_t>(std::max(0, robot_dof)),
                Copy1D(selected_source_indices, "selected_source_indices"),
                Copy1D(selected_robot_indices, "selected_robot_indices"),
                Copy1D(missing_robot_indices, "missing_robot_indices"),
                Copy1D(missing_pos, "missing_pos"),
                Copy1D(missing_kp, "missing_kp"),
                Copy1D(missing_kd, "missing_kd"));
          },
          py::arg("source_dof"),
          py::arg("robot_dof"),
          py::arg("selected_source_indices"),
          py::arg("selected_robot_indices"),
          py::arg("missing_robot_indices") = I32In{},
          py::arg("missing_pos") = F32In{},
          py::arg("missing_kp") = F32In{},
          py::arg("missing_kd") = F32In{})
      .def(
          "set_fixed_pose",
          [](NativeStateSpec& s, const F32In& pos, const F32In& kp, const F32In& kd) {
            auto p = Copy1D(pos, "pos");
            auto kp_v = Copy1D(kp, "kp");
            auto kd_v = Copy1D(kd, "kd");
            if (kp_v.size() != p.size() || kd_v.size() != p.size()) {
              throw std::invalid_argument("fixed pose pos/kp/kd length mismatch");
            }
            s.fixed_pos = std::move(p);
            s.fixed_kp = std::move(kp_v);
            s.fixed_kd = std::move(kd_v);
          },
          py::arg("pos"),
          py::arg("kp"),
          py::arg("kd"))
      .def(
          "set_applause_clip",
          [](NativeStateSpec& s,
             float fps,
             const I32In& policy_indices,
             const F32In& positions_2d) {
            auto idx_v = Copy1D(policy_indices, "policy_indices");
            if (positions_2d.ndim() != 2 ||
                static_cast<size_t>(positions_2d.shape(1)) != idx_v.size()) {
              throw std::invalid_argument(
                  "positions_2d must have shape [frames, len(policy_indices)]");
            }
            const auto frames = static_cast<int32_t>(positions_2d.shape(0));
            const auto dof = static_cast<int32_t>(positions_2d.shape(1));
            s.clip_frames = frames;
            s.clip_dof = dof;
            s.clip_fps = fps;
            s.clip_policy_indices = std::move(idx_v);
            const size_t total = static_cast<size_t>(frames) * static_cast<size_t>(dof);
            s.clip_positions.assign(positions_2d.data(), positions_2d.data() + total);
          },
          py::arg("fps"),
          py::arg("policy_indices"),
          py::arg("positions_2d"));

  py::class_<NativeTransitionStepSpec>(m, "TransitionStepSpec")
      .def(
          py::init([](int32_t type,
                      double duration_sec,
                      int32_t curve,
                      int32_t kp_from,
                      int32_t kd_from,
                      bool sample_from,
                      bool sample_to,
                      bool advance_from,
                      bool advance_to) {
            NativeTransitionStepSpec s;
            s.type = static_cast<NativeTransitionStepType>(type);
            s.duration_sec = duration_sec;
            s.curve = static_cast<NativeBlendCurve>(curve);
            s.kp_from = static_cast<NativeGainStart>(kp_from);
            s.kd_from = static_cast<NativeGainStart>(kd_from);
            s.sample_from = sample_from;
            s.sample_to = sample_to;
            s.advance_from = advance_from;
            s.advance_to = advance_to;
            return s;
          }),
          py::arg("type") = static_cast<int32_t>(NativeTransitionStepType::kInstant),
          py::arg("duration_sec") = 0.0,
          py::arg("curve") = static_cast<int32_t>(NativeBlendCurve::kSmoothstep),
          py::arg("kp_from") = static_cast<int32_t>(NativeGainStart::kCurrent),
          py::arg("kd_from") = static_cast<int32_t>(NativeGainStart::kTarget),
          py::arg("sample_from") = true,
          py::arg("sample_to") = true,
          py::arg("advance_from") = true,
          py::arg("advance_to") = false)
      .def_property(
          "type",
          [](const NativeTransitionStepSpec& s) { return static_cast<int32_t>(s.type); },
          [](NativeTransitionStepSpec& s, int32_t t) {
            s.type = static_cast<NativeTransitionStepType>(t);
          })
      .def_readwrite("duration_sec", &NativeTransitionStepSpec::duration_sec)
      .def_property(
          "curve",
          [](const NativeTransitionStepSpec& s) { return static_cast<int32_t>(s.curve); },
          [](NativeTransitionStepSpec& s, int32_t c) {
            s.curve = static_cast<NativeBlendCurve>(c);
          })
      .def_property(
          "kp_from",
          [](const NativeTransitionStepSpec& s) { return static_cast<int32_t>(s.kp_from); },
          [](NativeTransitionStepSpec& s, int32_t g) {
            s.kp_from = static_cast<NativeGainStart>(g);
          })
      .def_property(
          "kd_from",
          [](const NativeTransitionStepSpec& s) { return static_cast<int32_t>(s.kd_from); },
          [](NativeTransitionStepSpec& s, int32_t g) {
            s.kd_from = static_cast<NativeGainStart>(g);
          })
      .def_readwrite("sample_from", &NativeTransitionStepSpec::sample_from)
      .def_readwrite("sample_to", &NativeTransitionStepSpec::sample_to)
      .def_readwrite("advance_from", &NativeTransitionStepSpec::advance_from)
      .def_readwrite("advance_to", &NativeTransitionStepSpec::advance_to);

  // ---------------------------- RtControlEngine -----------------------------

  py::class_<PyRtControlEngine>(m, "RtControlEngine")
      .def(
          py::init<
              std::shared_ptr<FastIoBridge>,
              int64_t,
              int64_t,
              int64_t,
              const std::vector<int>&,
              int32_t,
              py::object,
              py::object,
              py::object>(),
          py::arg("fast_io"),
          py::arg("period_ns"),
          py::arg("compute_budget_ns"),
          py::arg("deadline_tolerance_ns"),
          py::arg("cpu_affinity") = std::vector<int>{},
          py::arg("realtime_priority") = 0,
          py::arg("sync_cb") = py::none(),
          py::arg("warn_cb") = py::none(),
          py::arg("fatal_cb") = py::none())
      .def_property_readonly("is_running", &PyRtControlEngine::is_running)
      .def(
          "configure_robot",
          &PyRtControlEngine::configure_robot,
          py::arg("robot_dof"),
          py::arg("imu_required"),
          py::arg("imu_timeout_sec"),
          py::arg("imu_prot_kp"),
          py::arg("imu_prot_kd"),
          py::arg("imu_prot_state_id"),
          py::arg("zero_torque_state_id"),
          py::arg("override_allow_in_zero_torque"))
      .def("attach_policy", &PyRtControlEngine::attach_policy, py::arg("policy"))
      .def("register_state", &PyRtControlEngine::register_state, py::arg("spec"))
      .def(
          "set_state_playing",
          &PyRtControlEngine::set_state_playing,
          py::arg("state_slot"),
          py::arg("playing"))
      .def(
          "set_state_after_rule",
          &PyRtControlEngine::set_state_after_rule,
          py::arg("state_slot"),
          py::arg("after_sec"))
      .def(
          "update_nav_cmd",
          &PyRtControlEngine::update_nav_cmd,
          py::arg("enabled"),
          py::arg("vx"),
          py::arg("vy"),
          py::arg("vyaw"))
      .def(
          "commit_plan",
          &PyRtControlEngine::commit_plan,
          py::arg("generation"),
          py::arg("startup_complete"),
          py::arg("active_state_slot"),
          py::arg("in_transition"),
          py::arg("from_state_slot"),
          py::arg("to_state_slot"),
          py::arg("steps") = std::vector<NativeTransitionStepSpec>{})
      .def(
          "sync_last_frame",
          &PyRtControlEngine::sync_last_frame,
          py::arg("pos"),
          py::arg("vel"),
          py::arg("torque"),
          py::arg("kp"),
          py::arg("kd"))
      .def(
          "read_last_frame",
          &PyRtControlEngine::read_last_frame,
          py::arg("out_pos"),
          py::arg("out_vel"),
          py::arg("out_torque"),
          py::arg("out_kp"),
          py::arg("out_kd"))
      .def("request_sync", &PyRtControlEngine::request_sync)
      .def("clear_imu_protection", &PyRtControlEngine::clear_imu_protection)
      .def("start", &PyRtControlEngine::start)
      .def("request_stop", &PyRtControlEngine::request_stop)
      .def("stop", &PyRtControlEngine::stop, py::arg("timeout_sec") = 5.0)
      .def("close", &PyRtControlEngine::close)
      .def(
          "maintenance_wait_ns",
          &PyRtControlEngine::maintenance_wait_ns,
          py::arg("minimum_ns"))
      .def(
          "get_timing",
          &PyRtControlEngine::get_timing,
          py::arg("reset_window") = false)
      .def("get_status", &PyRtControlEngine::get_status)
      .def("pop_misses", &PyRtControlEngine::pop_misses)
      .def("get_telemetry", &PyRtControlEngine::get_telemetry);
}
