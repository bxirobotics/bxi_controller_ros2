#include "bxi_elf3_fast_io/bxi_mm_gripper.h"
#include "bxi_elf3_fast_io/fast_io_c_api.h"
#include "bxi_elf3_fast_io/fast_io_state.hpp"
#include "bxi_elf3_fast_io/pxrea_pico_reader.hpp"
#include "bxi_elf3_fast_io/rt_control_engine.hpp"
#include "bxi_elf3_fast_io/rt_inference.hpp"
#include "bxi_elf3_fast_io/rt_policy_kernels.hpp"
#include "bxi_elf3_fast_io/rt_scheduler.hpp"
#include "bxi_elf3_fast_io/rt_sonic_policy.hpp"
#include "bxi_elf3_fast_io/rt_triple_buffer.hpp"

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <functional>
#include <stdexcept>
#include <iostream>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#ifdef USE_GTEST
#include <gtest/gtest.h>
#endif

namespace {

// Deterministic mock inference session for testing C++ policy kernels & 50 Hz engine.
class LinearTestSession final : public bxi_elf3_fast_io::RtInferenceSession {
 public:
  LinearTestSession(
      std::vector<std::string> in_names,
      std::vector<std::vector<int64_t>> in_shapes,
      std::vector<std::string> out_names,
      std::vector<std::vector<int64_t>> out_shapes,
      float weight = 0.05f)
      : in_names_(std::move(in_names)),
        in_shapes_(std::move(in_shapes)),
        out_names_(std::move(out_names)),
        out_shapes_(std::move(out_shapes)),
        weight_(weight) {}

  const char* backend_name() const noexcept override { return "mock_c"; }
  size_t input_count() const noexcept override { return in_names_.size(); }
  size_t output_count() const noexcept override { return out_names_.size(); }
  const std::string& input_name(size_t idx) const override { return in_names_.at(idx); }
  const std::string& output_name(size_t idx) const override { return out_names_.at(idx); }
  const std::vector<int64_t>& input_shape(size_t idx) const override {
    return in_shapes_.at(idx);
  }
  const std::vector<int64_t>& output_shape(size_t idx) const override {
    return out_shapes_.at(idx);
  }

  int find_input(const std::string& name) const noexcept override {
    for (size_t i = 0; i < in_names_.size(); ++i) {
      if (in_names_[i] == name) return static_cast<int>(i);
    }
    return -1;
  }

  int find_output(const std::string& name) const noexcept override {
    for (size_t i = 0; i < out_names_.size(); ++i) {
      if (out_names_[i] == name) return static_cast<int>(i);
    }
    return -1;
  }

  bool bind_buffers(
      const std::vector<bxi_elf3_fast_io::RtConstTensorView>& inputs,
      const std::vector<bxi_elf3_fast_io::RtTensorView>& outputs,
      std::string* /*out_error*/) override {
    inputs_ = inputs;
    outputs_ = outputs;
    return !inputs_.empty() && !outputs_.empty();
  }

  bool run_bound(std::string* /*out_error*/) noexcept override {
    if (inputs_.empty() || outputs_.empty()) return false;
    const auto& in0 = inputs_[0];
    auto& out0 = outputs_[0];
    float sum = 0.0f;
    for (size_t i = 0; i < in0.num_elements; ++i) {
      sum += in0.data[i];
    }
    for (size_t j = 0; j < out0.num_elements; ++j) {
      out0.data[j] = weight_ * sum + 0.01f * static_cast<float>(j + 1);
    }
    return true;
  }

 private:
  std::vector<std::string> in_names_;
  std::vector<std::vector<int64_t>> in_shapes_;
  std::vector<std::string> out_names_;
  std::vector<std::vector<int64_t>> out_shapes_;
  float weight_ = 0.05f;
  std::vector<bxi_elf3_fast_io::RtConstTensorView> inputs_;
  std::vector<bxi_elf3_fast_io::RtTensorView> outputs_;
};

bool check_fast_io_state_and_raw_passthrough() {
  using bxi_elf3_fast_io::FastIoState;
  FastIoState state;

  if (state.joint_count() != 0) return false;
  float pos[3] = {0, 0, 0};
  float vel[3] = {0, 0, 0};
  int64_t ts = 0;
  if (state.snapshot_joints(pos, vel, 3, &ts) != 0) return false;

  if (state.update_joints({"j0", "j1"}, {1.0}, {0.0, 0.0}, 100)) return false;
  if (state.update_joints({"j0", "j0"}, {1.0, 2.0}, {0.0, 0.0}, 101)) return false;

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

  float eff[3] = {0, 0, 0};
  uint8_t has_eff = 1;
  if (state.snapshot_joints_full(pos, vel, eff, 3, &has_eff, &ts) != 1 || has_eff != 0) {
    return false;
  }
  if (!state.update_joints(
          {"j2", "j0", "j1"},
          {30.0, 10.0, 20.0},
          {3.0, 1.0, 2.0},
          {300.0, 100.0, 200.0},
          2000)) {
    return false;
  }
  if (state.snapshot_joints_full(pos, vel, eff, 3, &has_eff, &ts) != 1 || has_eff != 1) {
    return false;
  }
  // Verify bit-exact passthrough (NO filtering applied to step jump 1.0 -> 10.0).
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

  // IMU validation & NO renormalization check: norm = 1.04 must stay 1.04 verbatim!
  if (state.update_imu(0, 0, 0, 0, 0, 0, 0, 0, 0, 9.8, 100, 105, 1000000)) {
    return false;
  }
  if (state.update_imu(
          0, 0, 0, 1, std::numeric_limits<double>::quiet_NaN(), 0, 0, 0, 0, 9.8,
          200, 205, 2000000)) {
    return false;
  }
  if (!state.update_imu(
          0.0, 0.0, 0.0, 1.04, 0.1, 0.2, 0.3, 0.0, 0.0, 9.81,
          5000000, 6500000, 10000000)) {
    return false;
  }
  BxiFastIoImuSnapshot imu{};
  state.snapshot_imu(&imu);
  if (!imu.received || imu.last_rx_mono_ns != 10000000 ||
      std::fabs(imu.quat_xyzw[3] - 1.04) > 1e-12 ||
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
  state.get_diagnostics(&diag, false);
  if (diag.max_imu_gap_ns != 0) return false;

  return true;
}

bool check_wait_free_triple_buffer_concurrency() {
  struct CoherentPayload {
    uint64_t a = 0;
    uint64_t b = 0;
    uint64_t c = 0;
  };

  bxi_elf3_fast_io::TripleBuffer<CoherentPayload> tb;
  bxi_elf3_fast_io::LatestSnapshotBuffer<CoherentPayload, 16> spmc;
  std::atomic<bool> done{false};
  std::atomic<bool> torn_detected{false};

  std::thread writer([&]() {
    for (uint64_t k = 1; k <= 50000; ++k) {
      CoherentPayload p{k, k * 3, k ^ 0xA5A5A5A5ULL};
      tb.write(p);
      spmc.publish(p);
    }
    done.store(true, std::memory_order_release);
  });

  std::thread spsc_reader([&]() {
    uint64_t prev = 0;
    while (!done.load(std::memory_order_acquire)) {
      const CoherentPayload& cur = tb.read_latest();
      if (cur.a != 0) {
        if (cur.a < prev || cur.b != cur.a * 3 ||
            cur.c != (cur.a ^ 0xA5A5A5A5ULL)) {
          torn_detected.store(true, std::memory_order_relaxed);
        }
        prev = cur.a;
      }
    }
  });

  auto spmc_reader_fn = [&]() {
    while (!done.load(std::memory_order_acquire)) {
      CoherentPayload cur{};
      if (spmc.read(&cur)) {
        if (cur.b != cur.a * 3 || cur.c != (cur.a ^ 0xA5A5A5A5ULL)) {
          torn_detected.store(true, std::memory_order_relaxed);
        }
      }
    }
  };
  std::thread r1(spmc_reader_fn);
  std::thread r2(spmc_reader_fn);

  writer.join();
  spsc_reader.join();
  r1.join();
  r2.join();
  return !torn_detected.load();
}

bool check_rt_scheduler_and_non_rt_degradation() {
  using namespace bxi_elf3_fast_io;
  // Requesting SCHED_FIFO/90 without root must never crash (graceful fallback).
  RtSchedulerConfig cfg;
  cfg.period_ns = 20000000LL;  // 50 Hz
  cfg.compute_budget_ns = 5000000LL;
  cfg.deadline_tolerance_ns = 1000000LL;
  cfg.realtime_priority = 90;

  std::atomic<int> ticks{0};
  RtScheduler sched(
      cfg,
      [&](int64_t p_ns) {
        const int n = ticks.fetch_add(1, std::memory_order_relaxed) + 1;
        if (n >= 4) {
          sched.request_stop();
        }
        return RtCycleOutcome{7, true, p_ns};
      });

  if (!sched.start()) return false;
  const int64_t wait_deadline = RtMonotonicNowNs() + 1000000000LL;
  while (ticks.load(std::memory_order_acquire) < 4 &&
         RtMonotonicNowNs() < wait_deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  if (!sched.stop(2.0)) return false;
  if (ticks.load() < 4) return false;

  RtTimingSnapshot snap{};
  sched.get_timing_snapshot(&snap, false);
  if (std::fabs(snap.period_ms - 20.0) > 1e-6) return false;
  if (snap.total_cycles < 4 || snap.last_state_id != 7) return false;
  return true;
}

bool check_exact_50hz_cursor_and_override_and_engine() {
  using namespace bxi_elf3_fast_io;

  // 1. Test exact 50 Hz motion cursor does NOT skip/repeat frames after 500 steps.
  MotionKernelConfig mcfg;
  mcfg.is_history_mode = false;
  mcfg.include_gravity = true;
  mcfg.start_frame = 0;
  mcfg.num_frames = 505;
  mcfg.dof = 3;

  std::vector<float> mq(505 * 4, 0.0f);
  for (size_t t = 0; t < 505; ++t) mq[t * 4 + 0] = 1.0f;  // w = 1
  std::vector<float> mp(505 * 3, 0.1f);
  std::vector<float> mv(505 * 3, 0.0f);

  auto sess = std::make_unique<LinearTestSession>(
      std::vector<std::string>{"obs", "time_step"},
      std::vector<std::vector<int64_t>>{{1, 27}, {1, 1}},
      std::vector<std::string>{"actions"},
      std::vector<std::vector<int64_t>>{{1, 3}},
      0.01f);

  auto mkernel = std::make_shared<MotionPolicyKernel>();
  std::string err;
  if (!mkernel->init(
          std::move(sess),
          mcfg,
          {0.0f, 0.0f, 0.0f},
          {50.0f, 50.0f, 50.0f},
          {2.0f, 2.0f, 2.0f},
          {0.25f, 0.25f, 0.25f},
          mq.data(),
          mp.data(),
          mv.data(),
          &err)) {
    return false;
  }

  const float q[3]{0.0f, 0.0f, 0.0f};
  const float dq[3]{0.0f, 0.0f, 0.0f};
  RtObservationInput obs{};
  obs.joint_pos = q;
  obs.joint_vel = dq;
  mkernel->reset(obs);

  for (int step = 0; step < 500; ++step) {
    if (mkernel->current_frame_index() != step) {
      return false;  // Exact integer step without IEEE-754 drift!
    }
    if (!mkernel->step(obs, 0.02, true, true, &err)) {
      return false;
    }
  }
  if (mkernel->current_frame_index() != 500) return false;

  // 2. Test 50 Hz RtControlEngine native zero-GIL tick, custom Mod fallback,
  //    MotorOverride blend, and millisecond IMU timeout hardware watchdog!
  FastIoState fio;
  (void)fio.update_joints({"j0", "j1", "j2"}, {0.1, 0.2, 0.3}, {0.0, 0.0, 0.0}, 1000);
  const int64_t t0_ns = RtMonotonicNowNs();
  (void)fio.update_imu(0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 9.81, t0_ns, t0_ns, t0_ns);

  std::vector<float> last_pub_pos(3, -1.0f);
  std::vector<float> last_pub_kp(3, -1.0f);
  int pub_count = 0;
  int py_sync_calls = 0;

  RtSchedulerConfig scfg;
  scfg.period_ns = 20000000LL;

  RtControlEngine engine(
      scfg,
      &fio,
      [&](const float* pos, const float*, const float*, const float* kp, const float*, int32_t dof) {
        if (dof == 3) {
          last_pub_pos.assign(pos, pos + 3);
          last_pub_kp.assign(kp, kp + 3);
          ++pub_count;
        }
      },
      [&](int32_t reason, double, float* out_pos, float* out_vel, float* out_tq,
          float* out_kp, float* out_kd, int32_t dof, int32_t* out_sid, int64_t* out_p) -> int32_t {
        ++py_sync_calls;
        *out_p = 20000000LL;
        if (reason == kRtSyncPythonStateFallback && dof == 3) {
          for (int i = 0; i < 3; ++i) {
            out_pos[i] = 0.77f;
            out_kp[i] = 33.0f;
            out_kd[i] = 1.5f;
            out_vel[i] = 0.0f;
            out_tq[i] = 0.0f;
          }
          *out_sid = 99;
          return 1;
        }
        *out_sid = 20;
        return 0;
      });

  if (!engine.configure_robot(3, true, 0.5 /* 0.5s IMU timeout */, 25.0f, 3.0f, 20, 10, false)) {
    return false;
  }

  // Register native FixedPose state (slot 0) and Python fallback state (slot 1).
  NativeStateSpec fixed_spec;
  fixed_spec.state_id = 11;
  fixed_spec.kind = NativeStateKind::kFixedPose;
  fixed_spec.mapper.configure_gather(3, {0, 1, 2});
  fixed_spec.mapper.configure_scatter(3, 3, {0, 1, 2}, {0, 1, 2}, {}, {}, {}, {});
  fixed_spec.fixed_pos = {0.5f, -0.5f, 0.25f};
  fixed_spec.fixed_kp = {100.0f, 100.0f, 100.0f};
  fixed_spec.fixed_kd = {4.0f, 4.0f, 4.0f};
  const int32_t slot_fixed = engine.register_or_update_state(fixed_spec);

  NativeStateSpec py_spec;
  py_spec.state_id = 99;
  py_spec.kind = NativeStateKind::kPythonFallback;
  const int32_t slot_py = engine.register_or_update_state(py_spec);

  NativeActivePlan plan;
  plan.generation = 1;
  plan.startup_complete = true;
  plan.active_state_slot = slot_fixed;
  engine.commit_plan(plan);

  // Run 5 steady-state 50 Hz ticks -> 0 Python callbacks (pure C++ 0-GIL)!
  for (int i = 0; i < 5; ++i) {
    (void)fio.update_imu(
        0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 9.81,
        RtMonotonicNowNs(), RtMonotonicNowNs(), RtMonotonicNowNs());
    const auto out = engine.step_once(20000000LL);
    if (!out.active || out.state_id != 11) return false;
  }
  if (py_sync_calls != 0 || pub_count != 5 || std::fabs(last_pub_pos[0] - 0.5f) > 1e-6f) {
    return false;
  }

  // Switch to 3rd-party custom Python Mod state -> invokes fallback callback seamlessly!
  plan.generation = 2;
  plan.active_state_slot = slot_py;
  engine.commit_plan(plan);
  (void)fio.update_imu(
      0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 9.81,
      RtMonotonicNowNs(), RtMonotonicNowNs(), RtMonotonicNowNs());
  const auto py_out = engine.step_once(20000000LL);
  if (py_out.state_id != 99 || py_sync_calls != 1 ||
      std::fabs(last_pub_pos[0] - 0.77f) > 1e-6f) {
    return false;
  }

  // Simulate stale IMU (> 0.5s old) -> C++ hardware watchdog immediately latches protection!
  (void)fio.update_imu(
      0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 9.81,
      1000, 1000, RtMonotonicNowNs() - 600000000LL);
  const auto wd_out = engine.step_once(20000000LL);
  if (wd_out.state_id != 20 || std::fabs(last_pub_kp[0] - 25.0f) > 1e-6f ||
      std::fabs(last_pub_pos[0] - 0.1f) > 1e-6f || py_sync_calls != 1 || pub_count != 7) {
    return false;
  }
  // The latch must keep publishing the captured pose without entering Python,
  // even when a later override and fresh sensor packets arrive.
  fio.update_joints({"j0", "j1", "j2"}, {1.0, 2.0, 3.0}, {0., 0., 0.}, 2000);
  fio.submit_motor_override({"j0"}, {2.f}, {5.f}, {3.f}, {}, {}, RtMonotonicNowNs());
  fio.update_imu(0, 0, 0, 1, 0, 0, 0, 0, 0, 9.81, 0, 0, RtMonotonicNowNs());
  engine.request_sync();
  engine.step_once(20000000LL);
  if (pub_count != 8 || py_sync_calls != 1 || std::fabs(last_pub_pos[0] - 0.1f) > 1e-6f) {
    return false;
  }

  return true;
}

bool check_dlopen_dual_backends_and_c_api() {
#ifndef FAKE_BACKEND_LIB_PATH
  return true;
#else
  const char* fake_lib = FAKE_BACKEND_LIB_PATH;
  auto write_spec = [](const std::string& path, const std::string& body) {
    std::ofstream ofs(path, std::ios::binary | std::ios::trunc);
    ofs << body;
    ofs.close();
  };

  // 1. 29-DOF Normal policy via both ONNX C API and RKNN C API -> bit-identical output!
  const std::string normal_spec_path = "/tmp/bxi_test_normal_29.spec";
  write_spec(normal_spec_path, "IN obs 1 96\nOUT actions 1 29\n");

  std::vector<float> def_pos(29, 0.05f);
  std::vector<float> kp(29, 80.0f);
  std::vector<float> kd(29, 3.0f);
  std::vector<float> scale(29, 0.25f);
  char err[256]{};

  BxiRtPolicyHandle* pol_ort = bxi_rt_policy_create_normal(
      BXI_RT_BACKEND_ONNX,
      normal_spec_path.c_str(),
      fake_lib,
      1,
      0,
      29,
      def_pos.data(),
      kp.data(),
      kd.data(),
      scale.data(),
      err,
      sizeof(err));
  if (pol_ort == nullptr) {
    std::cerr << "pol_ort create failed: " << err << "\n";
    return false;
  }

  BxiRtPolicyHandle* pol_rknn = bxi_rt_policy_create_normal(
      BXI_RT_BACKEND_RKNN,
      normal_spec_path.c_str(),
      fake_lib,
      1,
      1,
      29,
      def_pos.data(),
      kp.data(),
      kd.data(),
      scale.data(),
      err,
      sizeof(err));
  if (pol_rknn == nullptr) {
    std::cerr << "pol_rknn create failed: " << err << "\n";
    bxi_rt_policy_destroy(pol_ort);
    return false;
  }

  std::vector<float> q(29, 0.12f);
  std::vector<float> dq(29, -0.03f);
  const double quat_wxyz[4]{0.99, 0.02, -0.03, 0.04};  // non-unit norm preserved verbatim
  const double omega[3]{0.1, -0.2, 0.05};
  const float cmd_vel[3]{0.6f, -0.1f, 0.2f};

  bxi_rt_policy_reset(pol_ort, q.data(), dq.data(), quat_wxyz, omega, cmd_vel);
  bxi_rt_policy_reset(pol_rknn, q.data(), dq.data(), quat_wxyz, omega, cmd_vel);

  std::vector<float> out_ort(29, 0.0f);
  std::vector<float> out_rknn(29, 0.0f);
  float vel_ort[3]{};
  float vel_rknn[3]{};

  for (int step = 0; step < 5; ++step) {
    q[0] += 0.01f * static_cast<float>(step);
    if (!bxi_rt_policy_step(
            pol_ort, q.data(), dq.data(), quat_wxyz, omega, cmd_vel, nullptr,
            0.02, 1, 1, out_ort.data(), vel_ort, err, sizeof(err))) {
      std::cerr << "pol_ort step failed: " << err << "\n";
      return false;
    }
    if (!bxi_rt_policy_step(
            pol_rknn, q.data(), dq.data(), quat_wxyz, omega, cmd_vel, nullptr,
            0.02, 1, 1, out_rknn.data(), vel_rknn, err, sizeof(err))) {
      std::cerr << "pol_rknn step failed: " << err << "\n";
      return false;
    }
    for (size_t j = 0; j < 29; ++j) {
      if (std::fabs(out_ort[j] - out_rknn[j]) > 1e-6f) {
        std::cerr << "ONNX vs RKNN mismatch at joint " << j << "\n";
        return false;
      }
    }
  }
  bxi_rt_policy_destroy(pol_ort);
  bxi_rt_policy_destroy(pol_rknn);
  std::remove(normal_spec_path.c_str());

  // 2. 1020D AMP policy (29 joints + 6 gait phase + 3 estimated_vel output) via RKNN
  const std::string amp_spec_path = "/tmp/bxi_test_amp_1020.spec";
  write_spec(amp_spec_path, "IN obs 1 1020\nOUT actions 1 32\n");
  BxiRtPolicyHandle* pol_amp = bxi_rt_policy_create_amp(
      BXI_RT_BACKEND_RKNN,
      amp_spec_path.c_str(),
      fake_lib,
      1,
      3,
      29,
      def_pos.data(),
      kp.data(),
      kd.data(),
      scale.data(),
      nullptr,
      0,
      err,
      sizeof(err));
  if (pol_amp == nullptr) {
    std::cerr << "pol_amp create failed: " << err << "\n";
    return false;
  }
  bxi_rt_policy_reset(pol_amp, q.data(), dq.data(), quat_wxyz, omega, cmd_vel);
  if (!bxi_rt_policy_step(
          pol_amp, q.data(), dq.data(), quat_wxyz, omega, cmd_vel, nullptr,
          0.02, 1, 1, out_rknn.data(), vel_rknn, err, sizeof(err))) {
    std::cerr << "pol_amp step failed: " << err << "\n";
    return false;
  }
  bxi_rt_policy_destroy(pol_amp);
  std::remove(amp_spec_path.c_str());

  // 3. 29-DOF BeyondMimic Legacy (157D with gravity) & History V2/V3 (reference_residual,
  //    RKNN actions-only without ONNX CPU sidecar!)
  const std::string bm_leg_path = "/tmp/bxi_test_bm_legacy_157.spec";
  write_spec(bm_leg_path, "IN obs 1 157\nIN time_step 1 1\nOUT actions 1 29\n");

  std::vector<float> m_quat(20 * 4, 0.0f);
  for (int f = 0; f < 20; ++f) m_quat[f * 4] = 1.0f;
  std::vector<float> m_pos(20 * 29, 0.22f);
  std::vector<float> m_vel(20 * 29, 0.01f);

  BxiRtMotionCConfig leg_cfg{};
  leg_cfg.is_history_mode = 0;
  leg_cfg.include_gravity = 1;
  leg_cfg.reference_residual = 0;
  leg_cfg.fixed_pos = 1;
  leg_cfg.start_frame = 0;
  leg_cfg.num_frames = 20;
  leg_cfg.dof = 29;

  BxiRtPolicyHandle* pol_bm_leg = bxi_rt_policy_create_motion(
      BXI_RT_BACKEND_ONNX,
      bm_leg_path.c_str(),
      fake_lib,
      1,
      0,
      &leg_cfg,
      def_pos.data(),
      kp.data(),
      kd.data(),
      scale.data(),
      m_quat.data(),
      m_pos.data(),
      m_vel.data(),
      err,
      sizeof(err));
  if (pol_bm_leg == nullptr) {
    std::cerr << "pol_bm_leg create failed: " << err << "\n";
    return false;
  }
  bxi_rt_policy_reset(pol_bm_leg, q.data(), dq.data(), quat_wxyz, omega, nullptr);
  if (!bxi_rt_policy_step(
          pol_bm_leg, q.data(), dq.data(), quat_wxyz, omega, nullptr, nullptr,
          0.02, 1, 1, out_ort.data(), nullptr, err, sizeof(err))) {
    std::cerr << "pol_bm_leg step failed: " << err << "\n";
    return false;
  }
  bxi_rt_policy_destroy(pol_bm_leg);
  std::remove(bm_leg_path.c_str());

  // History V3 with reference_residual=1 on RKNN (no `joint_pos` output tensor -> sidecar-free!)
  // command_window_offsets = [-2, 0, 2] -> command dim = 3 * 29 * 2 = 174
  // features: command(1)=174, motion_anchor_ori_b(1)=6, projected_gravity(3)=9,
  //           base_ang_vel(3)=9, joint_pos(3)=87, joint_vel(3)=87, actions(3)=87
  // total obs = 174 + 6 + 9 + 9 + 87 + 87 + 87 = 459
  const std::string bm_hist_path = "/tmp/bxi_test_bm_hist_459.spec";
  write_spec(bm_hist_path, "IN obs 1 459\nOUT actions 1 29\n");

  const int32_t win_offs[3]{-2, 0, 2};
  const uint8_t feat_kinds[7]{0, 1, 2, 3, 5, 6, 7};
  const int32_t feat_lens[7]{1, 1, 3, 3, 3, 3, 3};

  BxiRtMotionCConfig hist_cfg{};
  hist_cfg.is_history_mode = 1;
  hist_cfg.include_gravity = 1;
  hist_cfg.reference_residual = 1;
  hist_cfg.fixed_pos = 0;
  hist_cfg.start_frame = 0;
  hist_cfg.num_frames = 20;
  hist_cfg.dof = 29;
  hist_cfg.num_window_offsets = 3;
  hist_cfg.window_offsets = win_offs;
  hist_cfg.num_features = 7;
  hist_cfg.feature_kinds = feat_kinds;
  hist_cfg.feature_history_lengths = feat_lens;

  BxiRtPolicyHandle* pol_bm_rknn = bxi_rt_policy_create_motion(
      BXI_RT_BACKEND_RKNN,
      bm_hist_path.c_str(),
      fake_lib,
      1,
      1,
      &hist_cfg,
      def_pos.data(),
      kp.data(),
      kd.data(),
      scale.data(),
      m_quat.data(),
      m_pos.data(),
      m_vel.data(),
      err,
      sizeof(err));
  if (pol_bm_rknn == nullptr) {
    std::cerr << "pol_bm_rknn create failed: " << err << "\n";
    return false;
  }
  bxi_rt_policy_reset(pol_bm_rknn, q.data(), dq.data(), quat_wxyz, omega, nullptr);
  for (int step = 0; step < 4; ++step) {
    if (!bxi_rt_policy_step(
            pol_bm_rknn, q.data(), dq.data(), quat_wxyz, omega, nullptr, nullptr,
            0.02, 1, 1, out_rknn.data(), nullptr, err, sizeof(err))) {
      std::cerr << "pol_bm_rknn step failed: " << err << "\n";
      return false;
    }
  }
  bxi_rt_policy_destroy(pol_bm_rknn);
  std::remove(bm_hist_path.c_str());
  return true;
#endif
}

bool run_all_checks() {
  if (!check_fast_io_state_and_raw_passthrough()) {
    std::cerr << "check_fast_io_state_and_raw_passthrough failed\n";
    return false;
  }
  if (!check_wait_free_triple_buffer_concurrency()) {
    std::cerr << "check_wait_free_triple_buffer_concurrency failed\n";
    return false;
  }
  if (!check_rt_scheduler_and_non_rt_degradation()) {
    std::cerr << "check_rt_scheduler_and_non_rt_degradation failed\n";
    return false;
  }
  if (!check_exact_50hz_cursor_and_override_and_engine()) {
    std::cerr << "check_exact_50hz_cursor_and_override_and_engine failed\n";
    return false;
  }
  if (!check_dlopen_dual_backends_and_c_api()) {
    std::cerr << "check_dlopen_dual_backends_and_c_api failed\n";
    return false;
  }
  return true;
}

}  // namespace

#ifdef USE_GTEST
namespace {
using namespace bxi_elf3_fast_io;

TEST(FastIoRtSuite, TimingWindowWrapAndConcurrentReset) {
  RtScheduler sched({}, nullptr);
  for (int i = 0; i < 4097; ++i) {
    sched.record_external_cycle(42, 20000000, 0, i == 0 ? 9000000 : 1000000, 20000000, 0, 0);
  }
  RtTimingSnapshot snapshot;
  sched.get_timing_snapshot(&snapshot, true);
  EXPECT_EQ(snapshot.window_cycles, 4097u);
  EXPECT_EQ(snapshot.window_budget_overruns, 1u);
  EXPECT_DOUBLE_EQ(snapshot.cycle_ms.max, 1.0);
  sched.get_timing_snapshot(&snapshot, false);
  EXPECT_EQ(snapshot.window_cycles, 0u);
  EXPECT_EQ(snapshot.total_cycles, 4097u);

  std::atomic<bool> done{false};
  std::thread writer([&]() {
    for (int i = 0; i < 25000; ++i) {
      sched.record_external_cycle(42, 20000000, 0, 1000000, 20000000, 0, 1);
    }
    done.store(true);
  });
  uint64_t count = 0;
  do {
    sched.get_timing_snapshot(&snapshot, true);
    count += snapshot.window_cycles;
    EXPECT_EQ(snapshot.window_cycles, snapshot.window_skipped_periods);
  } while (!done.load());
  writer.join();
  sched.get_timing_snapshot(&snapshot, true);
  EXPECT_EQ(count + snapshot.window_cycles, 25000u);
  EXPECT_EQ(snapshot.total_cycles, 29097u);
}

TEST(FastIoRtSuite, SnapshotCannotBeOverwrittenDuringCopy) {
  struct Pair {
    int a = 0;
    int b = 0;
    std::function<void()> between_fields;
    Pair& operator=(const Pair& other) {
      a = other.a;
      if (between_fields) between_fields();
      b = other.b;
      return *this;
    }
  };
  LatestSnapshotBuffer<Pair, 16> snapshots;
  snapshots.publish(Pair{1, 1, {}});
  Pair result;
  int id = 1;
  result.between_fields = [&]() {
    // Deterministic interleaving, equivalent to a preemption lasting 16 messages.
    for (int i = 0; i < 16; ++i) {
      ++id;
      snapshots.publish(Pair{id, id, {}});
    }
  };
  uint64_t seq = 0;
  ASSERT_TRUE(snapshots.read(&result, &seq));
  EXPECT_EQ(seq, 1u);
  EXPECT_EQ(result.a, 1);
  EXPECT_EQ(result.b, 1);
  EXPECT_EQ(snapshots.sequence(), 17u);
}

TEST(FastIoRtSuite, EdgeOwnerSeesFirstPressAndShortPulses) {
  FastIoState io;
  std::vector<int> edges;
  int published = 0;
  RtControlEngine engine({}, &io, [&](auto...) { ++published; },
      [&](int32_t reason, auto...) {
        EXPECT_EQ(reason, kRtSyncRemoteButtonEdge);
        MotionCommandSample packet{};
        while (io.pop_motion_command_edge(&packet)) edges.push_back(packet.slots[2]);
        return 0;
      });
  ASSERT_TRUE(engine.configure_robot(1, false, 1, 20, 1, 42, 1, false));
  NativeStateSpec source;
  source.state_id = 1;
  source.kind = NativeStateKind::kZeroTorque;
  NativeActivePlan plan;
  plan.generation = 1;
  plan.startup_complete = true;
  plan.active_state_slot = engine.register_or_update_state(source);
  engine.commit_plan(plan);
  MotionCommandSample packet{};
  for (const auto value : {1, 1, 0, 1, 0}) {
    packet.slots[2] = value;
    io.update_motion_command(packet);
  }
  EXPECT_TRUE(engine.step_once(20000000).active);
  EXPECT_EQ(edges, (std::vector<int>{1, 0, 1, 0}));
  packet.vel_des[0] = 0.7f;
  io.update_motion_command(packet);
  EXPECT_FALSE(io.has_motion_command_edge());
  EXPECT_TRUE(engine.step_once(20000000).active);
  EXPECT_EQ(published, 2);
  MotionCommandSample latest{};
  ASSERT_TRUE(io.snapshot_motion_command(&latest));
  EXPECT_FLOAT_EQ(latest.vel_des[0], 0.7f);
}

class CountingPolicy final : public RtPolicyKernel {
 public:
  explicit CountingPolicy(float pos = 1.f) {
    target_pos_ = {pos};
    kp_ = {10.f};
    kd_ = {1.f};
  }
  void reset(const RtObservationInput&) noexcept override {}
  bool step(const RtObservationInput&, double, bool advance, bool,
            std::string*) noexcept override {
    if (advance) ++advanced;
    ++calls;
    return !fail;
  }
  int calls = 0;
  int advanced = 0;
  bool fail = false;
};

TEST(FastIoRtSuite, BlendSamplesOnceAndPropagatesInferenceFailure) {
  int published = 0, completed = 0;
  RtControlEngine engine({}, nullptr, [&](auto...) { ++published; },
      [&](int32_t reason, auto...) {
        EXPECT_EQ(reason, kRtSyncTransitionFinished);
        ++completed;
        return 0;
      });
  ASSERT_TRUE(engine.configure_robot(1, false, 1, 20, 1, 42, 1, false));
  auto first = std::make_shared<CountingPolicy>();
  auto second = std::make_shared<CountingPolicy>();
  auto add = [&](int id, const std::shared_ptr<CountingPolicy>& policy) {
    NativeStateSpec state;
    state.state_id = id;
    state.kind = NativeStateKind::kSinglePolicy;
    state.primary_policy_id = engine.register_policy(policy);
    state.mapper.configure_gather(1, {0});
    state.mapper.configure_scatter(1, 1, {0}, {0}, {}, {}, {}, {});
    return engine.register_or_update_state(state);
  };
  NativeActivePlan plan;
  plan.generation = 1;
  plan.startup_complete = true;
  plan.in_transition = true;
  plan.active_state_slot = plan.from_state_slot = add(3, first);
  plan.to_state_slot = add(4, second);
  NativeTransitionStepSpec blend;
  blend.type = NativeTransitionStepType::kRunningBlend;
  blend.duration_sec = 0.30;
  blend.advance_to = false;
  plan.transition_steps.push_back(blend);
  engine.commit_plan(plan);
  for (int i = 0; i < 15; ++i) EXPECT_TRUE(engine.step_once(20000000).active);
  EXPECT_EQ(first->advanced, 15);
  EXPECT_EQ(second->calls, 15);
  EXPECT_EQ(second->advanced, 0);
  EXPECT_EQ(completed, 1);
  EXPECT_EQ(published, 15);
  second->fail = true;
  EXPECT_THROW(engine.step_once(20000000), std::runtime_error);
  EXPECT_EQ(published, 15);
  plan.generation++;
  engine.commit_plan(plan);
  EXPECT_THROW(engine.step_once(20000000), std::runtime_error);
  EXPECT_EQ(published, 15);
}

TEST(FastIoRtSuite, MotorOverrideTimeoutBlendAndReviewFixes) {
  // 1. NativeMotorOverride validation, active override, timeout & linear release blend.
  FastIoState io;
  std::string err;
  EXPECT_EQ(
      io.submit_motor_override({"j0"}, {4.f}, {80.f}, {8.f}, {}, {}, 100, &err),
      0);  // layout not ready yet
  ASSERT_TRUE(io.update_joints({"j0"}, {0.0}, {0.0}, {}, 100));
  EXPECT_EQ(
      io.submit_motor_override({"bad"}, {4.f}, {80.f}, {8.f}, {}, {}, 100, &err),
      -1);
  EXPECT_FALSE(err.empty());
  err.clear();
  EXPECT_EQ(
      io.submit_motor_override({"j0"}, {4.f}, {-1.f}, {8.f}, {}, {}, 100, &err),
      -1);
  EXPECT_FALSE(err.empty());

  io.motor_override().configure(0.20, 0.20);
  ASSERT_EQ(
      io.submit_motor_override(
          {"j0"}, {4.0f}, {80.0f}, {8.0f}, {}, {}, 1000000000LL, &err),
      1);
  auto check_override_at = [&](int64_t mono_ns, float exp_pos, float exp_kp, float exp_kd) {
    float pos = 0.0f, vel = 0.0f, tq = 0.0f, kp = 10.0f, kd = 2.0f;
    io.motor_override().apply_in_place(&pos, &vel, &tq, &kp, &kd, 1, mono_ns, true);
    EXPECT_NEAR(pos, exp_pos, 1e-5f);
    EXPECT_NEAR(kp, exp_kp, 1e-4f);
    EXPECT_NEAR(kd, exp_kd, 1e-5f);
  };
  check_override_at(1100000000LL, 4.0f, 80.0f, 8.0f);  // within 0.2s timeout
  check_override_at(1250000000LL, 4.0f, 80.0f, 8.0f);  // timeout onset -> blend alpha=0
  check_override_at(1350000000LL, 2.0f, 45.0f, 5.0f);  // +0.1s into 0.2s release -> 50%
  check_override_at(1460000000LL, 0.0f, 10.0f, 2.0f);  // release completed -> base cmd

  // 2. Review #1: dual_running_blend (advance_to=true) into kNormalWalkStand preserves
  // standing sub-policy activation without step jump back to walk_pol on completion.
  float last_pos = 0.0f, last_kd = 0.0f;
  RtControlEngine blend_engine(
      {},
      nullptr,
      [&](const float* pos, const float*, const float*, const float*, const float* kd, int32_t) {
        last_pos = pos[0];
        last_kd = kd[0];
      },
      [&](int32_t, auto...) { return 0; });
  ASSERT_TRUE(blend_engine.configure_robot(1, false, 1.0, 20.f, 2.f, 99, 1, false));
  auto walk_pol = std::make_shared<CountingPolicy>(1.0f);
  auto stand_pol = std::make_shared<CountingPolicy>(5.0f);
  const int32_t walk_id = blend_engine.register_policy(walk_pol);
  const int32_t stand_id = blend_engine.register_policy(stand_pol);

  NativeStateSpec run_spec;
  run_spec.state_id = 10;
  run_spec.kind = NativeStateKind::kSinglePolicy;
  run_spec.primary_policy_id = walk_id;
  run_spec.mapper.configure_gather(1, {0});
  run_spec.mapper.configure_scatter(1, 1, {0}, {0}, {}, {}, {}, {});
  const int32_t run_slot = blend_engine.register_or_update_state(run_spec);

  NativeStateSpec normal_spec;
  normal_spec.state_id = 11;
  normal_spec.kind = NativeStateKind::kNormalWalkStand;
  normal_spec.primary_policy_id = walk_id;
  normal_spec.secondary_policy_id = stand_id;
  normal_spec.mapper.configure_gather(1, {0});
  normal_spec.mapper.configure_scatter(1, 1, {0}, {0}, {}, {}, {}, {});
  const int32_t normal_slot = blend_engine.register_or_update_state(normal_spec);

  NativeActivePlan blend_plan;
  blend_plan.generation = 1;
  blend_plan.startup_complete = true;
  blend_plan.in_transition = true;
  blend_plan.active_state_slot = blend_plan.from_state_slot = run_slot;
  blend_plan.to_state_slot = normal_slot;
  NativeTransitionStepSpec dual_blend;
  dual_blend.type = NativeTransitionStepType::kRunningBlend;
  dual_blend.duration_sec = 0.80;  // 40 ticks: enough for 0.3s idle + 0.3s stand blend
  dual_blend.advance_to = true;
  blend_plan.transition_steps.push_back(dual_blend);
  blend_engine.commit_plan(blend_plan);

  for (int i = 0; i < 40; ++i) {
    ASSERT_TRUE(blend_engine.step_once(20000000).active);
  }
  EXPECT_NEAR(last_pos, 5.0f, 1e-5f);
  // Steady-state tick right after transition completion must keep stand_pol (5.0f)!
  ASSERT_TRUE(blend_engine.step_once(20000000).active);
  EXPECT_NEAR(last_pos, 5.0f, 1e-5f);

  // 3. Review #2 & #3: Transition from tilted safety-checked state to brake does not
  // trip zero-torque mid-transition; IMU timeout latch can be cleared via clear_imu_protection().
  FastIoState safety_io;
  ASSERT_TRUE(safety_io.update_joints({"j0"}, {0.5}, {0.0}, {}, 100));
  // 75 deg roll tilt (> 60 deg limit): qx = sin(37.5 deg), qw = cos(37.5 deg)
  const double qx_tilt = std::sin(37.5 * 3.141592653589793 / 180.0);
  const double qw_tilt = std::cos(37.5 * 3.141592653589793 / 180.0);
  const int64_t fresh_now = RtMonotonicNowNs();
  ASSERT_TRUE(safety_io.update_imu(
      qx_tilt, 0.0, 0.0, qw_tilt, 0.0, 0.0, 0.0, 0.0, 0.0, 9.8, 100, 100, fresh_now));

  bool orientation_tripped = false;
  RtControlEngine safety_engine(
      {},
      &safety_io,
      [&](const float* pos, const float*, const float*, const float*, const float* kd, int32_t) {
        last_pos = pos[0];
        last_kd = kd[0];
      },
      [&](int32_t reason, auto...) {
        if (reason == kRtSyncOrientationUnsafe) orientation_tripped = true;
        return 0;
      });
  ASSERT_TRUE(safety_engine.configure_robot(1, true, 0.15, 20.f, 2.f, 99, 1, false));

  NativeStateSpec zero_spec;
  zero_spec.state_id = 1;
  zero_spec.kind = NativeStateKind::kZeroTorque;
  safety_engine.register_or_update_state(zero_spec);

  NativeStateSpec prot_spec;
  prot_spec.state_id = 99;
  prot_spec.kind = NativeStateKind::kImuProtection;
  prot_spec.protection_kp = 20.f;
  prot_spec.protection_kd = 2.f;
  safety_engine.register_or_update_state(prot_spec);

  NativeStateSpec tilted_from;
  tilted_from.state_id = 20;
  tilted_from.kind = NativeStateKind::kSinglePolicy;
  tilted_from.primary_policy_id = safety_engine.register_policy(std::make_shared<CountingPolicy>(1.f));
  tilted_from.check_orientation_safety = true;
  tilted_from.mapper.configure_gather(1, {0});
  tilted_from.mapper.configure_scatter(1, 1, {0}, {0}, {}, {}, {}, {});
  const int32_t from_slot = safety_engine.register_or_update_state(tilted_from);

  NativeStateSpec brake_to;
  brake_to.state_id = 21;
  brake_to.kind = NativeStateKind::kFixedPose;
  brake_to.check_orientation_safety = false;
  brake_to.fixed_pos = {0.0f};
  brake_to.fixed_kp = {100.0f};
  brake_to.fixed_kd = {6.0f};
  brake_to.mapper.configure_scatter(1, 1, {0}, {0}, {}, {}, {}, {});
  const int32_t brake_slot = safety_engine.register_or_update_state(brake_to);

  NativeActivePlan brake_plan;
  brake_plan.generation = 1;
  brake_plan.startup_complete = true;
  brake_plan.in_transition = true;
  brake_plan.active_state_slot = brake_plan.from_state_slot = from_slot;
  brake_plan.to_state_slot = brake_slot;
  NativeTransitionStepSpec ramp;
  ramp.type = NativeTransitionStepType::kEntryGainRamp;
  ramp.duration_sec = 0.20;
  brake_plan.transition_steps.push_back(ramp);
  safety_engine.commit_plan(brake_plan);

  ASSERT_TRUE(safety_engine.step_once(20000000).active);
  EXPECT_FALSE(orientation_tripped);
  EXPECT_GT(last_kd, 0.0f);

  // Trigger IMU timeout latch with stale IMU timestamp, then unlock via clear_imu_protection().
  ASSERT_TRUE(safety_io.update_imu(
      0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 9.8,
      200, 200, RtMonotonicNowNs() - 500000000LL));
  NativeActivePlan steady_brake;
  steady_brake.generation = 2;
  steady_brake.startup_complete = true;
  steady_brake.in_transition = false;
  steady_brake.active_state_slot = brake_slot;
  safety_engine.commit_plan(steady_brake);
  ASSERT_TRUE(safety_engine.step_once(20000000).active);
  RtEngineTelemetry tel{};
  safety_engine.get_telemetry(&tel);
  EXPECT_TRUE(tel.imu_protection_latched);

  ASSERT_TRUE(safety_io.update_imu(
      0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 9.8,
      300, 300, RtMonotonicNowNs()));
  safety_engine.clear_imu_protection();
  steady_brake.generation = 3;
  safety_engine.commit_plan(steady_brake);
  ASSERT_TRUE(safety_engine.step_once(20000000).active);
  safety_engine.get_telemetry(&tel);
  EXPECT_FALSE(tel.imu_protection_latched);
  EXPECT_EQ(tel.active_state_id, 21);
}

}  // namespace

TEST(FastIoRtSuite, RawPassthroughWaitFreeSchedulerAndEngine) {
  EXPECT_TRUE(run_all_checks());
}

TEST(FastIoExtensionsSuite, MmGripperC99PackUnpackHoldAndLimits) {
  EXPECT_EQ(bxi_mm_gripper_abi_version(), BXI_MM_GRIPPER_ABI_VERSION);

  BxiMmGripperConfig cfg{};
  cfg.speed_mm_s = 120.0f;
  cfg.acceleration_mm_s2 = 600.0f;
  cfg.kp = 3.2f;
  cfg.kd = 0.45f;
  cfg.velocity_limit_mm_s = 400.0f;
  cfg.force_limit_n = 50.0f;

  BxiMmGripperState st{};
  ASSERT_EQ(bxi_mm_gripper_init(&st, 70.0f, &cfg), 0);
  EXPECT_NEAR(st.position_mm, 70.0f, 1e-4f);
  EXPECT_NEAR(st.kp, 0.0f, 1e-5f);
  EXPECT_NEAR(st.kd, 0.45f, 1e-5f);

  uint8_t frame[8]{};
  // Smooth critically-damped follow toward 20mm (also ramps kp toward cfg.kp)
  for (int i = 0; i < 60; ++i) {
    ASSERT_EQ(bxi_mm_gripper_step(&st, 20.0f, 0.02f, 1, frame), 0);
  }
  EXPECT_NEAR(st.position_mm, 20.0f, 0.5f);
  EXPECT_NEAR(st.kp, 3.2f, 1e-2f);

  // Hold must freeze at measured position while preserving kp/kd (never drop to 0)
  const float kp_before_hold = st.kp;
  ASSERT_EQ(bxi_mm_gripper_hold(&st, 23.5f), 0);
  EXPECT_NEAR(st.position_mm, 23.5f, 1e-4f);
  EXPECT_NEAR(st.velocity_mm_s, 0.0f, 1e-5f);
  EXPECT_NEAR(st.kp, kp_before_hold, 1e-5f);
  EXPECT_NEAR(st.kd, 0.45f, 1e-5f);

  // Pack + feedback unpack with non-zero high-nibble status bits (0x21 -> status=2, id=1)
  uint8_t fb_raw[8]{};
  ASSERT_EQ(bxi_mm_gripper_pack(35.0f, 10.0f, 2.5f, 0.4f, 5.0f, 400.0f, 50.0f, frame), 0);
  // Synthesize MIT feedback frame: id=1, status=0x2, pos=32768 (mid 45mm), vel=2048 (0), force=2048 (0)
  fb_raw[0] = 0x21;
  fb_raw[1] = 0x80;
  fb_raw[2] = 0x00;
  fb_raw[3] = 0x80;
  fb_raw[4] = 0x08;
  fb_raw[5] = 0x00;
  fb_raw[6] = 102;  // -30 + 102 * 180 / 255 = 42.0 C
  fb_raw[7] = 110;  // -30 + 110 * 180 / 255 = 47.65 C
  BxiMmGripperFeedback fb{};
  ASSERT_EQ(bxi_mm_gripper_unpack_feedback(fb_raw, 400.0f, 50.0f, &fb), 0);
  EXPECT_EQ(fb.node_id, 1);
  EXPECT_EQ(fb.status_bits, 2);
  EXPECT_NEAR(fb.position_mm, 45.0f, 0.05f);
  EXPECT_NEAR(fb.velocity_mm_s, 0.0f, 0.2f);
  EXPECT_NEAR(fb.force_n, 0.0f, 0.1f);
  EXPECT_NEAR(fb.mos_temp_c, 42.0f, 0.1f);
  EXPECT_NEAR(fb.motor_temp_c, 47.65f, 0.1f);

  // Invalid node_id (low nibble != 1) and out-of-range pack must be rejected
  fb_raw[0] = 0x22;
  EXPECT_EQ(bxi_mm_gripper_unpack_feedback(fb_raw, 400.0f, 50.0f, &fb), -1);
  EXPECT_EQ(bxi_mm_gripper_pack(95.0f, 0.0f, 1.0f, 0.1f, 0.0f, 400.0f, 50.0f, frame), -1);
  EXPECT_EQ(bxi_mm_gripper_feedback_probe(400.0f, 50.0f, frame), 0);
}

class SonicDualOutMockSession final : public bxi_elf3_fast_io::RtInferenceSession {
 public:
  explicit SonicDualOutMockSession(bool emit_bad_fsq = false)
      : emit_bad_fsq_(emit_bad_fsq),
        in_names_{"obs_dict"},
        in_shapes_{{1, static_cast<int64_t>(bxi_elf3_fast_io::kSonicInputDim)}},
        out_names_{"action", "motion_token"},
        out_shapes_{{1, static_cast<int64_t>(bxi_elf3_fast_io::kSonicDof)},
                    {1, static_cast<int64_t>(bxi_elf3_fast_io::kSonicTokenDim)}} {}

  const char* backend_name() const noexcept override { return "sonic_mock"; }
  size_t input_count() const noexcept override { return 1; }
  size_t output_count() const noexcept override { return 2; }
  const std::string& input_name(size_t i) const override { return in_names_.at(i); }
  const std::string& output_name(size_t i) const override { return out_names_.at(i); }
  const std::vector<int64_t>& input_shape(size_t i) const override { return in_shapes_.at(i); }
  const std::vector<int64_t>& output_shape(size_t i) const override { return out_shapes_.at(i); }
  int find_input(const std::string& n) const noexcept override { return n == "obs_dict" ? 0 : -1; }
  int find_output(const std::string& n) const noexcept override {
    if (n == "action") return 0;
    if (n == "motion_token") return 1;
    return -1;
  }
  bool bind_buffers(
      const std::vector<bxi_elf3_fast_io::RtConstTensorView>& ins,
      const std::vector<bxi_elf3_fast_io::RtTensorView>& outs,
      std::string*) override {
    ins_ = ins;
    outs_ = outs;
    return ins_.size() == 1 && outs_.size() == 2;
  }
  bool run_bound(std::string*) noexcept override {
    const float* x = ins_[0].data;
    float* act = outs_[0].data;
    float* tok = outs_[1].data;
    for (size_t i = 0; i < bxi_elf3_fast_io::kSonicDof; ++i) {
      act[i] = 0.25f * x[0] + 0.01f * static_cast<float>(i);
    }
    for (size_t i = 0; i < bxi_elf3_fast_io::kSonicTokenDim; ++i) {
      const int level = static_cast<int>(i % 7) - 3;
      tok[i] = emit_bad_fsq_
                   ? (static_cast<float>(level) * bxi_elf3_fast_io::kSonicFsqStep + 0.015f)
                   : (static_cast<float>(level) * bxi_elf3_fast_io::kSonicFsqStep);
    }
    return true;
  }

 private:
  bool emit_bad_fsq_ = false;
  std::vector<std::string> in_names_;
  std::vector<std::vector<int64_t>> in_shapes_;
  std::vector<std::string> out_names_;
  std::vector<std::vector<int64_t>> out_shapes_;
  std::vector<bxi_elf3_fast_io::RtConstTensorView> ins_;
  std::vector<bxi_elf3_fast_io::RtTensorView> outs_;
};

TEST(FastIoExtensionsSuite, SonicPolicyKernelZeroGilAndEngineIntegration) {
  using namespace bxi_elf3_fast_io;
  const size_t dof = kSonicDof;
  std::vector<float> def_pos(dof, 0.1f), kp(dof, 80.0f), kd(dof, 2.5f), scale(dof, 0.5f);

  SonicReferenceFrame idle{};
  idle.term1_local[0] = 0.4f;
  for (size_t k = 0; k < kSonicWindow; ++k) idle.root_quat[k * 4] = 1.0f;
  idle.has_anchor_quat = 1;
  idle.anchor_quat[0] = 1.0f;
  idle.frame_index = 10;

  SonicKernelConfig cfg{};
  cfg.source_blend_seconds = 0.2;
  cfg.live_reference_timeout_s = 0.5;
  EXPECT_NEAR(cfg.action_clip, 20.0f, 1e-5f);
  EXPECT_NEAR(kSonicFsqStep, 0.0625f, 1e-6f);

  auto kernel = std::make_shared<SonicPolicyKernel>();
  std::string err;
  ASSERT_TRUE(kernel->init(
      std::make_unique<SonicDualOutMockSession>(false),
      cfg, def_pos, kp, kd, scale, idle, &err))
      << err;

  std::vector<float> q(dof, 0.0f), dq(dof, 0.0f);
  RtObservationInput obs{};
  obs.joint_pos = q.data();
  obs.joint_vel = dq.data();
  obs.quat_wxyz[0] = 1.0;

  kernel->reset(obs);
  ASSERT_TRUE(kernel->step(obs, 0.02, true, true, &err)) << err;
  SonicTelemetry tel{};
  kernel->get_telemetry(&tel);
  EXPECT_EQ(tel.source, SonicReferenceSource::kOfflineIdle);
  // Offline idle must NOT mark motion_token_valid=true (protects training labels)
  EXPECT_FALSE(tel.motion_token_valid);
  EXPECT_EQ(tel.active_frame_index, 10);
  // Check 6D identity rotation at [720..726) = [1, 0, 0, 1, 0, 0]
  EXPECT_NEAR(kernel->last_input_buffer()[kSonicTerm1Dim + 0], 1.0f, 1e-4f);
  EXPECT_NEAR(kernel->last_input_buffer()[kSonicTerm1Dim + 3], 1.0f, 1e-4f);

  // Push live reference -> transitions to kLive with blend active (token invalid during blend)
  SonicReferenceFrame live{};
  live.term1_local[0] = 2.0f;
  for (size_t k = 0; k < kSonicWindow; ++k) live.root_quat[k * 4] = 1.0f;
  live.head_joint_pos[0] = 0.15f;
  live.head_joint_pos[1] = -0.22f;
  live.frame_index = 42;
  live.received_mono_ns = RtMonotonicNowNs();
  kernel->push_live_reference(live);
  kernel->request_yaw_reset();

  ASSERT_TRUE(kernel->step(obs, 0.02, true, true, &err)) << err;
  kernel->get_telemetry(&tel);
  EXPECT_EQ(tel.source, SonicReferenceSource::kLive);
  EXPECT_TRUE(tel.source_blend_active);
  EXPECT_FALSE(tel.motion_token_valid);
  EXPECT_EQ(tel.active_frame_index, 42);
  EXPECT_NEAR(tel.head_joint_target[0], 0.15f, 1e-5f);
  EXPECT_NEAR(tel.head_joint_target[1], -0.22f, 1e-5f);

  // Zero-blend live kernel must mark motion_token_valid=true
  SonicKernelConfig noblend_cfg = cfg;
  noblend_cfg.source_blend_seconds = 0.0;
  auto live_kernel = std::make_shared<SonicPolicyKernel>();
  ASSERT_TRUE(live_kernel->init(
      std::make_unique<SonicDualOutMockSession>(false),
      noblend_cfg, def_pos, kp, kd, scale, idle, &err));
  live_kernel->reset(obs);
  live_kernel->push_live_reference(live);
  ASSERT_TRUE(live_kernel->step(obs, 0.02, true, true, &err)) << err;
  live_kernel->get_telemetry(&tel);
  EXPECT_EQ(tel.source, SonicReferenceSource::kLive);
  EXPECT_TRUE(tel.motion_token_valid);

  // Bad FSQ token must be rejected
  auto bad_kernel = std::make_shared<SonicPolicyKernel>();
  ASSERT_TRUE(bad_kernel->init(
      std::make_unique<SonicDualOutMockSession>(true),
      cfg, def_pos, kp, kd, scale, idle, &err));
  bad_kernel->reset(obs);
  EXPECT_FALSE(bad_kernel->step(obs, 0.02, true, true, &err));

  // Integrate SonicPolicyKernel directly into RtControlEngine (0-GIL path)
  FastIoState fio;
  std::vector<std::string> names(dof);
  std::vector<double> zeros(dof, 0.1);
  for (size_t i = 0; i < dof; ++i) names[i] = "j" + std::to_string(i);
  ASSERT_TRUE(fio.update_joints(names, zeros, std::vector<double>(dof, 0.0), {}, 100));
  ASSERT_TRUE(fio.update_imu(0, 0, 0, 1, 0, 0, 0, 0, 0, 9.8, 100, 100, RtMonotonicNowNs()));

  std::vector<float> published_pos(dof, 0.0f);
  RtControlEngine eng(
      {},
      &fio,
      [&](const float* pos, const float*, const float*, const float*, const float*, int32_t n) {
        std::memcpy(published_pos.data(), pos, static_cast<size_t>(n) * sizeof(float));
      },
      [&](int32_t, auto...) { return 0; });
  ASSERT_TRUE(eng.configure_robot(static_cast<int32_t>(dof), true, 1.0, 20.f, 2.f, 99, 1, false));
  const int32_t pid = eng.register_policy(kernel);
  NativeStateSpec spec;
  spec.state_id = 30;
  spec.kind = NativeStateKind::kSinglePolicy;
  spec.primary_policy_id = pid;
  std::vector<int32_t> id_map(dof);
  for (size_t i = 0; i < dof; ++i) id_map[i] = static_cast<int32_t>(i);
  spec.mapper.configure_gather(dof, id_map);
  spec.mapper.configure_scatter(dof, dof, id_map, id_map, {}, {}, {}, {});
  const int32_t slot = eng.register_or_update_state(spec);
  NativeActivePlan plan;
  plan.generation = 1;
  plan.startup_complete = true;
  plan.active_state_slot = slot;
  eng.commit_plan(plan);
  ASSERT_TRUE(eng.step_once(20000000).active);
  EXPECT_TRUE(std::isfinite(published_pos[0]));

#ifdef FAKE_BACKEND_LIB_PATH
  // End-to-end C API test via fake ONNX Runtime library
  const std::string spec_path = "/tmp/bxi_sonic_c_api_test.ortspec";
  {
    std::ofstream ofs(spec_path);
    ofs << "IN obs_dict 1 1770\nOUT action 1 29\n";
  }
  BxiRtSonicCConfig ccfg{};
  ccfg.yaw_bias_rad = 0.0;
  ccfg.live_reference_timeout_s = 0.5;
  ccfg.source_blend_seconds = 0.0;
  ccfg.action_clip = 100.0f;
  BxiRtSonicReferenceC cidle{};
  for (size_t k = 0; k < kSonicWindow; ++k) cidle.root_quat[k * 4] = 1.0f;
  cidle.frame_index = 7;
  char ebuf[256]{};
  BxiRtPolicyHandle* cpol = bxi_rt_policy_create_sonic(
      BXI_RT_BACKEND_ONNX, spec_path.c_str(), FAKE_BACKEND_LIB_PATH,
      2, 0, &ccfg, def_pos.data(), kp.data(), kd.data(), scale.data(),
      &cidle, ebuf, sizeof(ebuf));
  ASSERT_NE(cpol, nullptr) << ebuf;
  EXPECT_EQ(bxi_rt_policy_sonic_reset_yaw(cpol), 1);
  BxiRtSonicReferenceC clive = cidle;
  clive.frame_index = 88;
  clive.received_mono_ns = bxi_rt_monotonic_now_ns();
  EXPECT_EQ(bxi_rt_policy_sonic_push_reference(cpol, &clive), 1);
  std::vector<float> out_pos(dof, 0.0f);
  const double q_wxyz[4] = {1.0, 0.0, 0.0, 0.0};
  const double omega[3] = {0.0, 0.0, 0.0};
  const float cmd[3] = {0.0f, 0.0f, 0.0f};
  ASSERT_EQ(
      bxi_rt_policy_step(
          cpol, q.data(), dq.data(), q_wxyz, omega, cmd, nullptr,
          0.02, 1, 1, out_pos.data(), nullptr, ebuf, sizeof(ebuf)),
      1)
      << ebuf;
  BxiRtSonicTelemetryC ctel{};
  ASSERT_EQ(bxi_rt_policy_sonic_get_telemetry(cpol, &ctel), 1);
  EXPECT_EQ(ctel.active_frame_index, 88);
  EXPECT_EQ(ctel.source, static_cast<uint8_t>(SonicReferenceSource::kLive));
  bxi_rt_policy_destroy(cpol);
  std::remove(spec_path.c_str());
#endif
}

TEST(FastIoExtensionsSuite, PxreaPicoReaderJsonParseAndEventWakeup) {
  BxiPxreaReaderHandle* reader = bxi_pxrea_reader_create();
  ASSERT_NE(reader, nullptr);

  // Build realistic PXREADevStateJson payload with 24 body joints
  std::string body_joints;
  for (int i = 0; i < 24; ++i) {
    if (i > 0) body_joints += ",";
    body_joints += "{\"p\":\"" + std::to_string(0.1f * i) + ",0.2,0.3,0,0,0,1\"}";
  }
  const std::string json1 =
      "{\"timeStampNs\":123456789,"
      "\"Head\":{\"pose\":\"0.1,1.6,-0.2,0,0,0,1\"},"
      "\"Controller\":{"
      "\"left\":{\"pose\":\"-0.3,1.1,0.2,0,0,0,1\",\"trigger\":0.75,\"grip\":0.5,"
      "\"axisX\":-0.2,\"axisY\":0.4,\"primaryButton\":true,\"secondaryButton\":false,"
      "\"menuButton\":true,\"axisClick\":false},"
      "\"right\":{\"pose\":\"0.3,1.1,0.2,0,0,0,1\",\"trigger\":0.9,\"grip\":0.1,"
      "\"axisX\":0.5,\"axisY\":-0.6,\"primaryButton\":false,\"secondaryButton\":true,"
      "\"menuButton\":false,\"axisClick\":true}},"
      "\"Body\":{\"joints\":[" + body_joints + "]}}";

  ASSERT_EQ(bxi_pxrea_reader_feed_json(reader, json1.c_str(), 1000), 1);
  BxiPxreaPicoCSample s{};
  ASSERT_EQ(bxi_pxrea_reader_read_latest(reader, &s), 1);
  EXPECT_EQ(s.device_timestamp_ns, 123456789);
  EXPECT_EQ(s.sequence, 1u);
  EXPECT_EQ(s.head_available, 1);
  EXPECT_EQ(s.controller_available, 1);
  EXPECT_EQ(s.body_available, 1);
  EXPECT_NEAR(s.head_pose[1], 1.6f, 1e-4f);
  EXPECT_NEAR(s.left_ctrl.trigger, 0.75f, 1e-4f);
  EXPECT_EQ(s.left_ctrl.primary_button, 1);
  EXPECT_EQ(s.left_ctrl.menu_button, 1);
  EXPECT_NEAR(s.right_ctrl.trigger, 0.9f, 1e-4f);
  EXPECT_EQ(s.right_ctrl.secondary_button, 1);
  EXPECT_EQ(s.right_ctrl.axis_click, 1);
  EXPECT_NEAR(s.body_poses[23 * 7 + 0], 2.3f, 1e-3f);

  // Invalid JSON must fail cleanly without corrupting cached sample
  EXPECT_EQ(bxi_pxrea_reader_feed_json(reader, "{}", 2000), 0);

  // Event-driven wait_next from background thread (no busy-wait)
  const uint64_t prev_seq = s.sequence;
  std::thread producer([reader]() {
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
    const char* json2 =
        "{\"timeStampNs\":223456789,\"Controller\":{\"right\":{\"trigger\":0.33}}}";
    bxi_pxrea_reader_feed_json(reader, json2, 3000);
  });

  BxiPxreaPicoCSample s2{};
  ASSERT_EQ(bxi_pxrea_reader_wait_next(reader, prev_seq, 500, &s2), 1);
  producer.join();
  EXPECT_EQ(s2.sequence, prev_seq + 1);
  EXPECT_EQ(s2.device_timestamp_ns, 223456789);
  EXPECT_NEAR(s2.right_ctrl.trigger, 0.33f, 1e-4f);

  bxi_pxrea_reader_destroy(reader);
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
