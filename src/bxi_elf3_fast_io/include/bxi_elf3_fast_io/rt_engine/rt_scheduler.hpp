#ifndef BXI_ELF3_FAST_IO_RT_SCHEDULER_HPP_
#define BXI_ELF3_FAST_IO_RT_SCHEDULER_HPP_

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#ifdef __linux__
#include <pthread.h>
#else
#include <condition_variable>
#endif

#include "bxi_elf3_fast_io/rt_engine/rt_triple_buffer.hpp"

namespace bxi_elf3_fast_io {

int64_t RtMonotonicNowNs() noexcept;
int64_t RtWallNowNs() noexcept;

struct RtThreadScheduleResult {
  bool affinity_applied = true;
  bool policy_applied = true;
  bool degraded_to_other = false;
  int error_code = 0;
  std::string warning_message;
};

/**
 * Apply CPU affinity and SCHED_FIFO priority to the calling thread.
 * On non-RT / unprivileged kernels (EPERM / EINVAL / ENOSYS), gracefully falls
 * back to SCHED_OTHER without throwing or aborting.
 */
RtThreadScheduleResult ConfigureCurrentRtThread(
    const std::vector<int>& cpus,
    int realtime_priority,
    const char* thread_name = nullptr) noexcept;

struct RtCycleOutcome {
  int32_t state_id = 0;
  bool active = true;
  int64_t next_period_ns = 0;  // <= 0 keeps current period
};

struct RtPercentilesMs {
  double p50 = 0.0;
  double p95 = 0.0;
  double p99 = 0.0;
  double max = 0.0;
};

struct RtDeadlineMissEvent {
  int32_t state_id = 0;
  double period_ms = 0.0;
  double wake_late_ms = 0.0;
  double cycle_ms = 0.0;
  double finish_late_ms = 0.0;
  uint64_t count = 0;
};

struct RtTimingSnapshot {
  double period_ms = 20.0;
  double compute_budget_ms = 5.0;
  uint64_t window_cycles = 0;
  uint64_t window_budget_overruns = 0;
  uint64_t window_deadline_misses = 0;
  uint64_t window_skipped_periods = 0;
  uint64_t total_cycles = 0;
  uint64_t total_budget_overruns = 0;
  uint64_t total_deadline_misses = 0;
  uint64_t total_skipped_periods = 0;
  int32_t last_state_id = 0;
  bool has_last_miss = false;
  RtDeadlineMissEvent last_miss{};
  RtPercentilesMs wake_late_ms{};
  RtPercentilesMs cycle_ms{};
  RtPercentilesMs frame_interval_ms{};
  RtPercentilesMs finish_late_ms{};
};

struct RtSchedulerConfig {
  int64_t period_ns = 20000000LL;             // 50 Hz locked default
  int64_t compute_budget_ns = 5000000LL;      // 5 ms
  int64_t deadline_tolerance_ns = 1000000LL;  // 1 ms
  std::vector<int> cpu_affinity;
  int realtime_priority = 0;
  std::string thread_name = "bxi-control";
};

/**
 * Drift-free absolute-time CLOCK_MONOTONIC scheduler with pre-allocated
 * 4096-slot ring statistics (zero heap allocations on the 50 Hz hot path).
 */
class RtScheduler {
 public:
  static constexpr size_t kWindowCapacity = 4096;  // ~81.9s @ 50 Hz

  using CycleCallback = std::function<RtCycleOutcome(int64_t period_ns)>;
  using ScheduleWarningCallback =
      std::function<void(const RtThreadScheduleResult&)>;
  using FatalCallback = std::function<void(const std::string&)>;

  RtScheduler(
      RtSchedulerConfig config,
      CycleCallback cycle_cb,
      ScheduleWarningCallback warn_cb = nullptr,
      FatalCallback fatal_cb = nullptr);

  ~RtScheduler();

  RtScheduler(const RtScheduler&) = delete;
  RtScheduler& operator=(const RtScheduler&) = delete;

  bool start();
  void request_stop() noexcept;
  bool stop(double timeout_sec = 5.0);

  bool is_running() const noexcept {
    return running_.load(std::memory_order_acquire);
  }

  int64_t period_ns() const noexcept {
    return period_ns_.load(std::memory_order_acquire);
  }

  int64_t compute_budget_ns() const noexcept { return config_.compute_budget_ns; }

  int64_t next_wake_ns() const noexcept {
    return next_wake_ns_.load(std::memory_order_acquire);
  }

  bool maintenance_window_available(int64_t minimum_ns) const noexcept;
  int64_t maintenance_wait_ns(int64_t minimum_ns) const noexcept;

  /**
   * Synchronous absolute-time sleep helper usable either from the owned C++
   * thread or from the Python ControlScheduler wrapper (with GIL released).
   * Returns true when target_ns is reached, false if stop was requested.
   */
  bool wait_until_ns(int64_t target_ns) noexcept;

  /**
   * Record one completed active cycle into the pre-allocated C++ ring buffer.
   */
  void record_external_cycle(
      int32_t state_id,
      int64_t period_ns,
      int64_t wake_late_ns,
      int64_t cycle_ns,
      int64_t frame_interval_ns,
      int64_t finish_late_ns,
      int64_t skipped_periods) noexcept;

  void reset_window() noexcept;

  void get_timing_snapshot(RtTimingSnapshot* out, bool reset_win) noexcept;
  void get_status_snapshot(RtTimingSnapshot* out) const noexcept;

  bool pop_completion_miss(RtDeadlineMissEvent* out) noexcept {
    return miss_queue_.pop(out);
  }

  std::string fatal_error() const;

 private:
  void run_loop();
  static int64_t next_release_after(
      int64_t release_ns, int64_t finished_ns, int64_t period_ns) noexcept;
  static RtPercentilesMs compute_percentiles(
      const int64_t* data, size_t count, std::vector<double>* scratch);

  RtSchedulerConfig config_;
  CycleCallback cycle_cb_;
  ScheduleWarningCallback warn_cb_;
  FatalCallback fatal_cb_;

  std::atomic<int64_t> period_ns_;
  std::atomic<int64_t> next_wake_ns_{0};
  std::atomic<bool> stop_requested_{false};
  std::atomic<bool> running_{false};

#ifdef __linux__
  pthread_mutex_t sleep_mtx_{};
  pthread_cond_t sleep_cv_{};
  bool sync_initialized_ = false;
#else
  std::mutex sleep_mtx_;
  std::condition_variable sleep_cv_;
#endif

  struct TimingSample {
    uint64_t cycle;
    int64_t wake_ns, compute_ns, interval_ns, finish_ns;
  };
  // One producer owns totals_. Reader locks never enter record_external_cycle.
  RtTimingSnapshot totals_{};
  mutable TripleBuffer<RtTimingSnapshot> published_totals_;
  std::array<TripleBuffer<TimingSample>, kWindowCapacity> samples_{};
  mutable std::mutex stats_mtx_;
  RtTimingSnapshot window_start_{};
  std::string fatal_error_;
  std::mutex percentile_mtx_;
  std::vector<double> percentile_scratch_;

  SpscRingQueue<RtDeadlineMissEvent, 64> miss_queue_;
  std::thread thread_;
};

}  // namespace bxi_elf3_fast_io

#endif  // BXI_ELF3_FAST_IO_RT_SCHEDULER_HPP_
