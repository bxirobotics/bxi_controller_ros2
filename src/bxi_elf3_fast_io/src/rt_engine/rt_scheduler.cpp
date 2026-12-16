#include "bxi_elf3_fast_io/rt_engine/rt_scheduler.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <ctime>

#ifdef __linux__
#include <sched.h>
#include <fstream>
#endif

namespace bxi_elf3_fast_io {

int64_t RtMonotonicNowNs() noexcept {
#ifdef __linux__
  struct timespec ts {};
  if (clock_gettime(CLOCK_MONOTONIC, &ts) == 0) {
    return static_cast<int64_t>(ts.tv_sec) * 1000000000LL +
           static_cast<int64_t>(ts.tv_nsec);
  }
#endif
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

int64_t RtWallNowNs() noexcept {
#ifdef __linux__
  struct timespec ts {};
  if (clock_gettime(CLOCK_REALTIME, &ts) == 0) {
    return static_cast<int64_t>(ts.tv_sec) * 1000000000LL +
           static_cast<int64_t>(ts.tv_nsec);
  }
#endif
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::system_clock::now().time_since_epoch())
      .count();
}

RtThreadScheduleResult ConfigureCurrentRtThread(
    const std::vector<int>& cpus,
    int realtime_priority,
    const char* thread_name) noexcept {
  RtThreadScheduleResult res;
#ifdef __linux__
  if (thread_name != nullptr && thread_name[0] != '\0') {
    char truncated[16];
    std::strncpy(truncated, thread_name, sizeof(truncated) - 1);
    truncated[sizeof(truncated) - 1] = '\0';
    (void)pthread_setname_np(pthread_self(), truncated);
  }

  auto apply_affinity = [&]() {
    if (cpus.empty()) {
      return;
    }
    cpu_set_t set;
    CPU_ZERO(&set);
    int valid_count = 0;
    for (int cpu : cpus) {
      if (cpu >= 0 && cpu < CPU_SETSIZE) {
        CPU_SET(cpu, &set);
        ++valid_count;
      }
    }
    const int rc = valid_count > 0
        ? pthread_setaffinity_np(pthread_self(), sizeof(set), &set)
        : EINVAL;
    if (rc != 0) {
      res.affinity_applied = false;
      res.error_code = rc;
      res.warning_message = "CPU affinity unavailable: " + std::string(std::strerror(rc));
    }
  };

  if (realtime_priority <= 0) {
    struct sched_param sp {};
    sp.sched_priority = 0;
    (void)pthread_setschedparam(pthread_self(), SCHED_OTHER, &sp);
    apply_affinity();
    return res;
  }

  // Pin first so a newly promoted SCHED_FIFO thread never runs on unreserved cores.
  apply_affinity();

  int realtime = 0;
  std::ifstream("/sys/kernel/realtime") >> realtime;
  if (!res.affinity_applied || realtime != 1) {
    res.policy_applied = false;
    res.degraded_to_other = true;
    if (res.affinity_applied) res.warning_message = "PREEMPT_RT not detected";
    res.warning_message += ", using SCHED_OTHER";
    struct sched_param fallback {};
    (void)pthread_setschedparam(pthread_self(), SCHED_OTHER, &fallback);
    return res;
  }
  struct sched_param sp {};
  sp.sched_priority = std::min(99, std::max(1, realtime_priority));
  const int rc = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
  if (rc != 0) {
    // Graceful degradation on non-RT / unprivileged kernels (e.g. EPERM).
    res.policy_applied = false;
    res.degraded_to_other = true;
    res.error_code = rc;
    struct sched_param fallback_sp {};
    fallback_sp.sched_priority = 0;
    (void)pthread_setschedparam(pthread_self(), SCHED_OTHER, &fallback_sp);
    res.warning_message =
        std::string("SCHED_FIFO/") + std::to_string(sp.sched_priority) +
        " unavailable (errno=" + std::to_string(rc) + ": " +
        std::strerror(rc) + "), degraded to SCHED_OTHER";
  }
#else
  (void)cpus;
  (void)thread_name;
  if (realtime_priority > 0) {
    res.policy_applied = false;
    res.degraded_to_other = true;
    res.warning_message = "SCHED_FIFO unsupported on non-Linux platform";
  }
#endif
  return res;
}

RtScheduler::RtScheduler(
    RtSchedulerConfig config,
    CycleCallback cycle_cb,
    ScheduleWarningCallback warn_cb,
    FatalCallback fatal_cb)
    : config_(std::move(config)),
      cycle_cb_(std::move(cycle_cb)),
      warn_cb_(std::move(warn_cb)),
      fatal_cb_(std::move(fatal_cb)),
      period_ns_(config_.period_ns) {
  percentile_scratch_.reserve(kWindowCapacity);

#ifdef __linux__
  pthread_mutex_init(&sleep_mtx_, nullptr);
  pthread_condattr_t attr;
  pthread_condattr_init(&attr);
  pthread_condattr_setclock(&attr, CLOCK_MONOTONIC);
  pthread_cond_init(&sleep_cv_, &attr);
  pthread_condattr_destroy(&attr);
  sync_initialized_ = true;
#endif
}

RtScheduler::~RtScheduler() {
  (void)stop(2.0);
#ifdef __linux__
  if (sync_initialized_) {
    pthread_cond_destroy(&sleep_cv_);
    pthread_mutex_destroy(&sleep_mtx_);
    sync_initialized_ = false;
  }
#endif
}

bool RtScheduler::start() {
  if (running_.load(std::memory_order_acquire) || !cycle_cb_) {
    return false;
  }
  stop_requested_.store(false, std::memory_order_release);
  running_.store(true, std::memory_order_release);
  try {
    thread_ = std::thread(&RtScheduler::run_loop, this);
    return true;
  } catch (...) {
    running_.store(false, std::memory_order_release);
    return false;
  }
}

void RtScheduler::request_stop() noexcept {
  stop_requested_.store(true, std::memory_order_release);
#ifdef __linux__
  if (sync_initialized_) {
    pthread_mutex_lock(&sleep_mtx_);
    pthread_cond_broadcast(&sleep_cv_);
    pthread_mutex_unlock(&sleep_mtx_);
  }
#else
  {
    std::lock_guard<std::mutex> lock(sleep_mtx_);
  }
  sleep_cv_.notify_all();
#endif
}

bool RtScheduler::stop(double timeout_sec) {
  request_stop();
  if (thread_.joinable() && thread_.get_id() != std::this_thread::get_id()) {
    const int64_t deadline_ns =
        RtMonotonicNowNs() +
        static_cast<int64_t>(std::max(0.0, timeout_sec) * 1e9);
    while (running_.load(std::memory_order_acquire) &&
           RtMonotonicNowNs() < deadline_ns) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    if (running_.load(std::memory_order_acquire)) {
      return false;
    }
    thread_.join();
  }
  return true;
}

bool RtScheduler::maintenance_window_available(int64_t minimum_ns) const noexcept {
  const int64_t clamped_min = std::max<int64_t>(0, minimum_ns);
  const int64_t wake = next_wake_ns_.load(std::memory_order_acquire);
  return wake <= 0 || (RtMonotonicNowNs() + clamped_min < wake);
}

int64_t RtScheduler::maintenance_wait_ns(int64_t minimum_ns) const noexcept {
  const int64_t clamped_min = std::max<int64_t>(0, minimum_ns);
  const int64_t wake = next_wake_ns_.load(std::memory_order_acquire);
  if (wake <= 0) {
    return 0;
  }
  const int64_t now = RtMonotonicNowNs();
  if (now + clamped_min < wake) {
    return 0;
  }
  const int64_t wait = std::max<int64_t>(0, wake - now) + config_.compute_budget_ns;
  return std::max<int64_t>(2000000LL, wait);
}

bool RtScheduler::wait_until_ns(int64_t target_ns) noexcept {
  if (stop_requested_.load(std::memory_order_acquire)) {
    return false;
  }
  if (RtMonotonicNowNs() >= target_ns) {
    return true;
  }

#ifdef __linux__
  struct timespec abstime {};
  abstime.tv_sec = static_cast<time_t>(target_ns / 1000000000LL);
  abstime.tv_nsec = static_cast<long>(target_ns % 1000000000LL);

  pthread_mutex_lock(&sleep_mtx_);
  while (!stop_requested_.load(std::memory_order_acquire)) {
    if (RtMonotonicNowNs() >= target_ns) {
      pthread_mutex_unlock(&sleep_mtx_);
      return true;
    }
    // Backed by CLOCK_MONOTONIC high-resolution timer (POSIX standard, works
    // identically on generic non-RT and PREEMPT_RT Linux kernels, zero spin).
    const int rc = pthread_cond_timedwait(&sleep_cv_, &sleep_mtx_, &abstime);
    if (rc == ETIMEDOUT) {
      const bool stopped = stop_requested_.load(std::memory_order_acquire);
      pthread_mutex_unlock(&sleep_mtx_);
      return !stopped;
    }
  }
  pthread_mutex_unlock(&sleep_mtx_);
  return false;
#else
  std::unique_lock<std::mutex> lock(sleep_mtx_);
  while (!stop_requested_.load(std::memory_order_acquire)) {
    const int64_t rem = target_ns - RtMonotonicNowNs();
    if (rem <= 0) {
      return true;
    }
    sleep_cv_.wait_for(lock, std::chrono::nanoseconds(rem));
  }
  return false;
#endif
}

int64_t RtScheduler::next_release_after(
    int64_t release_ns, int64_t finished_ns, int64_t period_ns) noexcept {
  const int64_t next_rel = release_ns + period_ns;
  if (finished_ns <= next_rel) {
    return next_rel;
  }
  const int64_t skipped = (finished_ns - next_rel + period_ns - 1) / period_ns;
  return next_rel + skipped * period_ns;
}

void RtScheduler::record_external_cycle(
    int32_t state_id,
    int64_t cycle_period_ns,
    int64_t wake_late_ns,
    int64_t cycle_ns,
    int64_t frame_interval_ns,
    int64_t finish_late_ns,
    int64_t skipped_periods) noexcept {
  const bool budget_overrun = cycle_ns > config_.compute_budget_ns;
  const bool deadline_missed =
      wake_late_ns > config_.deadline_tolerance_ns ||
      finish_late_ns > config_.deadline_tolerance_ns;

  auto& totals = totals_;
  const auto slot = totals.total_cycles % kWindowCapacity;
  ++totals.total_cycles;
  samples_[slot].write(TimingSample{
      totals.total_cycles, wake_late_ns, cycle_ns, frame_interval_ns, finish_late_ns});
  totals.last_state_id = state_id;
  if (budget_overrun) ++totals.total_budget_overruns;
  if (skipped_periods > 0) {
    totals.total_skipped_periods += static_cast<uint64_t>(skipped_periods);
  }
  if (deadline_missed) {
    ++totals.total_deadline_misses;
    totals.has_last_miss = true;
    totals.last_miss = RtDeadlineMissEvent{
        state_id, cycle_period_ns / 1e6, wake_late_ns / 1e6, cycle_ns / 1e6,
        finish_late_ns / 1e6, totals.total_deadline_misses};
    if (finish_late_ns > config_.deadline_tolerance_ns) {
      (void)miss_queue_.push(totals.last_miss);
    }
  }
  published_totals_.write(totals);
}

void RtScheduler::reset_window() noexcept {
  std::lock_guard<std::mutex> lock(stats_mtx_);
  window_start_ = published_totals_.read_latest();
}

RtPercentilesMs RtScheduler::compute_percentiles(
    const int64_t* data, size_t count, std::vector<double>* scratch) {
  RtPercentilesMs out{};
  if (count == 0 || data == nullptr || scratch == nullptr) {
    return out;
  }
  scratch->resize(count);
  for (size_t i = 0; i < count; ++i) {
    (*scratch)[i] = static_cast<double>(data[i]) / 1e6;
  }
  std::sort(scratch->begin(), scratch->end());

  auto interp_pct = [&](double pct) -> double {
    if (count == 1) {
      return (*scratch)[0];
    }
    const double pos = (pct / 100.0) * static_cast<double>(count - 1);
    const size_t lo = static_cast<size_t>(std::floor(pos));
    const size_t hi = std::min(count - 1, lo + 1);
    const double frac = pos - static_cast<double>(lo);
    return (*scratch)[lo] * (1.0 - frac) + (*scratch)[hi] * frac;
  };

  out.p50 = interp_pct(50.0);
  out.p95 = interp_pct(95.0);
  out.p99 = interp_pct(99.0);
  out.max = (*scratch)[count - 1];
  return out;
}

void RtScheduler::get_timing_snapshot(RtTimingSnapshot* out, bool reset_win) noexcept {
  if (out == nullptr) {
    return;
  }
  std::lock_guard<std::mutex> reader(percentile_mtx_);
  {
    std::lock_guard<std::mutex> lock(stats_mtx_);
    *out = published_totals_.read_latest();
    out->window_cycles = out->total_cycles - window_start_.total_cycles;
    out->window_budget_overruns =
        out->total_budget_overruns - window_start_.total_budget_overruns;
    out->window_deadline_misses =
        out->total_deadline_misses - window_start_.total_deadline_misses;
    out->window_skipped_periods =
        out->total_skipped_periods - window_start_.total_skipped_periods;
    if (reset_win) window_start_ = *out;
  }
  out->period_ms = period_ns() / 1e6;
  out->compute_budget_ms = config_.compute_budget_ns / 1e6;

  std::array<int64_t, kWindowCapacity> wake, cycle, interval, finish;
  const auto count = std::min<uint64_t>(kWindowCapacity, out->window_cycles);
  size_t n = 0;
  for (auto i = out->total_cycles - count; i < out->total_cycles; ++i) {
    const auto& sample = samples_[i % kWindowCapacity].read_latest();
    // If the producer lapped this snapshot, never mix in the next window.
    if (sample.cycle != i + 1) continue;
    wake[n] = sample.wake_ns;
    cycle[n] = sample.compute_ns;
    interval[n] = sample.interval_ns;
    finish[n] = sample.finish_ns;
    ++n;
  }
  out->wake_late_ms = compute_percentiles(wake.data(), n, &percentile_scratch_);
  out->cycle_ms = compute_percentiles(cycle.data(), n, &percentile_scratch_);
  out->frame_interval_ms = compute_percentiles(interval.data(), n, &percentile_scratch_);
  out->finish_late_ms = compute_percentiles(finish.data(), n, &percentile_scratch_);
}

void RtScheduler::get_status_snapshot(RtTimingSnapshot* out) const noexcept {
  if (out == nullptr) {
    return;
  }
  std::lock_guard<std::mutex> lock(stats_mtx_);
  *out = published_totals_.read_latest();
  out->period_ms = period_ns() / 1e6;
  out->compute_budget_ms = config_.compute_budget_ns / 1e6;
}

std::string RtScheduler::fatal_error() const {
  std::lock_guard<std::mutex> lock(stats_mtx_);
  return fatal_error_;
}

void RtScheduler::run_loop() {
  const RtThreadScheduleResult sched_res = ConfigureCurrentRtThread(
      config_.cpu_affinity, config_.realtime_priority, config_.thread_name.c_str());
  if ((!sched_res.affinity_applied || !sched_res.policy_applied) && warn_cb_) {
    try {
      warn_cb_(sched_res);
    } catch (...) {
    }
  }

  int64_t release_ns = RtMonotonicNowNs();
  int64_t last_active_started_ns = -1;

  while (!stop_requested_.load(std::memory_order_acquire)) {
    const int64_t cycle_period_ns = period_ns_.load(std::memory_order_acquire);
    next_wake_ns_.store(release_ns, std::memory_order_release);
    if (!wait_until_ns(release_ns)) {
      break;
    }

    const int64_t wake_ns = RtMonotonicNowNs();
    RtCycleOutcome outcome{};
    try {
      outcome = cycle_cb_(cycle_period_ns);
    } catch (const std::exception& exc) {
      std::string msg = std::string("[RL] 控制周期执行异常，调度器已停止 err=") + exc.what();
      {
        std::lock_guard<std::mutex> lock(stats_mtx_);
        fatal_error_ = msg;
      }
      if (fatal_cb_) {
        try {
          fatal_cb_(msg);
        } catch (...) {
        }
      }
      stop_requested_.store(true, std::memory_order_release);
      break;
    } catch (...) {
      std::string msg = "[RL] 控制周期执行未知异常，调度器已停止";
      {
        std::lock_guard<std::mutex> lock(stats_mtx_);
        fatal_error_ = msg;
      }
      if (fatal_cb_) {
        try {
          fatal_cb_(msg);
        } catch (...) {
        }
      }
      stop_requested_.store(true, std::memory_order_release);
      break;
    }

    const int64_t finished_ns = RtMonotonicNowNs();
    int64_t next_period_ns = cycle_period_ns;
    if (outcome.next_period_ns > config_.compute_budget_ns) {
      next_period_ns = outcome.next_period_ns;
    }

    if (!outcome.active) {
      last_active_started_ns = -1;
      period_ns_.store(next_period_ns, std::memory_order_release);
      release_ns = next_release_after(release_ns, finished_ns, next_period_ns);
      continue;
    }

    if (last_active_started_ns < 0) {
      reset_window();
    }

    const int64_t wake_late_ns = std::max<int64_t>(0, wake_ns - release_ns);
    const int64_t cycle_ns = std::max<int64_t>(0, finished_ns - wake_ns);
    const int64_t frame_interval_ns =
        (last_active_started_ns >= 0)
            ? std::max<int64_t>(0, wake_ns - last_active_started_ns)
            : 0;
    last_active_started_ns = wake_ns;

    const int64_t deadline_ns = release_ns + cycle_period_ns;
    const int64_t finish_late_ns = std::max<int64_t>(0, finished_ns - deadline_ns);

    int64_t next_release_ns = deadline_ns;
    int64_t skipped_periods = 0;
    if (finished_ns >= next_release_ns + next_period_ns) {
      skipped_periods = (finished_ns - next_release_ns) / next_period_ns;
      next_release_ns += skipped_periods * next_period_ns;
    }

    record_external_cycle(
        outcome.state_id,
        cycle_period_ns,
        wake_late_ns,
        cycle_ns,
        frame_interval_ns,
        finish_late_ns,
        skipped_periods);

    period_ns_.store(next_period_ns, std::memory_order_release);
    release_ns = next_release_ns;
  }

  next_wake_ns_.store(0, std::memory_order_release);
  running_.store(false, std::memory_order_release);
}

}  // namespace bxi_elf3_fast_io
