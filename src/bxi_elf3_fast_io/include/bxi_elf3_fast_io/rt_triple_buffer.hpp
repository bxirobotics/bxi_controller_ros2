#ifndef BXI_ELF3_FAST_IO_RT_TRIPLE_BUFFER_HPP_
#define BXI_ELF3_FAST_IO_RT_TRIPLE_BUFFER_HPP_

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

namespace bxi_elf3_fast_io {

/**
 * Wait-free Single-Producer Single-Consumer (SPSC) Triple Buffer.
 *
 * Zero mutexes, zero spin loops. Safe against priority inversion and livelock
 * even if the writer is preempted mid-write by a SCHED_FIFO reader pinned to
 * the exact same CPU core on a non-RT Linux kernel.
 */
template <typename T>
class TripleBuffer {
 public:
  TripleBuffer() = default;

  explicit TripleBuffer(const T& initial)
      : slots_{initial, initial, initial} {}

  T& write_slot() noexcept { return slots_[back_idx_]; }

  void publish() noexcept {
    const uint8_t desired = static_cast<uint8_t>(back_idx_ | kNewBit);
    const uint8_t prev = shared_.exchange(desired, std::memory_order_acq_rel);
    back_idx_ = static_cast<uint8_t>(prev & kIdxMask);
  }

  void write(const T& value) noexcept {
    slots_[back_idx_] = value;
    publish();
  }

  bool has_new() const noexcept {
    return (shared_.load(std::memory_order_acquire) & kNewBit) != 0;
  }

  const T& read_latest(bool* out_updated = nullptr) noexcept {
    const uint8_t cur = shared_.load(std::memory_order_relaxed);
    if ((cur & kNewBit) != 0) {
      const uint8_t prev = shared_.exchange(front_idx_, std::memory_order_acq_rel);
      front_idx_ = static_cast<uint8_t>(prev & kIdxMask);
      if (out_updated != nullptr) {
        *out_updated = true;
      }
    } else if (out_updated != nullptr) {
      *out_updated = false;
    }
    return slots_[front_idx_];
  }

 private:
  static constexpr uint8_t kIdxMask = 0x03;
  static constexpr uint8_t kNewBit = 0x04;

  std::array<T, 3> slots_{};
  uint8_t back_idx_ = 0;
  uint8_t front_idx_ = 1;
  std::atomic<uint8_t> shared_{2};
};

/**
 * Single writer, multiple readers. A pinned slot cannot be overwritten, even
 * if a reader is descheduled for multiple laps. Both paths have bounded work.
 */
template <typename T, size_t NumSlots = 16>
class LatestSnapshotBuffer {
  static_assert(NumSlots >= 4 && (NumSlots & (NumSlots - 1)) == 0,
                "NumSlots must be a power of two >= 4");

  struct Slot {
    mutable std::atomic<int> users{0};  // -1 owns the write, >=0 counts readers
    uint64_t sequence = 0;
    T value{};
  };

 public:
  LatestSnapshotBuffer() = default;
  explicit LatestSnapshotBuffer(const T& initial) { publish(initial); }

  bool publish(const T& value) noexcept {
    const auto current = published_.load(std::memory_order_relaxed);
    for (size_t offset = 1; offset < NumSlots; ++offset) {
      const auto index = (current + offset) % NumSlots;
      Slot& slot = slots_[index];
      int expected = 0;
      if (!slot.users.compare_exchange_strong(expected, -1, std::memory_order_acquire)) {
        continue;
      }
      slot.value = value;
      slot.sequence = current / NumSlots + 1;
      slot.users.store(0, std::memory_order_release);
      published_.store(slot.sequence * NumSlots + index, std::memory_order_release);
      return true;
    }
    return false;  // All other slots are pinned. Keep the last complete sample.
  }

  uint64_t sequence() const noexcept {
    return published_.load(std::memory_order_acquire) / NumSlots;
  }

  bool read(T* out, uint64_t* out_seq = nullptr) const noexcept {
    if (!out) return false;
    for (size_t attempt = 0; attempt < NumSlots; ++attempt) {
      const auto token = published_.load(std::memory_order_acquire);
      if (token == 0) break;
      const auto& slot = slots_[token % NumSlots];
      int readers = slot.users.load(std::memory_order_relaxed);
      if (readers < 0 || !slot.users.compare_exchange_strong(
              readers, readers + 1, std::memory_order_acquire)) {
        continue;
      }
      // A writer may have reused this index before we acquired the pin.
      const bool valid = slot.sequence == token / NumSlots;
      if (valid) *out = slot.value;
      slot.users.fetch_sub(1, std::memory_order_release);
      if (valid) {
        if (out_seq) *out_seq = token / NumSlots;
        return true;
      }
    }
    if (out_seq) *out_seq = 0;
    return false;
  }

 private:
  std::array<Slot, NumSlots> slots_{};
  std::atomic<uint64_t> published_{0};  // sequence * NumSlots + index
};

/**
 * Fixed-capacity Wait-Free SPSC Ring Queue for edge events and telemetry.
 * Pre-allocated at startup; zero heap allocations on push/pop.
 */
template <typename T, size_t Capacity>
class SpscRingQueue {
  static_assert(Capacity >= 2 && (Capacity & (Capacity - 1)) == 0,
                "Capacity must be a power of two >= 2");

 public:
  bool push(const T& item) noexcept {
    const size_t head = head_.load(std::memory_order_relaxed);
    const size_t next = (head + 1) & kMask;
    if (next == tail_.load(std::memory_order_acquire)) {
      return false;  // Full
    }
    buffer_[head] = item;
    head_.store(next, std::memory_order_release);
    return true;
  }

  bool pop(T* out) noexcept {
    const size_t tail = tail_.load(std::memory_order_relaxed);
    if (tail == head_.load(std::memory_order_acquire)) {
      return false;  // Empty
    }
    if (out != nullptr) {
      *out = buffer_[tail];
    }
    tail_.store((tail + 1) & kMask, std::memory_order_release);
    return true;
  }

  void clear() noexcept {
    tail_.store(head_.load(std::memory_order_acquire), std::memory_order_release);
  }

  bool empty() const noexcept {
    return tail_.load(std::memory_order_acquire) ==
           head_.load(std::memory_order_acquire);
  }

 private:
  static constexpr size_t kMask = Capacity - 1;

  std::array<T, Capacity> buffer_{};
  std::atomic<size_t> head_{0};
  std::atomic<size_t> tail_{0};
};

}  // namespace bxi_elf3_fast_io

#endif  // BXI_ELF3_FAST_IO_RT_TRIPLE_BUFFER_HPP_
