#ifndef BXI_ELF3_FAST_IO_PXREA_PICO_READER_HPP_
#define BXI_ELF3_FAST_IO_PXREA_PICO_READER_HPP_

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <string>

#include "bxi_elf3_fast_io/rt_triple_buffer.hpp"

namespace bxi_elf3_fast_io {

constexpr size_t kPxreaBodyJointCount = 24;

struct PxreaControllerState {
  float pose[7]{0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f};  // x,y,z,qx,qy,qz,qw
  float trigger = 0.0f;
  float grip = 0.0f;
  float axis_x = 0.0f;
  float axis_y = 0.0f;
  uint8_t primary_button = 0;
  uint8_t secondary_button = 0;
  uint8_t menu_button = 0;
  uint8_t axis_click = 0;
};

struct PxreaPicoSample {
  int64_t device_timestamp_ns = 0;
  int64_t received_mono_ns = 0;
  uint64_t sequence = 0;
  uint8_t body_available = 0;
  uint8_t controller_available = 0;
  uint8_t head_available = 0;
  uint8_t reserved0 = 0;
  float head_pose[7]{0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f};
  float body_poses[kPxreaBodyJointCount * 7]{};
  PxreaControllerState left_ctrl{};
  PxreaControllerState right_ctrl{};
};

/**
 * Event-driven C++ PICO reader using official Apache-2.0 PXREARobotSDK C ABI
 * loaded dynamically via dlopen("libPXREARobotSDK.so").
 *
 * Eliminates Python 1us busy-wait polling completely: callbacks publish directly
 * into a lock-free TripleBuffer and signal a condition variable only when a new
 * device timestamp arrives.
 */
class PxreaPicoReader {
 public:
  PxreaPicoReader() = default;
  ~PxreaPicoReader();

  PxreaPicoReader(const PxreaPicoReader&) = delete;
  PxreaPicoReader& operator=(const PxreaPicoReader&) = delete;

  /* Dynamically load libPXREARobotSDK.so and call PXREAInit(). */
  bool open(const std::string& sdk_library_path, std::string* out_error = nullptr);
  void close() noexcept;

  bool is_open() const noexcept { return open_.load(std::memory_order_acquire); }
  bool is_connected() const noexcept { return server_connected_.load(std::memory_order_acquire); }

  /* Feed raw PXREADevStateJson::stateJson (used by SDK callback and offline tests). */
  bool feed_state_json(const char* json_str, int64_t received_mono_ns = 0) noexcept;

  /* Non-blocking lock-free snapshot of latest PICO sample. */
  PxreaPicoSample read_latest() const noexcept {
    PxreaPicoSample s{};
    (void)sample_buf_.read(&s);
    return s;
  }

  /* Event-driven wait (zero busy-wait) until sequence > last_sequence or timeout. */
  bool wait_for_next(
      uint64_t last_sequence,
      int timeout_ms,
      PxreaPicoSample* out_sample) noexcept;

  /* Send JSON control payload to paired headset if SDK is open. */
  bool send_control_json(const char* dev_id, const char* json_str) noexcept;

 private:
  static void SdkCallback(void* context, int type, int status, void* user_data) noexcept;
  void on_sdk_event(int type, int status, void* user_data) noexcept;

  void* dl_handle_ = nullptr;
  int (*fn_init_)(void*, void (*)(void*, int, int, void*), unsigned int) = nullptr;
  int (*fn_deinit_)() = nullptr;
  int (*fn_ctrl_json_)(const char*, const char*) = nullptr;

  std::atomic<bool> open_{false};
  std::atomic<bool> closing_{false};
  std::atomic<bool> server_connected_{false};
  std::atomic<uint64_t> sequence_{0};
  int64_t last_device_ts_ns_ = -1;

  LatestSnapshotBuffer<PxreaPicoSample, 8> sample_buf_;
  std::mutex wait_mutex_;
  std::condition_variable wait_cv_;
};

}  // namespace bxi_elf3_fast_io

#endif  // BXI_ELF3_FAST_IO_PXREA_PICO_READER_HPP_
