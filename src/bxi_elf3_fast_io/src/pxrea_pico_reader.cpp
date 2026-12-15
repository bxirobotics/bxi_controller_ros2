#include "bxi_elf3_fast_io/pxrea_pico_reader.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#ifdef __linux__
#include <dlfcn.h>
#endif

#include "bxi_elf3_fast_io/rt_scheduler.hpp"

namespace bxi_elf3_fast_io {
namespace {

constexpr int kPxreaServerConnect = (1 << 2);
constexpr int kPxreaServerDisconnect = (1 << 3);
constexpr int kPxreaDeviceStateJson = (1 << 25);
constexpr unsigned int kPxreaFullMask = 0xFFFFFFFFu;

struct PxreaDevStateJsonRaw {
  char devID[32];
  char stateJson[16352];
};

/* Minimal zero-dependency JSON field extractors tuned for PXREADevStateJson
 * (no external JSON header required in core shared library). */
const char* FindKeyInRange(const char* begin, const char* end, const char* key) noexcept {
  const size_t klen = std::strlen(key);
  const char* p = begin;
  while (p < end) {
    const char* q = static_cast<const char*>(std::memchr(p, '"', static_cast<size_t>(end - p)));
    if (!q || q + 1 + klen >= end) return nullptr;
    if (std::memcmp(q + 1, key, klen) == 0 && q[1 + klen] == '"') {
      const char* after = q + 2 + klen;
      while (after < end && (*after == ' ' || *after == '\t' || *after == '\n' || *after == '\r')) {
        ++after;
      }
      if (after < end && *after == ':') {
        ++after;
        while (after < end && (*after == ' ' || *after == '\t' || *after == '\n' || *after == '\r')) {
          ++after;
        }
        return after;
      }
    }
    p = q + 1;
  }
  return nullptr;
}

bool FindMatchingSpan(
    const char* open_ptr,
    const char* end,
    char open_ch,
    char close_ch,
    const char** out_close) noexcept {
  if (!open_ptr || open_ptr >= end || *open_ptr != open_ch) return false;
  int depth = 0;
  bool in_str = false;
  for (const char* p = open_ptr; p < end; ++p) {
    if (*p == '"' && (p == open_ptr || p[-1] != '\\')) {
      in_str = !in_str;
      continue;
    }
    if (in_str) continue;
    if (*p == open_ch) {
      ++depth;
    } else if (*p == close_ch) {
      --depth;
      if (depth == 0) {
        *out_close = p + 1;
        return true;
      }
    }
  }
  return false;
}

bool ParseInt64Val(const char* p, const char* end, int64_t* out) noexcept {
  if (!p || p >= end) return false;
  char buf[48];
  size_t n = 0;
  while (p + n < end && n + 1 < sizeof(buf)) {
    const char c = p[n];
    if ((c >= '0' && c <= '9') || c == '-' || c == '+') {
      buf[n++] = c;
    } else {
      break;
    }
  }
  if (n == 0) return false;
  buf[n] = '\0';
  char* stop = nullptr;
  const long long v = std::strtoll(buf, &stop, 10);
  if (stop == buf) return false;
  *out = static_cast<int64_t>(v);
  return true;
}

bool ParseFloatVal(const char* p, const char* end, float* out) noexcept {
  if (!p || p >= end) return false;
  char buf[48];
  size_t n = 0;
  while (p + n < end && n + 1 < sizeof(buf)) {
    const char c = p[n];
    if ((c >= '0' && c <= '9') || c == '-' || c == '+' || c == '.' || c == 'e' || c == 'E') {
      buf[n++] = c;
    } else {
      break;
    }
  }
  if (n == 0) return false;
  buf[n] = '\0';
  char* stop = nullptr;
  const float v = std::strtof(buf, &stop);
  if (stop == buf || !std::isfinite(v)) return false;
  *out = v;
  return true;
}

bool ParseBoolVal(const char* p, const char* end, uint8_t* out) noexcept {
  if (!p || p >= end) return false;
  if (end - p >= 4 && std::memcmp(p, "true", 4) == 0) {
    *out = 1;
    return true;
  }
  if (end - p >= 5 && std::memcmp(p, "false", 5) == 0) {
    *out = 0;
    return true;
  }
  int64_t iv = 0;
  if (ParseInt64Val(p, end, &iv)) {
    *out = iv != 0 ? 1 : 0;
    return true;
  }
  return false;
}

/* Parses either CSV string "x,y,z,qx,qy,qz,qw" or JSON array [x,y,z,qx,qy,qz,qw]. */
bool ParsePose7(const char* p, const char* end, float out[7]) noexcept {
  if (!p || p >= end) return false;
  const char* cur = p;
  if (*cur == '"' || *cur == '[') ++cur;
  for (int i = 0; i < 7; ++i) {
    while (cur < end && (*cur == ' ' || *cur == ',' || *cur == '\t')) ++cur;
    float v = 0.0f;
    if (!ParseFloatVal(cur, end, &v)) return false;
    out[i] = v;
    while (cur < end && *cur != ',' && *cur != '"' && *cur != ']') ++cur;
  }
  return true;
}

void ParseControllerObject(
    const char* obj_begin,
    const char* obj_end,
    PxreaControllerState* out) noexcept {
  if (const char* v = FindKeyInRange(obj_begin, obj_end, "pose")) {
    ParsePose7(v, obj_end, out->pose);
  }
  if (const char* v = FindKeyInRange(obj_begin, obj_end, "trigger")) {
    ParseFloatVal(v, obj_end, &out->trigger);
  }
  if (const char* v = FindKeyInRange(obj_begin, obj_end, "grip")) {
    ParseFloatVal(v, obj_end, &out->grip);
  }
  if (const char* v = FindKeyInRange(obj_begin, obj_end, "axisX")) {
    ParseFloatVal(v, obj_end, &out->axis_x);
  }
  if (const char* v = FindKeyInRange(obj_begin, obj_end, "axisY")) {
    ParseFloatVal(v, obj_end, &out->axis_y);
  }
  if (const char* v = FindKeyInRange(obj_begin, obj_end, "primaryButton")) {
    ParseBoolVal(v, obj_end, &out->primary_button);
  }
  if (const char* v = FindKeyInRange(obj_begin, obj_end, "secondaryButton")) {
    ParseBoolVal(v, obj_end, &out->secondary_button);
  }
  if (const char* v = FindKeyInRange(obj_begin, obj_end, "menuButton")) {
    ParseBoolVal(v, obj_end, &out->menu_button);
  }
  if (const char* v = FindKeyInRange(obj_begin, obj_end, "axisClick")) {
    ParseBoolVal(v, obj_end, &out->axis_click);
  }
}

}  // namespace

PxreaPicoReader::~PxreaPicoReader() {
  close();
}

bool PxreaPicoReader::open(const std::string& sdk_library_path, std::string* out_error) {
  close();
#ifndef __linux__
  (void)sdk_library_path;
  if (out_error) *out_error = "PxreaPicoReader: dynamic SDK loading requires Linux";
  return false;
#else
  const char* path = sdk_library_path.empty() ? "libPXREARobotSDK.so" : sdk_library_path.c_str();
  dl_handle_ = dlopen(path, RTLD_NOW | RTLD_LOCAL);
  if (!dl_handle_) {
    if (out_error) {
      const char* err = dlerror();
      *out_error = std::string("PxreaPicoReader: dlopen failed: ") + (err ? err : "unknown");
    }
    return false;
  }

  fn_init_ = reinterpret_cast<decltype(fn_init_)>(dlsym(dl_handle_, "PXREAInit"));
  fn_deinit_ = reinterpret_cast<decltype(fn_deinit_)>(dlsym(dl_handle_, "PXREADeinit"));
  fn_ctrl_json_ = reinterpret_cast<decltype(fn_ctrl_json_)>(dlsym(dl_handle_, "PXREADeviceControlJson"));
  if (!fn_init_ || !fn_deinit_) {
    if (out_error) *out_error = "PxreaPicoReader: missing PXREAInit/PXREADeinit symbols";
    dlclose(dl_handle_);
    dl_handle_ = nullptr;
    fn_init_ = nullptr;
    fn_deinit_ = nullptr;
    fn_ctrl_json_ = nullptr;
    return false;
  }

  const int rc = fn_init_(this, &PxreaPicoReader::SdkCallback, kPxreaFullMask);
  if (rc != 0) {
    if (out_error) {
      *out_error = "PxreaPicoReader: PXREAInit returned " + std::to_string(rc);
    }
    dlclose(dl_handle_);
    dl_handle_ = nullptr;
    fn_init_ = nullptr;
    fn_deinit_ = nullptr;
    fn_ctrl_json_ = nullptr;
    return false;
  }

  closing_.store(false, std::memory_order_release);
  open_.store(true, std::memory_order_release);
  return true;
#endif
}

void PxreaPicoReader::close() noexcept {
  {
    std::lock_guard<std::mutex> lk(wait_mutex_);
    closing_.store(true, std::memory_order_release);
  }
  const bool was_open = open_.exchange(false, std::memory_order_acq_rel);
  server_connected_.store(false, std::memory_order_release);
  if (was_open && fn_deinit_) {
    try {
      (void)fn_deinit_();
    } catch (...) {
    }
  }
#ifdef __linux__
  if (dl_handle_) {
    dlclose(dl_handle_);
    dl_handle_ = nullptr;
  }
#endif
  fn_init_ = nullptr;
  fn_deinit_ = nullptr;
  fn_ctrl_json_ = nullptr;
  wait_cv_.notify_all();
}

void PxreaPicoReader::SdkCallback(void* context, int type, int status, void* user_data) noexcept {
  auto* self = static_cast<PxreaPicoReader*>(context);
  if (self != nullptr) {
    self->on_sdk_event(type, status, user_data);
  }
}

void PxreaPicoReader::on_sdk_event(int type, int status, void* user_data) noexcept {
  (void)status;
  if (type == kPxreaServerConnect) {
    server_connected_.store(true, std::memory_order_release);
  } else if (type == kPxreaServerDisconnect) {
    server_connected_.store(false, std::memory_order_release);
  } else if (type == kPxreaDeviceStateJson && user_data != nullptr) {
    const auto* raw = static_cast<const PxreaDevStateJsonRaw*>(user_data);
    feed_state_json(raw->stateJson, RtMonotonicNowNs());
  }
}

bool PxreaPicoReader::feed_state_json(const char* json_str, int64_t received_mono_ns) noexcept {
  if (!json_str || json_str[0] == '\0') return false;
  const char* begin = json_str;
  const char* end = json_str + std::strlen(json_str);

  PxreaPicoSample sample{};
  (void)sample_buf_.read(&sample);
  sample.received_mono_ns = received_mono_ns > 0 ? received_mono_ns : RtMonotonicNowNs();

  bool parsed_any = false;
  if (const char* v = FindKeyInRange(begin, end, "timeStampNs")) {
    int64_t ts = 0;
    if (ParseInt64Val(v, end, &ts)) {
      sample.device_timestamp_ns = ts;
      parsed_any = true;
    }
  }

  // Head
  if (const char* h = FindKeyInRange(begin, end, "Head")) {
    const char* h_end = nullptr;
    if (FindMatchingSpan(h, end, '{', '}', &h_end)) {
      if (const char* pose = FindKeyInRange(h, h_end, "pose")) {
        if (ParsePose7(pose, h_end, sample.head_pose)) {
          sample.head_available = 1;
          parsed_any = true;
        }
      }
    }
  }

  // Controller
  if (const char* c = FindKeyInRange(begin, end, "Controller")) {
    const char* c_end = nullptr;
    if (FindMatchingSpan(c, end, '{', '}', &c_end)) {
      if (const char* l = FindKeyInRange(c, c_end, "left")) {
        const char* l_end = nullptr;
        if (FindMatchingSpan(l, c_end, '{', '}', &l_end)) {
          ParseControllerObject(l, l_end, &sample.left_ctrl);
          sample.controller_available = 1;
          parsed_any = true;
        }
      }
      if (const char* r = FindKeyInRange(c, c_end, "right")) {
        const char* r_end = nullptr;
        if (FindMatchingSpan(r, c_end, '{', '}', &r_end)) {
          ParseControllerObject(r, r_end, &sample.right_ctrl);
          sample.controller_available = 1;
          parsed_any = true;
        }
      }
    }
  }

  // Body -> joints[0..23] -> p
  if (const char* b = FindKeyInRange(begin, end, "Body")) {
    const char* b_end = nullptr;
    if (FindMatchingSpan(b, end, '{', '}', &b_end)) {
      if (const char* arr = FindKeyInRange(b, b_end, "joints")) {
        const char* arr_end = nullptr;
        if (FindMatchingSpan(arr, b_end, '[', ']', &arr_end)) {
          size_t idx = 0;
          const char* p = arr + 1;
          while (p < arr_end && idx < kPxreaBodyJointCount) {
            const char* obj = static_cast<const char*>(
                std::memchr(p, '{', static_cast<size_t>(arr_end - p)));
            if (!obj) break;
            const char* obj_end = nullptr;
            if (!FindMatchingSpan(obj, arr_end, '{', '}', &obj_end)) break;
            if (const char* jp = FindKeyInRange(obj, obj_end, "p")) {
              ParsePose7(jp, obj_end, sample.body_poses + idx * 7);
            }
            ++idx;
            p = obj_end;
          }
          if (idx == kPxreaBodyJointCount) {
            sample.body_available = 1;
            parsed_any = true;
          }
        }
      }
    }
  }

  if (!parsed_any) return false;

  const uint64_t next_seq = sequence_.load(std::memory_order_relaxed) + 1;
  sample.sequence = next_seq;
  const bool ts_advanced =
      (sample.device_timestamp_ns != last_device_ts_ns_) || (last_device_ts_ns_ < 0);
  last_device_ts_ns_ = sample.device_timestamp_ns;

  sample_buf_.publish(sample);
  if (ts_advanced) {
    {
      std::lock_guard<std::mutex> lk(wait_mutex_);
      sequence_.store(next_seq, std::memory_order_release);
    }
    wait_cv_.notify_all();
  } else {
    sequence_.store(next_seq, std::memory_order_release);
  }
  return true;
}

bool PxreaPicoReader::wait_for_next(
    uint64_t last_sequence,
    int timeout_ms,
    PxreaPicoSample* out_sample) noexcept {
  if (!out_sample) return false;
  if (sequence_.load(std::memory_order_acquire) > last_sequence) {
    *out_sample = read_latest();
    return true;
  }
  std::unique_lock<std::mutex> lock(wait_mutex_);
  const bool ok = wait_cv_.wait_for(
      lock,
      std::chrono::milliseconds(timeout_ms > 0 ? timeout_ms : 1),
      [this, last_sequence]() {
        return sequence_.load(std::memory_order_acquire) > last_sequence ||
               closing_.load(std::memory_order_acquire);
      });
  if (!ok || sequence_.load(std::memory_order_acquire) <= last_sequence) {
    return false;
  }
  *out_sample = read_latest();
  return true;
}

bool PxreaPicoReader::send_control_json(const char* dev_id, const char* json_str) noexcept {
  if (!open_.load(std::memory_order_acquire) || !fn_ctrl_json_ || !dev_id || !json_str) {
    return false;
  }
  return fn_ctrl_json_(dev_id, json_str) == 0;
}

}  // namespace bxi_elf3_fast_io
