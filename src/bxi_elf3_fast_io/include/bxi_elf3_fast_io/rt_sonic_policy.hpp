#ifndef BXI_ELF3_FAST_IO_RT_SONIC_POLICY_HPP_
#define BXI_ELF3_FAST_IO_RT_SONIC_POLICY_HPP_

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "bxi_elf3_fast_io/rt_policy_kernels.hpp"
#include "bxi_elf3_fast_io/rt_triple_buffer.hpp"

namespace bxi_elf3_fast_io {

constexpr size_t kSonicWindow = 10;
constexpr size_t kSonicDof = 29;
constexpr size_t kSonicTerm1Dim = 720;       // 10 * 24 * 3
constexpr size_t kSonicRootQuatDim = 40;     // 10 * 4 (wxyz)
constexpr size_t kSonicRootOri6dDim = 60;    // 10 * 6
constexpr size_t kSonicWristDim = 60;        // 10 * 6
constexpr size_t kSonicTokenizerDim = 840;   // 720 + 60 + 60
constexpr size_t kSonicProprioDim = 930;     // 10 * (3 + 29 + 29 + 29 + 3)
constexpr size_t kSonicInputDim = 1770;      // 840 + 930
constexpr size_t kSonicTokenDim = 64;
constexpr size_t kSonicFsqLevels = 32;
constexpr float kSonicFsqStep = 2.0f / static_cast<float>(kSonicFsqLevels);

struct SonicReferenceFrame {
  float term1_local[kSonicTerm1Dim]{};
  float root_quat[kSonicRootQuatDim]{};  // w, x, y, z per frame
  float wrist[kSonicWristDim]{};
  float head_joint_pos[2]{0.0f, 0.0f};
  float anchor_quat[4]{1.0f, 0.0f, 0.0f, 0.0f};  // optional wxyz for frame 0
  uint32_t has_anchor_quat = 0;
  int64_t frame_index = 0;
  int64_t received_mono_ns = 0;
  uint32_t valid = 0;
};

struct SonicKernelConfig {
  bool require_live_reference = true;  // Original SONIC: stale live holds tail rather than snapping to idle
  double yaw_bias_rad = 1.5707963267948966;
  double live_reference_timeout_s = 0.5;
  double source_blend_seconds = 0.4;
  float action_clip = 20.0f;
};

enum class SonicReferenceSource : uint8_t {
  kNone = 0,
  kOfflineIdle = 1,
  kLive = 2,
  kStaleHold = 3,
};

struct SonicTelemetry {
  uint64_t inference_sequence = 0;
  int64_t active_frame_index = 0;
  SonicReferenceSource source = SonicReferenceSource::kNone;
  bool motion_token_valid = false;
  bool source_blend_active = false;
  float yaw_offset_rad = 0.0f;
  float head_joint_target[2]{0.0f, 0.0f};
  float motion_token[kSonicTokenDim]{};
};

/**
 * 4. Zero-GIL C++ SONIC Teleop Policy Kernel (1770D -> 29D action + 64D motion_token).
 *
 * Designed as an extension kernel attachable via RtControlEngine::register_policy().
 * Zero heap allocations, zero locks, and zero GIL acquisitions on the 50 Hz RT path.
 */
class SonicPolicyKernel final : public RtPolicyKernel {
 public:
  bool init(
      std::unique_ptr<RtInferenceSession> session,
      const SonicKernelConfig& cfg,
      const std::vector<float>& default_pos,
      const std::vector<float>& kp,
      const std::vector<float>& kd,
      const std::vector<float>& action_scale,
      const SonicReferenceFrame& idle_frame,
      std::string* out_error = nullptr);

  void reset(const RtObservationInput& obs) noexcept override;

  bool step(
      const RtObservationInput& obs,
      double dt,
      bool advance,
      bool advance_motion,
      std::string* out_error = nullptr) noexcept override;

  /* Lock-free live reference push from ZMQ/bridge/Python thread. */
  void push_live_reference(const SonicReferenceFrame& frame) noexcept;

  /* Reset yaw alignment on next control tick (e.g. btn_9=1 action). */
  void request_yaw_reset() noexcept;

  void get_telemetry(SonicTelemetry* out) const noexcept;

  /* Read-only access to the latest pre-built 1770D input buffer (for diagnostics/tests). */
  const float* last_input_buffer() const noexcept { return input_buf_.data(); }

 private:
  void update_history(const RtObservationInput& obs, double anchor_wxyz[4]) noexcept;
  void write_smpl_tokenizer(
      const SonicReferenceFrame& frame,
      const double anchor_aligned_wxyz[4]) noexcept;
  void begin_source_transition(SonicReferenceSource new_source, int64_t now_ns) noexcept;

  std::unique_ptr<RtInferenceSession> session_;
  SonicKernelConfig cfg_;
  SonicReferenceFrame idle_frame_{};
  SonicReferenceFrame last_live_frame_{};
  bool has_last_live_ = false;

  TripleBuffer<SonicReferenceFrame> live_ref_buf_;
  LatestSnapshotBuffer<SonicTelemetry, 8> telemetry_buf_;
  std::atomic<uint32_t> yaw_reset_gen_{0};
  uint32_t applied_yaw_reset_gen_ = 0;

  bool yaw_aligned_ = false;
  double yaw_offset_rad_ = 0.0;

  SonicReferenceSource current_source_ = SonicReferenceSource::kNone;
  bool source_blend_active_ = false;
  int64_t source_blend_started_ns_ = 0;
  std::array<float, kSonicDof> source_blend_from_{};

  RingHistoryBuffer ang_vel_hist_;
  RingHistoryBuffer joint_pos_hist_;
  RingHistoryBuffer joint_vel_hist_;
  RingHistoryBuffer action_hist_;
  RingHistoryBuffer gravity_hist_;

  std::vector<float> input_buf_;         // [1770]
  std::vector<float> action_out_;        // [29]
  std::vector<float> motion_token_out_;  // [64]
  bool has_motion_token_output_ = false;
  std::array<float, kSonicDof> prev_action_{};
  uint64_t inference_seq_ = 0;
};

}  // namespace bxi_elf3_fast_io

#endif  // BXI_ELF3_FAST_IO_RT_SONIC_POLICY_HPP_
