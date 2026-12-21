#ifndef BXI_FAST_IO_RT_POLICY_KERNELS_HPP_
#define BXI_FAST_IO_RT_POLICY_KERNELS_HPP_

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "bxi_fast_io/rt_engine/rt_inference.hpp"

namespace bxi_fast_io {

/**
 * Allocation-free ring history buffer identical in semantics to Python
 * HistoryBuffer (`append`, `fill`, `write_into`, `preview_append_into`).
 */
class RingHistoryBuffer {
 public:
  RingHistoryBuffer() = default;
  RingHistoryBuffer(size_t length, size_t item_dim);

  void configure(size_t length, size_t item_dim);
  void clear() noexcept;
  void fill(const float* item) noexcept;
  void append(const float* item) noexcept;
  void write_into(float* out) const noexcept;
  void preview_append_into(const float* pending_item, float* out) const noexcept;

  bool initialized() const noexcept { return initialized_; }
  size_t length() const noexcept { return length_; }
  size_t item_dim() const noexcept { return item_dim_; }
  size_t total_size() const noexcept { return data_.size(); }

 private:
  size_t length_ = 0;
  size_t item_dim_ = 0;
  size_t next_index_ = 0;
  bool initialized_ = false;
  std::vector<float> data_;
};

/**
 * Precompiled allocation-free mapping between robot joint order (e.g. 29 or 31)
 * and policy/state joint order, with default fill for uncommanded joints.
 */
class CompiledJointMapper {
 public:
  void configure_gather(
      size_t robot_dof,
      const std::vector<int32_t>& policy_from_robot_indices);

  void configure_scatter(
      size_t source_dof,
      size_t robot_dof,
      const std::vector<int32_t>& selected_source_indices,
      const std::vector<int32_t>& selected_robot_indices,
      const std::vector<int32_t>& missing_robot_indices,
      const std::vector<float>& missing_pos,
      const std::vector<float>& missing_kp,
      const std::vector<float>& missing_kd);

  void gather_joints(
      const float* robot_pos,
      const float* robot_vel,
      float* policy_pos,
      float* policy_vel) const noexcept;

  void resolve_command(
      const float* src_pos,
      const float* src_kp,
      const float* src_kd,
      const float* src_vel,
      const float* src_torque,
      float* dst_pos,
      float* dst_kp,
      float* dst_kd,
      float* dst_vel,
      float* dst_torque) const noexcept;

  size_t policy_dof() const noexcept { return gather_indices_.size(); }
  size_t robot_dof() const noexcept { return robot_dof_; }

 private:
  size_t source_dof_ = 0;
  size_t robot_dof_ = 0;
  bool gather_identity_ = true;
  bool scatter_identity_ = true;
  std::vector<int32_t> gather_indices_;

  std::vector<int32_t> sel_src_indices_;
  std::vector<int32_t> sel_dst_indices_;
  std::vector<int32_t> missing_indices_;
  std::vector<float> missing_pos_;
  std::vector<float> missing_kp_;
  std::vector<float> missing_kd_;
};

struct RtObservationInput {
  const float* joint_pos = nullptr;       // in policy observation layout
  const float* joint_vel = nullptr;       // in policy observation layout
  double quat_wxyz[4]{1.0, 0.0, 0.0, 0.0};
  double omega[3]{0.0, 0.0, 0.0};
  float command[3]{0.0f, 0.0f, 0.0f};
  const float* base_lin_vel = nullptr;    // optional 3D
};

/**
 * Common interface for all native zero-GIL C++ policy kernels.
 */
class RtPolicyKernel {
 public:
  virtual ~RtPolicyKernel() = default;

  virtual void reset(const RtObservationInput& obs) noexcept = 0;

  virtual bool step(
      const RtObservationInput& obs,
      double dt,
      bool advance,
      bool advance_motion,
      std::string* out_error = nullptr) noexcept = 0;

  virtual void configure_range(int32_t start_frame, int32_t end_frame) noexcept {
    (void)start_frame;
    (void)end_frame;
  }

  virtual bool finished(int32_t trim = 0) const noexcept {
    (void)trim;
    return false;
  }

  virtual bool reset_on_state_entry() const noexcept { return false; }

  const float* target_pos() const noexcept { return target_pos_.data(); }
  const float* kp() const noexcept { return kp_.data(); }
  const float* kd() const noexcept { return kd_.data(); }
  const float* estimated_vel() const noexcept { return estimated_vel_; }
  size_t action_dof() const noexcept { return target_pos_.size(); }

 protected:
  std::vector<float> default_pos_;
  std::vector<float> kp_;
  std::vector<float> kd_;
  std::vector<float> action_scale_;
  std::vector<float> target_pos_;
  float estimated_vel_[3]{0.0f, 0.0f, 0.0f};
};

/**
 * 1. NormalMotionPolicyMjlab C++ kernel (96D single-frame proprioceptive).
 */
class NormalPolicyKernel final : public RtPolicyKernel {
 public:
  bool init(
      std::unique_ptr<RtInferenceSession> session,
      const std::vector<float>& default_pos,
      const std::vector<float>& kp,
      const std::vector<float>& kd,
      const std::vector<float>& action_scale,
      std::string* out_error = nullptr);

  void reset(const RtObservationInput& obs) noexcept override;

  bool reset_on_state_entry() const noexcept override { return true; }

  bool step(
      const RtObservationInput& obs,
      double dt,
      bool advance,
      bool advance_motion,
      std::string* out_error = nullptr) noexcept override;

 private:
  std::unique_ptr<RtInferenceSession> session_;
  std::vector<float> obs_buf_;
  std::vector<float> action_;
  std::vector<float> prev_action_;
};

/**
 * 2. HumanoidGaitPolicyLiteIsaaclab (AMP) C++ kernel (540D / 960D / 1020D).
 */
class AmpPolicyKernel final : public RtPolicyKernel {
 public:
  bool init(
      std::unique_ptr<RtInferenceSession> session,
      const std::vector<float>& full_default_pos,
      const std::vector<float>& full_kp,
      const std::vector<float>& full_kd,
      const std::vector<float>& full_action_scale,
      const std::vector<int32_t>& model_subset_indices,
      std::string* out_error = nullptr);

  void reset(const RtObservationInput& obs) noexcept override;

  bool step(
      const RtObservationInput& obs,
      double dt,
      bool advance,
      bool advance_motion,
      std::string* out_error = nullptr) noexcept override;

 private:
  void build_single_obs(
      const float* qj,
      const float* dqj,
      const double quat_wxyz[4],
      const double omega[3],
      const float cmd_vel[3],
      double phase_l,
      double phase_r) noexcept;

  std::unique_ptr<RtInferenceSession> session_;
  size_t full_dof_ = 29;
  size_t model_dof_ = 29;
  size_t single_obs_dim_ = 96;
  size_t history_len_ = 10;
  size_t extra_obs_dim_ = 0;
  bool is_identity_ = true;

  std::vector<int32_t> model_indices_;
  std::vector<float> model_default_pos_;
  std::vector<float> model_action_scale_;

  RingHistoryBuffer history_;
  std::vector<float> single_obs_;
  std::vector<float> obs_buf_;
  std::vector<float> raw_output_;
  std::vector<float> prev_action_;
  std::vector<float> prev_model_action_;

  int64_t episode_length_buf_ = 0;
  double gait_cycle_ = 0.85;
  double phase_offset_[2]{0.38, 0.88};
  float phase_ratio_[2]{0.38f, 0.38f};
};

enum class MotionFeatureKind : uint8_t {
  kCommand = 0,
  kMotionAnchorOriB = 1,
  kProjectedGravity = 2,
  kBaseAngVel = 3,
  kBaseLinVel = 4,
  kJointPos = 5,
  kJointVel = 6,
  kActions = 7,
};

struct MotionFeatureSpec {
  MotionFeatureKind kind = MotionFeatureKind::kCommand;
  int32_t history_length = 1;
};

struct MotionKernelConfig {
  bool is_history_mode = false;     // false = Legacy 154D/157D, true = V2/V3 History
  bool include_gravity = true;      // Legacy mode option
  bool reference_residual = false;  // History mode: V2 = true, V3 = false
  bool fixed_pos = false;
  int32_t start_frame = 0;
  int32_t num_frames = 0;
  int32_t dof = 29;
  std::vector<int32_t> command_window_offsets;
  std::vector<MotionFeatureSpec> features;
};

/**
 * 3. BeyondMimic Motion-Tracking C++ kernel (Legacy + History V2/V3).
 *
 * Uses exact integer frame cursor on the 50 Hz grid (`dt == 0.02s`) and
 * tolerance-guarded floor (`+1e-9`) off-grid to eliminate IEEE-754 truncation
 * frame skips (`199.99999999999997 -> 199`). Also composes V2 `reference_residual`
 * directly from the trajectory table in C memory without an ONNX CPU sidecar.
 */
class MotionPolicyKernel final : public RtPolicyKernel {
 public:
  bool init(
      std::unique_ptr<RtInferenceSession> session,
      const MotionKernelConfig& cfg,
      const std::vector<float>& default_pos,
      const std::vector<float>& kp,
      const std::vector<float>& kd,
      const std::vector<float>& action_scale,
      const float* motion_quat_wxyz,  // [num_frames * 4]
      const float* motion_joint_pos,  // [num_frames * dof]
      const float* motion_joint_vel,  // [num_frames * dof]
      std::string* out_error = nullptr);

  void reset(const RtObservationInput& obs) noexcept override;

  void configure_range(int32_t start_frame, int32_t end_frame) noexcept override;

  bool finished(int32_t trim = 0) const noexcept override;

  bool step(
      const RtObservationInput& obs,
      double dt,
      bool advance,
      bool advance_motion,
      std::string* out_error = nullptr) noexcept override;

  int32_t current_frame_index() const noexcept;

 private:
  void compute_init_to_world(
      const double robot_quat[4], const float motion_quat[4]) noexcept;
  void compute_relmatrix(
      const double robot_quat[4],
      const float motion_quat[4],
      float out_6[6]) const noexcept;
  void advance_cursor(double dt) noexcept;

  std::unique_ptr<RtInferenceSession> session_;
  MotionKernelConfig cfg_;
  int32_t start_frame_ = 0;
  int32_t end_frame_ = 0;

  // Exact integer cursor at 50 Hz + continuous fallback cursor:
  int64_t exact_50hz_frame_ = 0;
  double frame_cursor_ = 0.0;
  bool on_exact_grid_ = true;

  int32_t alignment_samples_ = 0;
  double init_to_world_[4]{1.0, 0.0, 0.0, 0.0};

  std::vector<float> motion_quat_;  // [T * 4]
  std::vector<float> motion_pos_;   // [T * dof]
  std::vector<float> motion_vel_;   // [T * dof]

  struct CompiledFeature {
    MotionFeatureKind kind;
    size_t dim = 0;
    size_t history_len = 1;
    size_t obs_offset = 0;
    std::vector<float> value_scratch;
    RingHistoryBuffer history;
  };
  std::vector<CompiledFeature> compiled_features_;

  std::vector<float> obs_buf_;
  float time_step_buf_[1]{0.0f};
  bool session_needs_time_step_ = false;
  bool session_outputs_joint_pos_ = false;

  std::vector<float> action_;
  std::vector<float> ref_joint_pos_out_;
  std::vector<float> prev_action_;
};

// ------------------------ Native Transition Blender --------------------------

enum class NativeBlendCurve : uint8_t {
  kLinear = 0,
  kSmoothstep = 1,
  kSmootherstep = 2,
};

enum class NativeGainStart : uint8_t {
  kCurrent = 0,
  kZero = 1,
  kTarget = 2,
};

float EvaluateBlendCurve(NativeBlendCurve curve, float progress) noexcept;

void BlendMotorArrays(
    const float* from_arr,
    const float* to_arr,
    float* out_arr,
    size_t dof,
    float alpha) noexcept;

}  // namespace bxi_fast_io

#endif  // BXI_FAST_IO_RT_POLICY_KERNELS_HPP_
