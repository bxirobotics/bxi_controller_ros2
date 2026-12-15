#include "bxi_elf3_fast_io/rt_sonic_policy.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

#include "bxi_elf3_fast_io/rt_scheduler.hpp"

namespace bxi_elf3_fast_io {
namespace {

void NormalizeQuatWxyz(const double in[4], double out[4]) noexcept {
  const double n = std::sqrt(
      in[0] * in[0] + in[1] * in[1] + in[2] * in[2] + in[3] * in[3]);
  if (!std::isfinite(n) || n < 1e-8) {
    out[0] = 1.0;
    out[1] = 0.0;
    out[2] = 0.0;
    out[3] = 0.0;
    return;
  }
  const double inv = 1.0 / n;
  out[0] = in[0] * inv;
  out[1] = in[1] * inv;
  out[2] = in[2] * inv;
  out[3] = in[3] * inv;
}

void QuatConjWxyz(const double q[4], double out[4]) noexcept {
  out[0] = q[0];
  out[1] = -q[1];
  out[2] = -q[2];
  out[3] = -q[3];
}

void QuatMulWxyz(const double a[4], const double b[4], double out[4]) noexcept {
  out[0] = a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3];
  out[1] = a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2];
  out[2] = a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1];
  out[3] = a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0];
}

void AxisAngleXQuatWxyz(double angle_rad, double out[4]) noexcept {
  const double half = 0.5 * angle_rad;
  out[0] = std::cos(half);
  out[1] = std::sin(half);
  out[2] = 0.0;
  out[3] = 0.0;
}

void AxisAngleYQuatWxyz(double angle_rad, double out[4]) noexcept {
  const double half = 0.5 * angle_rad;
  out[0] = std::cos(half);
  out[1] = 0.0;
  out[2] = std::sin(half);
  out[3] = 0.0;
}

void AxisAngleZQuatWxyz(double angle_rad, double out[4]) noexcept {
  const double half = 0.5 * angle_rad;
  out[0] = std::cos(half);
  out[1] = 0.0;
  out[2] = 0.0;
  out[3] = std::sin(half);
}

/* Matches SONIC _waist_z_quat_from_torso_wxyz(torso_quat, waist_y, waist_x, waist_z). */
void WaistZQuatFromTorsoWxyz(
    const double torso_quat_wxyz[4],
    double waist_y,
    double waist_x,
    double waist_z,
    double out[4]) noexcept {
  double q[4], qy[4], qx[4], qz[4], tmp1[4], tmp2[4];
  NormalizeQuatWxyz(torso_quat_wxyz, q);
  AxisAngleYQuatWxyz(waist_y, qy);
  AxisAngleXQuatWxyz(waist_x, qx);
  AxisAngleZQuatWxyz(waist_z, qz);
  QuatMulWxyz(q, qy, tmp1);
  QuatMulWxyz(tmp1, qx, tmp2);
  QuatMulWxyz(tmp2, qz, q);
  NormalizeQuatWxyz(q, out);
}

double YawFromQuatWxyz(const double q[4]) noexcept {
  const double siny_cosp = 2.0 * (q[0] * q[3] + q[1] * q[2]);
  const double cosy_cosp = 1.0 - 2.0 * (q[2] * q[2] + q[3] * q[3]);
  return std::atan2(siny_cosp, cosy_cosp);
}

void ProjectedGravityFromQuatWxyz(const double q_in[4], float out[3]) noexcept {
  double q[4];
  NormalizeQuatWxyz(q_in, q);
  // Rotate world gravity (0, 0, -1) into body frame: q^{-1} * (0,0,-1) * q
  const double w = q[0], x = q[1], y = q[2], z = q[3];
  out[0] = static_cast<float>(-2.0 * (x * z - w * y));
  out[1] = static_cast<float>(-2.0 * (y * z + w * x));
  out[2] = static_cast<float>(-(1.0 - 2.0 * (x * x + y * y)));
}

void SixDFromQuatWxyz(const double q_in[4], float out[6]) noexcept {
  double q[4];
  NormalizeQuatWxyz(q_in, q);
  const double w = q[0], x = q[1], y = q[2], z = q[3];
  // First two columns of 3x3 rotation matrix, matching SONIC _sixd_from_quat_wxyz
  // Layout: [r00, r01, r10, r11, r20, r21]
  out[0] = static_cast<float>(1.0 - 2.0 * (y * y + z * z));
  out[1] = static_cast<float>(2.0 * (x * y - w * z));
  out[2] = static_cast<float>(2.0 * (x * y + w * z));
  out[3] = static_cast<float>(1.0 - 2.0 * (x * x + z * z));
  out[4] = static_cast<float>(2.0 * (x * z - w * y));
  out[5] = static_cast<float>(2.0 * (y * z + w * x));
}

bool ValidateFsqToken(const float* token, size_t n) noexcept {
  const float min_allowed = -1.0f - 1e-6f;
  const float max_allowed = 1.0f - kSonicFsqStep + 1e-6f;
  for (size_t i = 0; i < n; ++i) {
    const float v = token[i];
    if (!std::isfinite(v) || v < min_allowed || v > max_allowed) return false;
    const float units = v / kSonicFsqStep;
    const float nearest = std::round(units);
    if (std::fabs(units - nearest) > 1e-4f) return false;
  }
  return true;
}

}  // namespace

bool SonicPolicyKernel::init(
    std::unique_ptr<RtInferenceSession> session,
    const SonicKernelConfig& cfg,
    const std::vector<float>& default_pos,
    const std::vector<float>& kp,
    const std::vector<float>& kd,
    const std::vector<float>& action_scale,
    const SonicReferenceFrame& idle_frame,
    std::string* out_error) {
  if (!session) {
    if (out_error) *out_error = "SonicPolicyKernel: null inference session";
    return false;
  }
  if (default_pos.size() != kSonicDof || kp.size() != kSonicDof ||
      kd.size() != kSonicDof || action_scale.size() != kSonicDof) {
    if (out_error) *out_error = "SonicPolicyKernel: joint parameter vectors must be 29D";
    return false;
  }

  const int obs_idx = session->find_input("obs_dict");
  const int in_idx = obs_idx >= 0 ? obs_idx : 0;
  if (session->input_count() == 0) {
    if (out_error) *out_error = "SonicPolicyKernel: model has no inputs";
    return false;
  }
  const int act_idx = session->find_output("action");
  const int out_act_idx = act_idx >= 0 ? act_idx : 0;
  if (session->output_count() == 0) {
    if (out_error) *out_error = "SonicPolicyKernel: model has no outputs";
    return false;
  }
  const int tok_idx = session->find_output("motion_token");
  has_motion_token_output_ = (tok_idx >= 0);

  default_pos_ = default_pos;
  kp_ = kp;
  kd_ = kd;
  action_scale_ = action_scale;
  target_pos_ = default_pos;
  cfg_ = cfg;
  idle_frame_ = idle_frame;
  idle_frame_.valid = 1;

  ang_vel_hist_.configure(kSonicWindow, 3);
  joint_pos_hist_.configure(kSonicWindow, kSonicDof);
  joint_vel_hist_.configure(kSonicWindow, kSonicDof);
  action_hist_.configure(kSonicWindow, kSonicDof);
  gravity_hist_.configure(kSonicWindow, 3);

  input_buf_.assign(kSonicInputDim, 0.0f);
  action_out_.assign(kSonicDof, 0.0f);
  motion_token_out_.assign(kSonicTokenDim, 0.0f);
  prev_action_.fill(0.0f);
  source_blend_from_.fill(0.0f);
  for (size_t i = 0; i < kSonicDof; ++i) {
    source_blend_from_[i] = default_pos_[i];
  }

  std::vector<RtConstTensorView> inputs = {
      RtConstTensorView{
          session->input_name(static_cast<size_t>(in_idx)).c_str(),
          input_buf_.data(),
          input_buf_.size()},
  };
  std::vector<RtTensorView> outputs;
  outputs.push_back(RtTensorView{
      session->output_name(static_cast<size_t>(out_act_idx)).c_str(),
      action_out_.data(),
      action_out_.size()});
  if (has_motion_token_output_) {
    outputs.push_back(RtTensorView{
        session->output_name(static_cast<size_t>(tok_idx)).c_str(),
        motion_token_out_.data(),
        motion_token_out_.size()});
  }

  if (!session->bind_buffers(inputs, outputs, out_error)) {
    return false;
  }

  session_ = std::move(session);
  return true;
}

void SonicPolicyKernel::push_live_reference(const SonicReferenceFrame& frame) noexcept {
  SonicReferenceFrame copy = frame;
  copy.valid = 1;
  if (copy.received_mono_ns <= 0) {
    copy.received_mono_ns = RtMonotonicNowNs();
  }
  live_ref_buf_.write(copy);
}

void SonicPolicyKernel::request_yaw_reset() noexcept {
  yaw_reset_gen_.fetch_add(1, std::memory_order_release);
}

void SonicPolicyKernel::get_telemetry(SonicTelemetry* out) const noexcept {
  if (!out) return;
  if (!telemetry_buf_.read(out)) {
    *out = SonicTelemetry{};
  }
}

void SonicPolicyKernel::reset(const RtObservationInput& obs) noexcept {
  (void)obs;
  const float zero3[3]{0.0f, 0.0f, 0.0f};
  const float zero29[kSonicDof]{};
  ang_vel_hist_.fill(zero3);
  joint_pos_hist_.fill(zero29);
  joint_vel_hist_.fill(zero29);
  action_hist_.fill(zero29);
  gravity_hist_.fill(zero3);
  prev_action_.fill(0.0f);
  for (size_t i = 0; i < kSonicDof; ++i) {
    target_pos_[i] = default_pos_[i];
    source_blend_from_[i] = default_pos_[i];
  }
  yaw_aligned_ = false;
  yaw_offset_rad_ = 0.0;
  applied_yaw_reset_gen_ = yaw_reset_gen_.load(std::memory_order_acquire);
  current_source_ = SonicReferenceSource::kNone;
  source_blend_active_ = false;
  source_blend_started_ns_ = 0;
  has_last_live_ = false;
}

void SonicPolicyKernel::update_history(
    const RtObservationInput& obs, double anchor_wxyz[4]) noexcept {
  // ELF3 policy joint order: q[0]=waist_y, q[1]=waist_x, q[2]=waist_z
  WaistZQuatFromTorsoWxyz(
      obs.quat_wxyz,
      static_cast<double>(obs.joint_pos[0]),
      static_cast<double>(obs.joint_pos[1]),
      static_cast<double>(obs.joint_pos[2]),
      anchor_wxyz);
  float grav[3];
  ProjectedGravityFromQuatWxyz(anchor_wxyz, grav);
  float ang_vel[3] = {
      static_cast<float>(obs.omega[0]),
      static_cast<float>(obs.omega[1]),
      static_cast<float>(obs.omega[2]),
  };
  float q_rel[kSonicDof];
  for (size_t i = 0; i < kSonicDof; ++i) {
    q_rel[i] = obs.joint_pos[i] - default_pos_[i];
  }

  if (!ang_vel_hist_.initialized()) {
    const float zero3[3]{0.0f, 0.0f, 0.0f};
    const float zero29[kSonicDof]{};
    ang_vel_hist_.fill(zero3);
    joint_pos_hist_.fill(zero29);
    joint_vel_hist_.fill(zero29);
    action_hist_.fill(zero29);
    gravity_hist_.fill(zero3);
  }
  ang_vel_hist_.append(ang_vel);
  joint_pos_hist_.append(q_rel);
  joint_vel_hist_.append(obs.joint_vel);
  action_hist_.append(prev_action_.data());
  gravity_hist_.append(grav);
}

void SonicPolicyKernel::write_smpl_tokenizer(
    const SonicReferenceFrame& frame,
    const double anchor_aligned_wxyz[4]) noexcept {
  // Layout: [0..720) term1_local, [720..780) 6D root_ori, [780..840) wrist
  std::memcpy(
      input_buf_.data(),
      frame.term1_local,
      kSonicTerm1Dim * sizeof(float));

  double conj_anchor[4];
  QuatConjWxyz(anchor_aligned_wxyz, conj_anchor);
  for (size_t k = 0; k < kSonicWindow; ++k) {
    const float* rq_f = frame.root_quat + k * 4;
    double rq_raw[4] = {rq_f[0], rq_f[1], rq_f[2], rq_f[3]};
    double rq[4];
    NormalizeQuatWxyz(rq_raw, rq);
    double rel[4];
    QuatMulWxyz(conj_anchor, rq, rel);
    SixDFromQuatWxyz(rel, input_buf_.data() + kSonicTerm1Dim + k * 6);
  }

  std::memcpy(
      input_buf_.data() + kSonicTerm1Dim + kSonicRootOri6dDim,
      frame.wrist,
      kSonicWristDim * sizeof(float));
}

void SonicPolicyKernel::begin_source_transition(
    SonicReferenceSource new_source, int64_t now_ns) noexcept {
  if (current_source_ == new_source) {
    return;
  }
  current_source_ = new_source;
  yaw_aligned_ = false;
  if (cfg_.source_blend_seconds > 0.0) {
    for (size_t i = 0; i < kSonicDof; ++i) {
      source_blend_from_[i] = target_pos_[i];
    }
    source_blend_started_ns_ = now_ns;
    source_blend_active_ = true;
  }
}

bool SonicPolicyKernel::step(
    const RtObservationInput& obs,
    double dt,
    bool advance,
    bool advance_motion,
    std::string* out_error) noexcept {
  (void)dt;
  (void)advance_motion;
  if (!session_ || obs.joint_pos == nullptr || obs.joint_vel == nullptr) {
    if (out_error) *out_error = "SonicPolicyKernel: invalid session or observation";
    return false;
  }
  if (!advance) {
    return true;
  }

  const int64_t now_ns = RtMonotonicNowNs();
  const uint32_t req_gen = yaw_reset_gen_.load(std::memory_order_acquire);
  if (req_gen != applied_yaw_reset_gen_) {
    applied_yaw_reset_gen_ = req_gen;
    yaw_aligned_ = false;
  }

  // 1. Lock-free reference selection (live -> stale_hold / offline_idle)
  const SonicReferenceFrame& latest = live_ref_buf_.read_latest();
  if (latest.valid != 0) {
    last_live_frame_ = latest;
    has_last_live_ = true;
  }

  const int64_t timeout_ns =
      static_cast<int64_t>(std::max(0.0, cfg_.live_reference_timeout_s) * 1e9);
  const bool live_fresh =
      has_last_live_ && (now_ns - last_live_frame_.received_mono_ns <= timeout_ns);

  const SonicReferenceFrame* active_ref = &idle_frame_;
  SonicReferenceSource source = SonicReferenceSource::kOfflineIdle;
  if (live_fresh) {
    active_ref = &last_live_frame_;
    source = SonicReferenceSource::kLive;
  } else if (has_last_live_ && cfg_.require_live_reference) {
    active_ref = &last_live_frame_;
    source = SonicReferenceSource::kStaleHold;
  }

  begin_source_transition(source, now_ns);

  // 2. Update 10-frame proprioceptive history and align yaw
  double anchor_wxyz[4];
  update_history(obs, anchor_wxyz);
  if (!yaw_aligned_) {
    double ref_q[4];
    double bias = 0.0;
    if (active_ref->has_anchor_quat != 0) {
      double aq_raw[4] = {
          active_ref->anchor_quat[0],
          active_ref->anchor_quat[1],
          active_ref->anchor_quat[2],
          active_ref->anchor_quat[3]};
      NormalizeQuatWxyz(aq_raw, ref_q);
      bias = 0.0;
    } else {
      double rq_raw[4] = {
          active_ref->root_quat[0],
          active_ref->root_quat[1],
          active_ref->root_quat[2],
          active_ref->root_quat[3]};
      NormalizeQuatWxyz(rq_raw, ref_q);
      bias = cfg_.yaw_bias_rad;
    }
    const double ref_yaw = YawFromQuatWxyz(ref_q);
    yaw_offset_rad_ = ref_yaw - YawFromQuatWxyz(anchor_wxyz) + bias;
    yaw_aligned_ = true;
  }

  double yaw_q[4];
  double anchor_aligned[4];
  AxisAngleZQuatWxyz(yaw_offset_rad_, yaw_q);
  QuatMulWxyz(yaw_q, anchor_wxyz, anchor_aligned);

  // 3. Populate 1770D input buffer completely in-place (zero allocations)
  write_smpl_tokenizer(*active_ref, anchor_aligned);
  float* p = input_buf_.data() + kSonicTokenizerDim;
  ang_vel_hist_.write_into(p);
  p += kSonicWindow * 3;
  joint_pos_hist_.write_into(p);
  p += kSonicWindow * kSonicDof;
  joint_vel_hist_.write_into(p);
  p += kSonicWindow * kSonicDof;
  action_hist_.write_into(p);
  p += kSonicWindow * kSonicDof;
  gravity_hist_.write_into(p);

  // 4. Zero-copy ORT inference pass
  if (!session_->run_bound(out_error)) {
    return false;
  }

  // 5. Decode clipped action + validate FSQ motion_token
  const float clip = cfg_.action_clip;
  float decoded[kSonicDof];
  for (size_t i = 0; i < kSonicDof; ++i) {
    const float raw = action_out_[i];
    if (!std::isfinite(raw)) {
      if (out_error) *out_error = "SonicPolicyKernel: non-finite action output";
      return false;
    }
    const float clipped = std::max(-clip, std::min(clip, raw));
    decoded[i] = default_pos_[i] + clipped * action_scale_[i];
  }

  bool token_grid_ok = false;
  if (has_motion_token_output_) {
    token_grid_ok = ValidateFsqToken(motion_token_out_.data(), kSonicTokenDim);
    if (!token_grid_ok) {
      if (out_error) *out_error = "SonicPolicyKernel: invalid FSQ motion_token output";
      return false;
    }
  }

  // 6. Smoothstep source transition blend + effective last_action back-projection
  float alpha = 1.0f;
  if (source_blend_active_ && cfg_.source_blend_seconds > 0.0) {
    const double elapsed =
        static_cast<double>(now_ns - source_blend_started_ns_) * 1e-9;
    const double progress = std::max(0.0, std::min(1.0, elapsed / cfg_.source_blend_seconds));
    alpha = static_cast<float>(progress * progress * (3.0 - 2.0 * progress));
    if (progress >= 1.0) {
      source_blend_active_ = false;
    }
  }

  for (size_t i = 0; i < kSonicDof; ++i) {
    target_pos_[i] = source_blend_active_
                         ? (source_blend_from_[i] + (decoded[i] - source_blend_from_[i]) * alpha)
                         : decoded[i];
    const float scale = action_scale_[i];
    prev_action_[i] = (std::fabs(scale) > 1e-8f)
                          ? ((target_pos_[i] - default_pos_[i]) / scale)
                          : 0.0f;
  }

  // 7. Publish lock-free telemetry snapshot (motion_token_valid matches SONIC training contract)
  ++inference_seq_;
  SonicTelemetry tel{};
  tel.inference_sequence = inference_seq_;
  tel.active_frame_index = active_ref->frame_index;
  tel.source = source;
  tel.motion_token_valid =
      token_grid_ok && (source == SonicReferenceSource::kLive) && !source_blend_active_;
  tel.source_blend_active = source_blend_active_;
  tel.yaw_offset_rad = static_cast<float>(yaw_offset_rad_);
  if (source == SonicReferenceSource::kLive) {
    tel.head_joint_target[0] = active_ref->head_joint_pos[0];
    tel.head_joint_target[1] = active_ref->head_joint_pos[1];
  }
  if (has_motion_token_output_) {
    std::memcpy(tel.motion_token, motion_token_out_.data(), kSonicTokenDim * sizeof(float));
  }
  telemetry_buf_.publish(tel);
  return true;
}

}  // namespace bxi_elf3_fast_io
