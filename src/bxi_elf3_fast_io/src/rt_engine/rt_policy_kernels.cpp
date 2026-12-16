#include "bxi_elf3_fast_io/rt_engine/rt_policy_kernels.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace bxi_elf3_fast_io {

namespace {

constexpr double kTwoPi = 6.28318530717958647692;

inline void GravityOrientationWxyz(const double q[4], float out[3]) noexcept {
  const double w = q[0];
  const double x = q[1];
  const double y = q[2];
  const double z = q[3];
  out[0] = static_cast<float>(2.0 * (w * y - x * z));
  out[1] = static_cast<float>(-2.0 * (w * x + y * z));
  out[2] = static_cast<float>(x * x + y * y - w * w - z * z);
}

inline void ProjectGravityNormalWxyz(const double q[4], float out[3]) noexcept {
  const double w = q[0];
  const double x = q[1];
  const double y = q[2];
  const double z = q[3];
  out[0] = static_cast<float>(2.0 * (w * y - x * z));
  out[1] = static_cast<float>(-2.0 * (w * x + y * z));
  out[2] = static_cast<float>(2.0 * (x * x + y * y) - 1.0);
}

inline double PositiveMod1(double x) noexcept {
  double r = std::fmod(x, 1.0);
  if (r < 0.0) {
    r += 1.0;
  }
  return r;
}

}  // namespace

// ---------------------------- RingHistoryBuffer ------------------------------

RingHistoryBuffer::RingHistoryBuffer(size_t length, size_t item_dim) {
  configure(length, item_dim);
}

void RingHistoryBuffer::configure(size_t length, size_t item_dim) {
  length_ = length;
  item_dim_ = item_dim;
  data_.assign(length_ * item_dim_, 0.0f);
  next_index_ = 0;
  initialized_ = false;
}

void RingHistoryBuffer::clear() noexcept {
  std::fill(data_.begin(), data_.end(), 0.0f);
  next_index_ = 0;
  initialized_ = false;
}

void RingHistoryBuffer::fill(const float* item) noexcept {
  if (length_ == 0 || item_dim_ == 0 || item == nullptr) {
    return;
  }
  const size_t bytes = item_dim_ * sizeof(float);
  for (size_t i = 0; i < length_; ++i) {
    std::memcpy(data_.data() + i * item_dim_, item, bytes);
  }
  next_index_ = 0;
  initialized_ = true;
}

void RingHistoryBuffer::append(const float* item) noexcept {
  if (length_ == 0 || item_dim_ == 0 || item == nullptr) {
    return;
  }
  std::memcpy(
      data_.data() + next_index_ * item_dim_,
      item,
      item_dim_ * sizeof(float));
  ++next_index_;
  if (next_index_ == length_) {
    next_index_ = 0;
  }
  initialized_ = true;
}

void RingHistoryBuffer::write_into(float* out) const noexcept {
  if (length_ == 0 || item_dim_ == 0 || out == nullptr) {
    return;
  }
  const size_t split = next_index_;
  const size_t tail_elems = (length_ - split) * item_dim_;
  if (tail_elems > 0) {
    std::memcpy(
        out,
        data_.data() + split * item_dim_,
        tail_elems * sizeof(float));
  }
  if (split > 0) {
    std::memcpy(
        out + tail_elems,
        data_.data(),
        split * item_dim_ * sizeof(float));
  }
}

void RingHistoryBuffer::preview_append_into(
    const float* pending_item, float* out) const noexcept {
  if (length_ == 0 || item_dim_ == 0 || pending_item == nullptr || out == nullptr) {
    return;
  }
  const size_t split = next_index_;
  const size_t start = split + 1;
  size_t written = 0;
  if (start < length_) {
    const size_t tail_elems = (length_ - start) * item_dim_;
    std::memcpy(
        out,
        data_.data() + start * item_dim_,
        tail_elems * sizeof(float));
    written += tail_elems;
  }
  if (split > 0) {
    const size_t head_elems = split * item_dim_;
    std::memcpy(out + written, data_.data(), head_elems * sizeof(float));
    written += head_elems;
  }
  std::memcpy(out + written, pending_item, item_dim_ * sizeof(float));
}

// --------------------------- CompiledJointMapper -----------------------------

void CompiledJointMapper::configure_gather(
    size_t robot_dof,
    const std::vector<int32_t>& policy_from_robot_indices) {
  robot_dof_ = robot_dof;
  gather_indices_ = policy_from_robot_indices;
  gather_identity_ = (gather_indices_.size() == robot_dof);
  if (gather_identity_) {
    for (size_t i = 0; i < gather_indices_.size(); ++i) {
      if (gather_indices_[i] != static_cast<int32_t>(i)) {
        gather_identity_ = false;
        break;
      }
    }
  }
}

void CompiledJointMapper::configure_scatter(
    size_t source_dof,
    size_t robot_dof,
    const std::vector<int32_t>& selected_source_indices,
    const std::vector<int32_t>& selected_robot_indices,
    const std::vector<int32_t>& missing_robot_indices,
    const std::vector<float>& missing_pos,
    const std::vector<float>& missing_kp,
    const std::vector<float>& missing_kd) {
  source_dof_ = source_dof;
  robot_dof_ = robot_dof;
  sel_src_indices_ = selected_source_indices;
  sel_dst_indices_ = selected_robot_indices;
  missing_indices_ = missing_robot_indices;
  missing_pos_ = missing_pos;
  missing_kp_ = missing_kp;
  missing_kd_ = missing_kd;

  scatter_identity_ =
      (source_dof == robot_dof) && missing_indices_.empty() &&
      (sel_src_indices_.size() == robot_dof) &&
      (sel_dst_indices_.size() == robot_dof);
  if (scatter_identity_) {
    for (size_t i = 0; i < robot_dof; ++i) {
      if (sel_src_indices_[i] != static_cast<int32_t>(i) ||
          sel_dst_indices_[i] != static_cast<int32_t>(i)) {
        scatter_identity_ = false;
        break;
      }
    }
  }
}

void CompiledJointMapper::gather_joints(
    const float* robot_pos,
    const float* robot_vel,
    float* policy_pos,
    float* policy_vel) const noexcept {
  const size_t m = gather_indices_.size();
  if (gather_identity_) {
    const size_t bytes = m * sizeof(float);
    std::memcpy(policy_pos, robot_pos, bytes);
    std::memcpy(policy_vel, robot_vel, bytes);
    return;
  }
  for (size_t i = 0; i < m; ++i) {
    const int32_t ridx = gather_indices_[i];
    policy_pos[i] = robot_pos[ridx];
    policy_vel[i] = robot_vel[ridx];
  }
}

void CompiledJointMapper::resolve_command(
    const float* src_pos,
    const float* src_kp,
    const float* src_kd,
    const float* src_vel,
    const float* src_torque,
    float* dst_pos,
    float* dst_kp,
    float* dst_kd,
    float* dst_vel,
    float* dst_torque) const noexcept {
  if (scatter_identity_) {
    const size_t bytes = robot_dof_ * sizeof(float);
    if (dst_pos != src_pos) std::memcpy(dst_pos, src_pos, bytes);
    if (dst_kp != src_kp) std::memcpy(dst_kp, src_kp, bytes);
    if (dst_kd != src_kd) std::memcpy(dst_kd, src_kd, bytes);
    if (src_vel != nullptr) {
      if (dst_vel != src_vel) std::memcpy(dst_vel, src_vel, bytes);
    } else {
      std::memset(dst_vel, 0, bytes);
    }
    if (src_torque != nullptr) {
      if (dst_torque != src_torque) std::memcpy(dst_torque, src_torque, bytes);
    } else {
      std::memset(dst_torque, 0, bytes);
    }
    return;
  }

  for (size_t i = 0; i < missing_indices_.size(); ++i) {
    const int32_t dst = missing_indices_[i];
    dst_pos[dst] = missing_pos_[i];
    dst_kp[dst] = missing_kp_[i];
    dst_kd[dst] = missing_kd_[i];
  }
  std::memset(dst_vel, 0, robot_dof_ * sizeof(float));
  std::memset(dst_torque, 0, robot_dof_ * sizeof(float));

  for (size_t i = 0; i < sel_src_indices_.size(); ++i) {
    const int32_t s = sel_src_indices_[i];
    const int32_t d = sel_dst_indices_[i];
    dst_pos[d] = src_pos[s];
    dst_kp[d] = src_kp[s];
    dst_kd[d] = src_kd[s];
    if (src_vel != nullptr) dst_vel[d] = src_vel[s];
    if (src_torque != nullptr) dst_torque[d] = src_torque[s];
  }
}

// --------------------------- NormalPolicyKernel ------------------------------

bool NormalPolicyKernel::init(
    std::unique_ptr<RtInferenceSession> session,
    const std::vector<float>& default_pos,
    const std::vector<float>& kp,
    const std::vector<float>& kd,
    const std::vector<float>& action_scale,
    std::string* out_error) {
  const size_t dof = default_pos.size();
  if (!session || dof == 0 || kp.size() != dof || kd.size() != dof ||
      action_scale.size() != dof) {
    if (out_error != nullptr) *out_error = "invalid NormalPolicyKernel dims";
    return false;
  }
  session_ = std::move(session);
  default_pos_ = default_pos;
  kp_ = kp;
  kd_ = kd;
  action_scale_ = action_scale;
  target_pos_ = default_pos;

  const size_t obs_dim = 9 + 3 * dof;
  obs_buf_.assign(obs_dim, 0.0f);
  action_.assign(dof, 0.0f);
  prev_action_.assign(dof, 0.0f);

  return session_->bind_buffers(
      {RtConstTensorView{"obs", obs_buf_.data(), obs_buf_.size()}},
      {RtTensorView{"actions", action_.data(), action_.size()}},
      out_error);
}

void NormalPolicyKernel::reset(const RtObservationInput& /*obs*/) noexcept {
  std::fill(action_.begin(), action_.end(), 0.0f);
  std::fill(prev_action_.begin(), prev_action_.end(), 0.0f);
  target_pos_ = default_pos_;
}

bool NormalPolicyKernel::step(
    const RtObservationInput& obs,
    double /*dt*/,
    bool advance,
    bool /*advance_motion*/,
    std::string* out_error) noexcept {
  const size_t dof = default_pos_.size();
  obs_buf_[0] = static_cast<float>(obs.omega[0]);
  obs_buf_[1] = static_cast<float>(obs.omega[1]);
  obs_buf_[2] = static_cast<float>(obs.omega[2]);
  ProjectGravityNormalWxyz(obs.quat_wxyz, &obs_buf_[3]);

  for (size_t i = 0; i < dof; ++i) {
    obs_buf_[6 + i] = obs.joint_pos[i] - default_pos_[i];
  }
  std::memcpy(&obs_buf_[6 + dof], obs.joint_vel, dof * sizeof(float));
  std::memcpy(&obs_buf_[6 + 2 * dof], prev_action_.data(), dof * sizeof(float));
  obs_buf_[6 + 3 * dof + 0] = obs.command[0];
  obs_buf_[6 + 3 * dof + 1] = obs.command[1];
  obs_buf_[6 + 3 * dof + 2] = obs.command[2];

  if (!session_->run_bound(out_error)) {
    return false;
  }

  for (size_t i = 0; i < dof; ++i) {
    target_pos_[i] = default_pos_[i] + action_[i] * action_scale_[i];
  }
  if (advance) {
    std::memcpy(prev_action_.data(), action_.data(), dof * sizeof(float));
  }
  return true;
}

// ----------------------------- AmpPolicyKernel -------------------------------

bool AmpPolicyKernel::init(
    std::unique_ptr<RtInferenceSession> session,
    const std::vector<float>& full_default_pos,
    const std::vector<float>& full_kp,
    const std::vector<float>& full_kd,
    const std::vector<float>& full_action_scale,
    const std::vector<int32_t>& model_subset_indices,
    std::string* out_error) {
  if (!session || full_default_pos.empty()) {
    if (out_error != nullptr) *out_error = "invalid AmpPolicyKernel inputs";
    return false;
  }
  session_ = std::move(session);
  full_dof_ = full_default_pos.size();
  default_pos_ = full_default_pos;
  kp_ = full_kp;
  kd_ = full_kd;
  action_scale_ = full_action_scale;
  target_pos_ = full_default_pos;

  const int obs_idx = session_->find_input("obs");
  const auto& in_shape = session_->input_shape(obs_idx >= 0 ? static_cast<size_t>(obs_idx) : 0);
  const int64_t actual_input_dim = in_shape.empty() ? 960 : in_shape.back();

  if (actual_input_dim == 540) {
    single_obs_dim_ = 54;
    extra_obs_dim_ = 0;
  } else if (actual_input_dim == 960) {
    single_obs_dim_ = 96;
    extra_obs_dim_ = 0;
  } else if (actual_input_dim == 1020) {
    single_obs_dim_ = 102;
    extra_obs_dim_ = 6;
  } else {
    if (out_error != nullptr) {
      *out_error = "unsupported AMP input dim: " + std::to_string(actual_input_dim);
    }
    return false;
  }

  if (model_subset_indices.empty()) {
    model_dof_ = full_dof_;
    is_identity_ = true;
    model_indices_.resize(full_dof_);
    for (size_t i = 0; i < full_dof_; ++i) {
      model_indices_[i] = static_cast<int32_t>(i);
    }
  } else {
    model_dof_ = model_subset_indices.size();
    model_indices_ = model_subset_indices;
    is_identity_ = (model_dof_ == full_dof_);
    if (is_identity_) {
      for (size_t i = 0; i < full_dof_; ++i) {
        if (model_indices_[i] != static_cast<int32_t>(i)) {
          is_identity_ = false;
          break;
        }
      }
    }
  }

  model_default_pos_.resize(model_dof_);
  model_action_scale_.resize(model_dof_);
  for (size_t i = 0; i < model_dof_; ++i) {
    const auto ridx = static_cast<size_t>(model_indices_[i]);
    model_default_pos_[i] = default_pos_[ridx];
    model_action_scale_[i] = action_scale_[ridx];
  }

  const int out_idx = session_->find_output("actions");
  const auto& out_shape = session_->output_shape(out_idx >= 0 ? static_cast<size_t>(out_idx) : 0);
  const size_t out_dim =
      out_shape.empty() ? model_dof_ : static_cast<size_t>(out_shape.back());
  if (out_dim < model_dof_) {
    if (out_error != nullptr) *out_error = "AMP output dim smaller than model_dof";
    return false;
  }

  history_.configure(history_len_, single_obs_dim_);
  single_obs_.assign(single_obs_dim_, 0.0f);
  obs_buf_.assign(history_len_ * single_obs_dim_, 0.0f);
  raw_output_.assign(out_dim, 0.0f);
  prev_action_.assign(full_dof_, 0.0f);
  prev_model_action_.assign(model_dof_, 0.0f);

  // Initialize history with default pose, unit quat, zero vel/cmd (matches amp.py __init__).
  std::vector<float> zero_vel(full_dof_, 0.0f);
  const double unit_q[4]{1.0, 0.0, 0.0, 0.0};
  const double zero_w[3]{0.0, 0.0, 0.0};
  const float zero_c[3]{0.0f, 0.0f, 0.0f};
  build_single_obs(
      default_pos_.data(), zero_vel.data(), unit_q, zero_w, zero_c, 0.0, 0.0);
  history_.fill(single_obs_.data());
  history_.write_into(obs_buf_.data());

  return session_->bind_buffers(
      {RtConstTensorView{"obs", obs_buf_.data(), obs_buf_.size()}},
      {RtTensorView{"actions", raw_output_.data(), raw_output_.size()}},
      out_error);
}

void AmpPolicyKernel::build_single_obs(
    const float* qj,
    const float* dqj,
    const double quat_wxyz[4],
    const double omega[3],
    const float cmd_vel[3],
    double phase_l,
    double phase_r) noexcept {
  std::fill(single_obs_.begin(), single_obs_.end(), 0.0f);
  single_obs_[0] = static_cast<float>(omega[0]);
  single_obs_[1] = static_cast<float>(omega[1]);
  single_obs_[2] = static_cast<float>(omega[2]);
  GravityOrientationWxyz(quat_wxyz, &single_obs_[3]);
  single_obs_[6] = cmd_vel[0];
  single_obs_[7] = cmd_vel[1];
  single_obs_[8] = cmd_vel[2];

  float* q_obs = &single_obs_[9];
  float* dq_obs = &single_obs_[9 + model_dof_];
  float* act_obs = &single_obs_[9 + 2 * model_dof_];

  if (is_identity_) {
    for (size_t i = 0; i < model_dof_; ++i) {
      q_obs[i] = qj[i] - default_pos_[i];
    }
    std::memcpy(dq_obs, dqj, model_dof_ * sizeof(float));
    std::memcpy(act_obs, prev_action_.data(), model_dof_ * sizeof(float));
  } else {
    for (size_t i = 0; i < model_dof_; ++i) {
      const int32_t idx = model_indices_[i];
      q_obs[i] = qj[idx] - model_default_pos_[i];
      dq_obs[i] = dqj[idx];
    }
    std::memcpy(act_obs, prev_model_action_.data(), model_dof_ * sizeof(float));
  }

  if (extra_obs_dim_ > 0) {
    const size_t base = 9 + 3 * full_dof_;
    single_obs_[base + 0] = static_cast<float>(std::sin(kTwoPi * phase_l));
    single_obs_[base + 1] = static_cast<float>(std::sin(kTwoPi * phase_r));
    single_obs_[base + 2] = static_cast<float>(std::cos(kTwoPi * phase_l));
    single_obs_[base + 3] = static_cast<float>(std::cos(kTwoPi * phase_r));
    single_obs_[base + 4] = phase_ratio_[0];
    single_obs_[base + 5] = phase_ratio_[1];
  }
}

void AmpPolicyKernel::reset(const RtObservationInput& obs) noexcept {
  std::fill(raw_output_.begin(), raw_output_.end(), 0.0f);
  std::fill(prev_action_.begin(), prev_action_.end(), 0.0f);
  std::fill(prev_model_action_.begin(), prev_model_action_.end(), 0.0f);
  estimated_vel_[0] = estimated_vel_[1] = estimated_vel_[2] = 0.0f;
  episode_length_buf_ = 0;
  target_pos_ = default_pos_;

  build_single_obs(
      obs.joint_pos, obs.joint_vel, obs.quat_wxyz, obs.omega, obs.command, 0.0, 0.0);
  history_.fill(single_obs_.data());
  history_.write_into(obs_buf_.data());
}

bool AmpPolicyKernel::step(
    const RtObservationInput& obs,
    double dt,
    bool advance,
    bool /*advance_motion*/,
    std::string* out_error) noexcept {
  double phase_l = 0.0;
  double phase_r = 0.0;
  if (extra_obs_dim_ > 0) {
    const int64_t ep = advance ? (episode_length_buf_ + 1) : episode_length_buf_;
    if (advance) {
      episode_length_buf_ = ep;
    }
    if (ep > 0) {
      const double t = (static_cast<double>(ep) * dt) / gait_cycle_;
      phase_l = PositiveMod1(t + phase_offset_[0]);
      phase_r = PositiveMod1(t + phase_offset_[1]);
    }
  }

  build_single_obs(
      obs.joint_pos,
      obs.joint_vel,
      obs.quat_wxyz,
      obs.omega,
      obs.command,
      phase_l,
      phase_r);

  if (advance) {
    history_.append(single_obs_.data());
    history_.write_into(obs_buf_.data());
  } else {
    history_.preview_append_into(single_obs_.data(), obs_buf_.data());
  }

  if (!session_->run_bound(out_error)) {
    return false;
  }

  const size_t out_len = raw_output_.size();
  size_t vel_start = 0;

  if (out_len >= full_dof_) {
    if (is_identity_) {
      for (size_t i = 0; i < full_dof_; ++i) {
        target_pos_[i] = default_pos_[i] + raw_output_[i] * action_scale_[i];
      }
      if (advance) {
        std::memcpy(prev_action_.data(), raw_output_.data(), full_dof_ * sizeof(float));
      }
    } else {
      target_pos_ = default_pos_;
      for (size_t i = 0; i < model_dof_; ++i) {
        const auto idx = static_cast<size_t>(model_indices_[i]);
        const float act = raw_output_[idx];
        target_pos_[idx] = model_default_pos_[i] + act * model_action_scale_[i];
        if (advance) {
          prev_model_action_[i] = act;
        }
      }
      if (advance) {
        std::memcpy(prev_action_.data(), raw_output_.data(), full_dof_ * sizeof(float));
      }
    }
    vel_start = full_dof_;
  } else {
    target_pos_ = default_pos_;
    if (advance) {
      std::fill(prev_action_.begin(), prev_action_.end(), 0.0f);
    }
    for (size_t i = 0; i < model_dof_; ++i) {
      const auto idx = static_cast<size_t>(model_indices_[i]);
      const float act = raw_output_[i];
      target_pos_[idx] = model_default_pos_[i] + act * model_action_scale_[i];
      if (advance) {
        prev_model_action_[i] = act;
        prev_action_[idx] = act;
      }
    }
    vel_start = model_dof_;
  }

  estimated_vel_[0] = estimated_vel_[1] = estimated_vel_[2] = 0.0f;
  if (out_len > vel_start) {
    const size_t vlen = std::min<size_t>(3, out_len - vel_start);
    for (size_t i = 0; i < vlen; ++i) {
      estimated_vel_[i] = raw_output_[vel_start + i];
    }
  }
  return true;
}

// ---------------------------- MotionPolicyKernel -----------------------------

bool MotionPolicyKernel::init(
    std::unique_ptr<RtInferenceSession> session,
    const MotionKernelConfig& cfg,
    const std::vector<float>& default_pos,
    const std::vector<float>& kp,
    const std::vector<float>& kd,
    const std::vector<float>& action_scale,
    const float* motion_quat_wxyz,
    const float* motion_joint_pos,
    const float* motion_joint_vel,
    std::string* out_error) {
  const auto dof = static_cast<size_t>(cfg.dof);
  const auto frames = static_cast<size_t>(cfg.num_frames);
  if (!session || dof == 0 || frames == 0 || default_pos.size() != dof ||
      kp.size() != dof || kd.size() != dof || action_scale.size() != dof ||
      motion_quat_wxyz == nullptr || motion_joint_pos == nullptr ||
      motion_joint_vel == nullptr) {
    if (out_error != nullptr) *out_error = "invalid MotionPolicyKernel arguments";
    return false;
  }

  session_ = std::move(session);
  cfg_ = cfg;
  default_pos_ = default_pos;
  kp_ = kp;
  kd_ = kd;
  action_scale_ = action_scale;
  target_pos_ = default_pos;

  start_frame_ = std::max(0, cfg.start_frame);
  end_frame_ = static_cast<int32_t>(frames) - 1;
  exact_50hz_frame_ = start_frame_;
  frame_cursor_ = static_cast<double>(start_frame_);
  on_exact_grid_ = true;

  motion_quat_.assign(motion_quat_wxyz, motion_quat_wxyz + frames * 4);
  motion_pos_.assign(motion_joint_pos, motion_joint_pos + frames * dof);
  motion_vel_.assign(motion_joint_vel, motion_joint_vel + frames * dof);

  if (!cfg_.is_history_mode) {
    const size_t obs_dim = cfg_.include_gravity ? (12 + 5 * dof) : (9 + 5 * dof);
    obs_buf_.assign(obs_dim, 0.0f);
  } else {
    compiled_features_.clear();
    size_t offset = 0;
    for (const auto& fspec : cfg_.features) {
      CompiledFeature cf;
      cf.kind = fspec.kind;
      cf.history_len = static_cast<size_t>(std::max(1, fspec.history_length));
      switch (fspec.kind) {
        case MotionFeatureKind::kCommand:
          cf.dim = cfg_.command_window_offsets.size() * dof * 2;
          break;
        case MotionFeatureKind::kMotionAnchorOriB:
          cf.dim = 6;
          break;
        case MotionFeatureKind::kProjectedGravity:
        case MotionFeatureKind::kBaseAngVel:
        case MotionFeatureKind::kBaseLinVel:
          cf.dim = 3;
          break;
        case MotionFeatureKind::kJointPos:
        case MotionFeatureKind::kJointVel:
        case MotionFeatureKind::kActions:
          cf.dim = dof;
          break;
      }
      cf.obs_offset = offset;
      cf.value_scratch.assign(cf.dim, 0.0f);
      if (cf.history_len > 1) {
        cf.history.configure(cf.history_len, cf.dim);
      }
      offset += cf.dim * cf.history_len;
      compiled_features_.push_back(std::move(cf));
    }
    obs_buf_.assign(offset, 0.0f);
  }

  action_.assign(dof, 0.0f);
  ref_joint_pos_out_.assign(dof, 0.0f);
  prev_action_.assign(dof, 0.0f);

  session_needs_time_step_ = (session_->find_input("time_step") >= 0);
  session_outputs_joint_pos_ = (session_->find_output("joint_pos") >= 0);

  std::vector<RtConstTensorView> in_views{
      RtConstTensorView{"obs", obs_buf_.data(), obs_buf_.size()}};
  if (session_needs_time_step_) {
    in_views.push_back(RtConstTensorView{"time_step", time_step_buf_, 1});
  }

  std::vector<RtTensorView> out_views{
      RtTensorView{"actions", action_.data(), action_.size()}};
  if (cfg_.is_history_mode && cfg_.reference_residual && session_outputs_joint_pos_) {
    out_views.push_back(
        RtTensorView{"joint_pos", ref_joint_pos_out_.data(), ref_joint_pos_out_.size()});
  }

  return session_->bind_buffers(in_views, out_views, out_error);
}

void MotionPolicyKernel::configure_range(
    int32_t start_frame, int32_t end_frame) noexcept {
  if (start_frame >= 0) {
    start_frame_ = start_frame;
  }
  if (end_frame >= 0) {
    end_frame_ = std::min(end_frame, cfg_.num_frames - 1);
  }
}

void MotionPolicyKernel::reset(const RtObservationInput& /*obs*/) noexcept {
  exact_50hz_frame_ = start_frame_;
  frame_cursor_ = static_cast<double>(start_frame_);
  on_exact_grid_ = true;
  alignment_samples_ = 0;
  init_to_world_[0] = 1.0;
  init_to_world_[1] = 0.0;
  init_to_world_[2] = 0.0;
  init_to_world_[3] = 0.0;
  std::fill(action_.begin(), action_.end(), 0.0f);
  std::fill(prev_action_.begin(), prev_action_.end(), 0.0f);
  target_pos_ = default_pos_;
  for (auto& cf : compiled_features_) {
    if (cf.history_len > 1) {
      cf.history.clear();
    }
  }
}

int32_t MotionPolicyKernel::current_frame_index() const noexcept {
  const int64_t raw = on_exact_grid_
                          ? exact_50hz_frame_
                          : static_cast<int64_t>(std::floor(frame_cursor_ + 1e-9));
  const int64_t max_idx = cfg_.is_history_mode
                              ? static_cast<int64_t>(end_frame_)
                              : static_cast<int64_t>(cfg_.num_frames - 1);
  return static_cast<int32_t>(std::max<int64_t>(0, std::min(raw, max_idx)));
}

void MotionPolicyKernel::advance_cursor(double dt) noexcept {
  if (on_exact_grid_ && std::fabs(dt - 0.02) <= 1e-9) {
    ++exact_50hz_frame_;
    frame_cursor_ = static_cast<double>(exact_50hz_frame_);
  } else {
    on_exact_grid_ = false;
    frame_cursor_ += 50.0 * dt;
  }
}

bool MotionPolicyKernel::finished(int32_t trim) const noexcept {
  const int64_t limit = static_cast<int64_t>(end_frame_) - static_cast<int64_t>(trim);
  if (on_exact_grid_) {
    return exact_50hz_frame_ > limit;
  }
  return frame_cursor_ > static_cast<double>(limit) + 1e-9;
}

void MotionPolicyKernel::compute_init_to_world(
    const double robot_quat[4], const float motion_quat[4]) noexcept {
  const double mw = motion_quat[0];
  const double mx = motion_quat[1];
  const double my = motion_quat[2];
  const double mz = motion_quat[3];
  const double rw = robot_quat[0];
  const double rx = robot_quat[1];
  const double ry = robot_quat[2];
  const double rz = robot_quat[3];

  const double yaw_motion =
      std::atan2(2.0 * (mw * mz + mx * my), 1.0 - 2.0 * (my * my + mz * mz));
  const double yaw_robot =
      std::atan2(2.0 * (rw * rz + rx * ry), 1.0 - 2.0 * (ry * ry + rz * rz));
  const double half = 0.5 * (yaw_robot - yaw_motion);
  init_to_world_[0] = std::cos(half);
  init_to_world_[1] = 0.0;
  init_to_world_[2] = 0.0;
  init_to_world_[3] = std::sin(half);
}

void MotionPolicyKernel::compute_relmatrix(
    const double robot_quat[4],
    const float motion_quat[4],
    float out_6[6]) const noexcept {
  const double iw = init_to_world_[0];
  const double iz = init_to_world_[3];
  const double mw = motion_quat[0];
  const double mx = motion_quat[1];
  const double my = motion_quat[2];
  const double mz = motion_quat[3];

  const double tw = iw * mw - iz * mz;
  const double tx = iw * mx - iz * my;
  const double ty = iw * my + iz * mx;
  const double tz = iw * mz + iz * mw;

  const double rw = robot_quat[0];
  const double rx = robot_quat[1];
  const double ry = robot_quat[2];
  const double rz = robot_quat[3];

  double w = rw * tw + rx * tx + ry * ty + rz * tz;
  double x = rw * tx - rx * tw - ry * tz + rz * ty;
  double y = rw * ty + rx * tz - ry * tw - rz * tx;
  double z = rw * tz - rx * ty + ry * tx - rz * tw;

  const double norm = std::sqrt(w * w + x * x + y * y + z * z);
  const double inv_norm = 1.0 / std::max(norm, 1e-8);
  w *= inv_norm;
  x *= inv_norm;
  y *= inv_norm;
  z *= inv_norm;

  out_6[0] = static_cast<float>(1.0 - 2.0 * (y * y + z * z));
  out_6[1] = static_cast<float>(2.0 * (x * y - z * w));
  out_6[2] = static_cast<float>(2.0 * (x * y + z * w));
  out_6[3] = static_cast<float>(1.0 - 2.0 * (x * x + z * z));
  out_6[4] = static_cast<float>(2.0 * (x * z - y * w));
  out_6[5] = static_cast<float>(2.0 * (y * z + x * w));
}

bool MotionPolicyKernel::step(
    const RtObservationInput& obs,
    double dt,
    bool advance,
    bool advance_motion,
    std::string* out_error) noexcept {
  const auto dof = static_cast<size_t>(cfg_.dof);
  const int32_t saved_samples = alignment_samples_;
  const double saved_init[4]{
      init_to_world_[0], init_to_world_[1], init_to_world_[2], init_to_world_[3]};

  const int32_t t = current_frame_index();
  const float* m_quat = &motion_quat_[static_cast<size_t>(t) * 4];

  if (cfg_.fixed_pos) {
    if (alignment_samples_ < 2) {
      ++alignment_samples_;
      compute_init_to_world(obs.quat_wxyz, m_quat);
    }
  } else {
    compute_init_to_world(obs.quat_wxyz, m_quat);
  }

  if (!cfg_.is_history_mode) {
    std::memcpy(
        &obs_buf_[0],
        &motion_pos_[static_cast<size_t>(t) * dof],
        dof * sizeof(float));
    std::memcpy(
        &obs_buf_[dof],
        &motion_vel_[static_cast<size_t>(t) * dof],
        dof * sizeof(float));
    size_t offset = 2 * dof;
    compute_relmatrix(obs.quat_wxyz, m_quat, &obs_buf_[offset]);
    offset += 6;
    if (cfg_.include_gravity) {
      GravityOrientationWxyz(obs.quat_wxyz, &obs_buf_[offset]);
      offset += 3;
    }
    obs_buf_[offset + 0] = static_cast<float>(obs.omega[0]);
    obs_buf_[offset + 1] = static_cast<float>(obs.omega[1]);
    obs_buf_[offset + 2] = static_cast<float>(obs.omega[2]);
    offset += 3;
    for (size_t i = 0; i < dof; ++i) {
      obs_buf_[offset + i] = obs.joint_pos[i] - default_pos_[i];
    }
    offset += dof;
    std::memcpy(&obs_buf_[offset], obs.joint_vel, dof * sizeof(float));
    offset += dof;
    std::memcpy(&obs_buf_[offset], prev_action_.data(), dof * sizeof(float));
  } else {
    for (auto& cf : compiled_features_) {
      float* dst =
          (cf.history_len == 1) ? &obs_buf_[cf.obs_offset] : cf.value_scratch.data();
      switch (cf.kind) {
        case MotionFeatureKind::kCommand: {
          size_t woff = 0;
          for (int32_t f_off : cfg_.command_window_offsets) {
            const int32_t f = std::min(std::max(t + f_off, 0), end_frame_);
            std::memcpy(
                dst + woff,
                &motion_pos_[static_cast<size_t>(f) * dof],
                dof * sizeof(float));
            woff += dof;
            std::memcpy(
                dst + woff,
                &motion_vel_[static_cast<size_t>(f) * dof],
                dof * sizeof(float));
            woff += dof;
          }
          break;
        }
        case MotionFeatureKind::kMotionAnchorOriB:
          compute_relmatrix(obs.quat_wxyz, m_quat, dst);
          break;
        case MotionFeatureKind::kProjectedGravity:
          GravityOrientationWxyz(obs.quat_wxyz, dst);
          break;
        case MotionFeatureKind::kBaseAngVel:
          dst[0] = static_cast<float>(obs.omega[0]);
          dst[1] = static_cast<float>(obs.omega[1]);
          dst[2] = static_cast<float>(obs.omega[2]);
          break;
        case MotionFeatureKind::kBaseLinVel:
          if (obs.base_lin_vel != nullptr) {
            dst[0] = obs.base_lin_vel[0];
            dst[1] = obs.base_lin_vel[1];
            dst[2] = obs.base_lin_vel[2];
          } else {
            dst[0] = dst[1] = dst[2] = 0.0f;
          }
          break;
        case MotionFeatureKind::kJointPos:
          for (size_t i = 0; i < dof; ++i) {
            dst[i] = obs.joint_pos[i] - default_pos_[i];
          }
          break;
        case MotionFeatureKind::kJointVel:
          std::memcpy(dst, obs.joint_vel, dof * sizeof(float));
          break;
        case MotionFeatureKind::kActions:
          std::memcpy(dst, prev_action_.data(), dof * sizeof(float));
          break;
      }

      if (cf.history_len > 1) {
        float* target_slice = &obs_buf_[cf.obs_offset];
        if (!cf.history.initialized()) {
          if (advance) {
            cf.history.fill(dst);
            cf.history.write_into(target_slice);
          } else {
            for (size_t h = 0; h < cf.history_len; ++h) {
              std::memcpy(target_slice + h * cf.dim, dst, cf.dim * sizeof(float));
            }
          }
        } else if (advance) {
          cf.history.append(dst);
          cf.history.write_into(target_slice);
        } else {
          cf.history.preview_append_into(dst, target_slice);
        }
      }
    }
  }

  const int64_t raw_frame_int =
      on_exact_grid_ ? exact_50hz_frame_
                     : static_cast<int64_t>(std::floor(frame_cursor_ + 1e-9));
  time_step_buf_[0] = static_cast<float>(raw_frame_int);

  if (!session_->run_bound(out_error)) {
    return false;
  }

  if (advance) {
    std::memcpy(prev_action_.data(), action_.data(), dof * sizeof(float));
  }

  if (cfg_.is_history_mode && cfg_.reference_residual) {
    // Compose directly from C trajectory table (eliminating ONNX CPU sidecar on RKNN)
    // or from model output if using full ONNX session.
    const float* ref_pos =
        session_outputs_joint_pos_
            ? ref_joint_pos_out_.data()
            : &motion_pos_[static_cast<size_t>(t) * dof];
    for (size_t i = 0; i < dof; ++i) {
      target_pos_[i] = ref_pos[i] + action_[i] * action_scale_[i];
    }
  } else {
    for (size_t i = 0; i < dof; ++i) {
      target_pos_[i] = default_pos_[i] + action_[i] * action_scale_[i];
    }
  }

  if (advance_motion) {
    advance_cursor(dt);
  } else if (!advance) {
    alignment_samples_ = saved_samples;
    if (saved_samples > 0) {
      std::memcpy(init_to_world_, saved_init, sizeof(saved_init));
    }
  }
  return true;
}

// ------------------------ Native Transition Helpers --------------------------

float EvaluateBlendCurve(NativeBlendCurve curve, float progress) noexcept {
  const float a = std::min(1.0f, std::max(0.0f, progress));
  switch (curve) {
    case NativeBlendCurve::kLinear:
      return a;
    case NativeBlendCurve::kSmoothstep:
      return a * a * (3.0f - 2.0f * a);
    case NativeBlendCurve::kSmootherstep:
      return a * a * a * (a * (a * 6.0f - 15.0f) + 10.0f);
  }
  return a;
}

void BlendMotorArrays(
    const float* from_arr,
    const float* to_arr,
    float* out_arr,
    size_t dof,
    float alpha) noexcept {
  for (size_t i = 0; i < dof; ++i) {
    out_arr[i] = from_arr[i] + (to_arr[i] - from_arr[i]) * alpha;
  }
}

}  // namespace bxi_elf3_fast_io
