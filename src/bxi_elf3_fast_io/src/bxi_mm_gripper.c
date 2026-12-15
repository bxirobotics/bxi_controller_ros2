#include "bxi_elf3_fast_io/bxi_mm_gripper.h"

#include <math.h>
#include <stddef.h>

static float bxi_clampf(float value, float low, float high) {
  if (value < low) return low;
  if (value > high) return high;
  return value;
}

static uint32_t bxi_float_to_uint(float value, float low, float high, int bits) {
  const float span = high - low;
  const uint32_t max_value = (1u << bits) - 1u;
  const float clamped = bxi_clampf(value, low, high);
  return (uint32_t)((clamped - low) * (float)max_value / span);
}

static float bxi_uint_to_float(uint32_t value, float low, float high, int bits) {
  const uint32_t max_value = (1u << bits) - 1u;
  return (float)value * (high - low) / (float)max_value + low;
}

int bxi_mm_gripper_abi_version(void) {
  return BXI_MM_GRIPPER_ABI_VERSION;
}

int bxi_mm_gripper_pack(
    float position_mm,
    float velocity_mm_s,
    float kp,
    float kd,
    float force_n,
    float velocity_limit_mm_s,
    float force_limit_n,
    uint8_t out_data[8]) {
  if (!out_data || !isfinite(position_mm) || position_mm < 0.0f ||
      position_mm > BXI_MM_GRIPPER_POS_MAX_MM || !isfinite(velocity_mm_s) ||
      !isfinite(kp) || kp < 0.0f || kp > BXI_MM_GRIPPER_KP_MAX ||
      !isfinite(kd) || kd < 0.0f || kd > BXI_MM_GRIPPER_KD_MAX ||
      !isfinite(force_n) || !isfinite(velocity_limit_mm_s) ||
      velocity_limit_mm_s <= 0.0f || !isfinite(force_limit_n) ||
      force_limit_n <= 0.0f || fabsf(velocity_mm_s) > velocity_limit_mm_s ||
      fabsf(force_n) > force_limit_n) {
    return -1;
  }

  const uint32_t pi = bxi_float_to_uint(position_mm, 0.0f, BXI_MM_GRIPPER_POS_MAX_MM, 16);
  const uint32_t vi = bxi_float_to_uint(velocity_mm_s, -velocity_limit_mm_s, velocity_limit_mm_s, 12);
  const uint32_t ki = bxi_float_to_uint(kp, 0.0f, BXI_MM_GRIPPER_KP_MAX, 12);
  const uint32_t di = bxi_float_to_uint(kd, 0.0f, BXI_MM_GRIPPER_KD_MAX, 12);
  const uint32_t fi = (force_n == 0.0f)
                          ? 0x7FFu
                          : bxi_float_to_uint(force_n, -force_limit_n, force_limit_n, 12);

  out_data[0] = (uint8_t)((pi >> 8) & 0xFFu);
  out_data[1] = (uint8_t)(pi & 0xFFu);
  out_data[2] = (uint8_t)((vi >> 4) & 0xFFu);
  out_data[3] = (uint8_t)(((vi & 0x0Fu) << 4) | ((ki >> 8) & 0x0Fu));
  out_data[4] = (uint8_t)(ki & 0xFFu);
  out_data[5] = (uint8_t)((di >> 4) & 0xFFu);
  out_data[6] = (uint8_t)(((di & 0x0Fu) << 4) | ((fi >> 8) & 0x0Fu));
  out_data[7] = (uint8_t)(fi & 0xFFu);
  return 0;
}

int bxi_mm_gripper_feedback_probe(
    float velocity_limit_mm_s,
    float force_limit_n,
    uint8_t out_data[8]) {
  return bxi_mm_gripper_pack(
      0.0f, 0.0f, 0.0f, 0.0f, 0.0f, velocity_limit_mm_s, force_limit_n, out_data);
}

int bxi_mm_gripper_unpack_feedback(
    const uint8_t data[8],
    float velocity_limit_mm_s,
    float force_limit_n,
    BxiMmGripperFeedback* out_fb) {
  if (!data || !out_fb || (data[0] & 0x0Fu) != 1u ||
      !isfinite(velocity_limit_mm_s) || velocity_limit_mm_s <= 0.0f ||
      !isfinite(force_limit_n) || force_limit_n <= 0.0f) {
    return -1;
  }

  const uint32_t pi = ((uint32_t)data[1] << 8) | (uint32_t)data[2];
  const uint32_t vi = ((uint32_t)data[3] << 4) | ((uint32_t)data[4] >> 4);
  const uint32_t fi = (((uint32_t)data[4] & 0x0Fu) << 8) | (uint32_t)data[5];

  out_fb->node_id = (uint8_t)(data[0] & 0x0Fu);
  out_fb->status_bits = (uint8_t)((data[0] >> 4) & 0x0Fu);
  out_fb->position_mm = bxi_uint_to_float(pi, 0.0f, BXI_MM_GRIPPER_POS_MAX_MM, 16);
  out_fb->velocity_mm_s = bxi_uint_to_float(vi, -velocity_limit_mm_s, velocity_limit_mm_s, 12);
  out_fb->force_n = bxi_uint_to_float(fi, -force_limit_n, force_limit_n, 12);
  out_fb->mos_temp_c = bxi_uint_to_float((uint32_t)data[6], -30.0f, 150.0f, 8);
  out_fb->motor_temp_c = bxi_uint_to_float((uint32_t)data[7], -30.0f, 150.0f, 8);
  return 0;
}

int bxi_mm_gripper_init(
    BxiMmGripperState* state,
    float initial_position_mm,
    const BxiMmGripperConfig* cfg) {
  if (!state || !cfg || !isfinite(initial_position_mm) ||
      initial_position_mm < 0.0f || initial_position_mm > 80.56f ||
      !isfinite(cfg->speed_mm_s) || cfg->speed_mm_s <= 0.0f ||
      !isfinite(cfg->acceleration_mm_s2) || cfg->acceleration_mm_s2 <= 0.0f ||
      !isfinite(cfg->kp) || cfg->kp < 0.0f || cfg->kp > BXI_MM_GRIPPER_KP_MAX ||
      !isfinite(cfg->kd) || cfg->kd < 0.0f || cfg->kd > BXI_MM_GRIPPER_KD_MAX ||
      !isfinite(cfg->velocity_limit_mm_s) || cfg->velocity_limit_mm_s <= 0.0f ||
      cfg->speed_mm_s > cfg->velocity_limit_mm_s ||
      !isfinite(cfg->force_limit_n) || cfg->force_limit_n <= 0.0f) {
    return -1;
  }

  state->position_mm = initial_position_mm;
  state->velocity_mm_s = 0.0f;
  state->kp = 0.0f;
  state->kd = cfg->kd;
  state->cfg = *cfg;
  return 0;
}

int bxi_mm_gripper_hold(
    BxiMmGripperState* state,
    float hold_position_mm) {
  if (!state || !isfinite(hold_position_mm) ||
      hold_position_mm < 0.0f || hold_position_mm > 80.56f) {
    return -1;
  }
  state->position_mm = hold_position_mm;
  state->velocity_mm_s = 0.0f;
  /* Preserve active state->kp / state->kd so holding never drops grip force. */
  return 0;
}

int bxi_mm_gripper_step(
    BxiMmGripperState* state,
    float target_mm,
    float dt_sec,
    int follow,
    uint8_t out_data[8]) {
  if (!state || !out_data || !isfinite(target_mm) ||
      target_mm < 0.0f || target_mm > BXI_MM_GRIPPER_OPEN_MM ||
      !isfinite(dt_sec) || dt_sec <= 0.0f) {
    return -1;
  }

  const float dt = bxi_clampf(dt_sec, 0.001f, 0.02f);
  const float prev_pos = state->position_mm;

  if (follow) {
    const float error = target_mm - state->position_mm;
    const float old_v = state->velocity_mm_s;
    const float rate = BXI_MM_GRIPPER_FOLLOW_RATE;
    const float follow_v =
        (old_v + (rate * rate * error - rate * old_v) * dt) * expf(-rate * dt);
    const float wanted_v = bxi_clampf(follow_v, -state->cfg.speed_mm_s, state->cfg.speed_mm_s);
    const float max_dv = state->cfg.acceleration_mm_s2 * dt;
    state->velocity_mm_s = old_v + bxi_clampf(wanted_v - old_v, -max_dv, max_dv);
    state->position_mm += 0.5f * (old_v + state->velocity_mm_s) * dt;
  } else {
    state->velocity_mm_s = 0.0f;
  }

  const float upper = fmaxf(BXI_MM_GRIPPER_OPEN_MM, prev_pos);
  if (state->position_mm < 0.0f) {
    state->position_mm = 0.0f;
    state->velocity_mm_s = 0.0f;
  } else if (state->position_mm > upper) {
    state->position_mm = upper;
    state->velocity_mm_s = 0.0f;
  }

  const float blend = 1.0f - expf(-dt / 0.02f);
  state->kp += (state->cfg.kp - state->kp) * blend;
  state->kd += (state->cfg.kd - state->kd) * blend;

  return bxi_mm_gripper_pack(
      state->position_mm,
      state->velocity_mm_s,
      state->kp,
      state->kd,
      0.0f,
      state->cfg.velocity_limit_mm_s,
      state->cfg.force_limit_n,
      out_data);
}
