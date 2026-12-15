#ifndef BXI_ELF3_FAST_IO_BXI_MM_GRIPPER_H_
#define BXI_ELF3_FAST_IO_BXI_MM_GRIPPER_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#if defined(_WIN32)
#define BXI_MM_API __declspec(dllexport)
#else
#define BXI_MM_API __attribute__((visibility("default")))
#endif

#define BXI_MM_GRIPPER_ABI_VERSION 2
#define BXI_MM_GRIPPER_OPEN_MM 70.0f
#define BXI_MM_GRIPPER_POS_MAX_MM 90.0f
#define BXI_MM_GRIPPER_KP_MAX 5.0f
#define BXI_MM_GRIPPER_KD_MAX 1.0f
#define BXI_MM_GRIPPER_FOLLOW_RATE 20.0f

typedef struct BxiMmGripperConfig {
  float speed_mm_s;
  float acceleration_mm_s2;
  float kp;
  float kd;
  float velocity_limit_mm_s;
  float force_limit_n;
} BxiMmGripperConfig;

/* Per-side state: zero global variables, zero mutexes, stack/heap safe. */
typedef struct BxiMmGripperState {
  float position_mm;
  float velocity_mm_s;
  float kp;
  float kd;
  BxiMmGripperConfig cfg;
} BxiMmGripperState;

typedef struct BxiMmGripperFeedback {
  uint8_t node_id;
  uint8_t status_bits;
  float position_mm;
  float velocity_mm_s;
  float force_n;
  float mos_temp_c;
  float motor_temp_c;
} BxiMmGripperFeedback;

BXI_MM_API int bxi_mm_gripper_abi_version(void);

BXI_MM_API int bxi_mm_gripper_pack(
    float position_mm,
    float velocity_mm_s,
    float kp,
    float kd,
    float force_n,
    float velocity_limit_mm_s,
    float force_limit_n,
    uint8_t out_data[8]);

BXI_MM_API int bxi_mm_gripper_feedback_probe(
    float velocity_limit_mm_s,
    float force_limit_n,
    uint8_t out_data[8]);

/* Decodes 8-byte MIT mm feedback frame. Checks (data[0] & 0x0F) == 1 so
 * non-zero high-nibble status flags never trigger spurious frame rejection. */
BXI_MM_API int bxi_mm_gripper_unpack_feedback(
    const uint8_t data[8],
    float velocity_limit_mm_s,
    float force_limit_n,
    BxiMmGripperFeedback* out_fb);

BXI_MM_API int bxi_mm_gripper_init(
    BxiMmGripperState* state,
    float initial_position_mm,
    const BxiMmGripperConfig* cfg);

/* Freezes command at current measured position while preserving active kp/kd
 * (fixes sudden kp=0 stiffness drop on A+X pause / trigger hold). */
BXI_MM_API int bxi_mm_gripper_hold(
    BxiMmGripperState* state,
    float hold_position_mm);

BXI_MM_API int bxi_mm_gripper_step(
    BxiMmGripperState* state,
    float target_mm,
    float dt_sec,
    int follow,
    uint8_t out_data[8]);

#ifdef __cplusplus
}
#endif

#endif  // BXI_ELF3_FAST_IO_BXI_MM_GRIPPER_H_
