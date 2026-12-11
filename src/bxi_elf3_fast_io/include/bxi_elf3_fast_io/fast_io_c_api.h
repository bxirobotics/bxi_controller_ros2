#ifndef BXI_ELF3_FAST_IO_C_API_H_
#define BXI_ELF3_FAST_IO_C_API_H_

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct BxiFastIoHandle BxiFastIoHandle;

typedef struct BxiFastIoImuSnapshot {
  double quat_xyzw[4];
  double gyro[3];
  double accel[3];
  int64_t stamp_ns;
  int64_t last_rx_mono_ns;
  uint8_t received;
  uint8_t reserved[7];
} BxiFastIoImuSnapshot;

typedef struct BxiFastIoDiagnostics {
  uint64_t joint_rx_count;
  uint64_t joint_invalid_count;
  uint64_t imu_rx_count;
  uint64_t imu_accepted_count;
  uint64_t imu_rejected_count;
  int64_t last_imu_entry_mono_ns;
  int64_t last_imu_accept_mono_ns;
  int64_t max_imu_gap_ns;
  double last_imu_header_age_ms;
  uint8_t has_imu_header_age;
  uint8_t reserved[7];
} BxiFastIoDiagnostics;

/* Create and start the background C++ ROS 2 fast I/O bridge.
 * io_cpu: CPU index >= 0 to pin the C++ executor thread, or -1 to inherit.
 * Returns NULL on failure.
 */
BxiFastIoHandle* bxi_fast_io_create(
    const char* node_name,
    const char* topic_prefix,
    const char* frame_id,
    const char* owner_id,
    int io_cpu);

/* Stop the background thread and destroy the bridge. Safe to pass NULL. */
void bxi_fast_io_destroy(BxiFastIoHandle* handle);

/* Return the number of joints once the first valid ActuatorStates frame arrives, else 0. */
int32_t bxi_fast_io_joint_count(const BxiFastIoHandle* handle);

/* Copy canonical joint names joined by '\n' into out_buf (NUL-terminated).
 * Returns byte length written (excluding NUL), or negative required size if too small,
 * or 0 if joint layout is not ready yet.
 */
int32_t bxi_fast_io_copy_joint_names(
    const BxiFastIoHandle* handle,
    char* out_buf,
    size_t buf_size);

/* Copy latest joint positions & velocities (float32[expected_dof]) into caller buffers.
 * Returns 1 if ready and copied, 0 if not ready yet, -1 on size mismatch/error.
 */
int32_t bxi_fast_io_snapshot_joints(
    const BxiFastIoHandle* handle,
    float* out_pos,
    float* out_vel,
    int32_t expected_dof,
    int64_t* out_timestamp_ns);

/* Copy latest joint positions, velocities, and measured efforts (float32[expected_dof]).
 * Any of out_pos / out_vel / out_effort may be NULL if not needed.
 * out_has_effort is set to 1 once at least one frame with matching effort length arrived.
 * Returns 1 if ready and copied, 0 if not ready yet, -1 on size mismatch/error.
 */
int32_t bxi_fast_io_snapshot_joints_full(
    const BxiFastIoHandle* handle,
    float* out_pos,
    float* out_vel,
    float* out_effort,
    int32_t expected_dof,
    uint8_t* out_has_effort,
    int64_t* out_timestamp_ns);

/* Copy latest validated IMU sample into out_imu. Returns 1 if valid handle, 0 otherwise. */
int32_t bxi_fast_io_snapshot_imu(
    const BxiFastIoHandle* handle,
    BxiFastIoImuSnapshot* out_imu);

/* Copy IMU/joint diagnostics snapshot. If reset_window != 0, resets max_imu_gap_ns. */
int32_t bxi_fast_io_get_diagnostics(
    BxiFastIoHandle* handle,
    BxiFastIoDiagnostics* out_diag,
    int32_t reset_window);

/* Publish an ActuatorCmds message from contiguous float32 arrays matching canonical layout.
 * stamp_sec / stamp_nanosec: ROS header stamp (pass stamp_sec < 0 to use system clock).
 * Returns 1 on success, 0 if bridge is shutting down or not ready, -1 on invalid args.
 */
int32_t bxi_fast_io_publish_cmd(
    BxiFastIoHandle* handle,
    const float* pos,
    const float* vel,
    const float* torque,
    const float* kp,
    const float* kd,
    int32_t dof,
    int32_t stamp_sec,
    uint32_t stamp_nanosec);

#ifdef __cplusplus
}
#endif

#endif  // BXI_ELF3_FAST_IO_C_API_H_
