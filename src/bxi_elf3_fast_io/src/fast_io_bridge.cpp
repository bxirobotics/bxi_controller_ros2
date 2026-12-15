#include "bxi_elf3_fast_io/fast_io_c_api.h"
#include "bxi_elf3_fast_io/fast_io_state.hpp"
#include "bxi_elf3_fast_io/rt_scheduler.hpp"

#include <atomic>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

#ifdef __linux__
#include <pthread.h>
#include <sched.h>
#endif

#include <communication/msg/actuator_cmds.hpp>
#if __has_include(<communication/msg/actuator_states.hpp>)
#include <communication/msg/actuator_states.hpp>
#define BXI_HAS_ACTUATOR_STATES_MSG 1
#else
#define BXI_HAS_ACTUATOR_STATES_MSG 0
#endif
#include <communication/msg/motion_commands.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

namespace {

template <typename Msg, typename = void>
struct HasOwnerId : std::false_type {};

template <typename Msg>
struct HasOwnerId<Msg, std::void_t<decltype(std::declval<Msg&>().owner_id)>>
    : std::true_type {};

template <typename Msg>
void SetOwnerIdIfPresent(Msg& msg, const std::string& owner_id) {
  if constexpr (HasOwnerId<Msg>::value) {
    msg.owner_id = owner_id;
  } else {
    (void)msg;
    (void)owner_id;
  }
}

void PinCurrentThreadIfRequested(int cpu) {
#ifdef __linux__
  if (cpu < 0) {
    return;
  }
  cpu_set_t set;
  CPU_ZERO(&set);
  CPU_SET(cpu, &set);
  (void)pthread_setaffinity_np(pthread_self(), sizeof(set), &set);
#else
  (void)cpu;
#endif
}

}  // namespace

struct BxiFastIoHandle {
  bxi_elf3_fast_io::FastIoState state;
  std::string frame_id;
  std::string owner_id;
  int io_cpu = -1;

  rclcpp::Context::SharedPtr context;
  rclcpp::Node::SharedPtr node;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor;
#if BXI_HAS_ACTUATOR_STATES_MSG
  rclcpp::Subscription<communication::msg::ActuatorStates>::SharedPtr actuator_sub;
#endif
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub;
  rclcpp::Subscription<communication::msg::MotionCommands>::SharedPtr motion_sub;
  rclcpp::Subscription<communication::msg::ActuatorCmds>::SharedPtr override_sub;
  rclcpp::Publisher<communication::msg::ActuatorCmds>::SharedPtr act_pub;

  std::mutex sub_setup_mutex;
  std::mutex pub_mutex;
  communication::msg::ActuatorCmds cmd_msg;
  bool cmd_layout_initialized = false;
  std::string last_override_error;
  bool override_waiting_joints_warned = false;

  std::atomic<bool> stopping{false};
  std::thread spin_thread;
};

namespace bxi_elf3_fast_io {

FastIoState* GetFastIoInternalState(BxiFastIoHandle* handle) noexcept {
  return handle != nullptr ? &handle->state : nullptr;
}

bool FastIoDirectPublishRaw(
    BxiFastIoHandle* handle,
    const float* pos,
    const float* vel,
    const float* torque,
    const float* kp,
    const float* kd,
    int32_t dof) noexcept {
  return bxi_fast_io_publish_cmd(
      handle, pos, vel, torque, kp, kd, dof, -1, 0) == 1;
}

}  // namespace bxi_elf3_fast_io

extern "C" {

BxiFastIoHandle* bxi_fast_io_create(
    const char* node_name,
    const char* topic_prefix,
    const char* frame_id,
    const char* owner_id,
    int io_cpu) {
  if (node_name == nullptr || node_name[0] == '\0' || topic_prefix == nullptr) {
    return nullptr;
  }

  try {
    auto handle = std::make_unique<BxiFastIoHandle>();
    handle->frame_id = frame_id ? std::string(frame_id) : std::string();
    handle->owner_id = owner_id ? std::string(owner_id) : std::string();
    handle->io_cpu = io_cpu;

    handle->context = std::make_shared<rclcpp::Context>();
    rclcpp::InitOptions init_opts;
    init_opts.shutdown_on_signal = false;
    handle->context->init(0, nullptr, init_opts);

    rclcpp::NodeOptions node_opts;
    node_opts.context(handle->context);
    node_opts.start_parameter_services(false);
    node_opts.start_parameter_event_publisher(false);
    handle->node = std::make_shared<rclcpp::Node>(node_name, node_opts);

    rclcpp::QoS sensor_qos(rclcpp::KeepLast(1));
    sensor_qos.best_effort();
    sensor_qos.durability_volatile();

    const std::string prefix(topic_prefix);
    BxiFastIoHandle* raw = handle.get();

    handle->act_pub = handle->node->create_publisher<communication::msg::ActuatorCmds>(
        prefix + "actuators_cmds", sensor_qos);

#if BXI_HAS_ACTUATOR_STATES_MSG
    handle->actuator_sub =
        handle->node->create_subscription<communication::msg::ActuatorStates>(
            prefix + "actuator_states",
            sensor_qos,
            [raw](communication::msg::ActuatorStates::ConstSharedPtr msg) {
              if (!msg || raw->stopping.load(std::memory_order_relaxed)) {
                return;
              }
              const int64_t ts_ns = raw->node->get_clock()->now().nanoseconds();
              raw->state.update_joints(
                  msg->name, msg->position, msg->velocity, msg->effort, ts_ns);
            });
#else
    return nullptr;
#endif

    handle->imu_sub = handle->node->create_subscription<sensor_msgs::msg::Imu>(
        prefix + "imu_data",
        sensor_qos,
        [raw](sensor_msgs::msg::Imu::ConstSharedPtr msg) {
          if (!msg || raw->stopping.load(std::memory_order_relaxed)) {
            return;
          }
          const int64_t stamp_ns =
              static_cast<int64_t>(msg->header.stamp.sec) * 1000000000LL +
              static_cast<int64_t>(msg->header.stamp.nanosec);
          raw->state.update_imu(
              msg->orientation.x,
              msg->orientation.y,
              msg->orientation.z,
              msg->orientation.w,
              msg->angular_velocity.x,
              msg->angular_velocity.y,
              msg->angular_velocity.z,
              msg->linear_acceleration.x,
              msg->linear_acceleration.y,
              msg->linear_acceleration.z,
              stamp_ns,
              bxi_elf3_fast_io::RtWallNowNs(),
              bxi_elf3_fast_io::RtMonotonicNowNs());
        });

    rclcpp::ExecutorOptions exec_opts;
    exec_opts.context = handle->context;
    handle->executor =
        std::make_unique<rclcpp::executors::SingleThreadedExecutor>(exec_opts);
    handle->executor->add_node(handle->node);

    handle->spin_thread = std::thread([raw]() {
      PinCurrentThreadIfRequested(raw->io_cpu);
#ifdef __linux__
      (void)pthread_setname_np(pthread_self(), "bxi-fast-io");
#endif
      try {
        raw->executor->spin();
      } catch (...) {
      }
    });

    return handle.release();
  } catch (...) {
    return nullptr;
  }
}

int32_t bxi_fast_io_enable_remote_and_override(
    BxiFastIoHandle* handle,
    const char* motion_topic,
    const char* override_topic,
    double override_timeout_sec,
    double override_release_blend_sec) {
  if (handle == nullptr || handle->stopping.load(std::memory_order_acquire) ||
      !handle->node) {
    return 0;
  }
  try {
    std::lock_guard<std::mutex> lock(handle->sub_setup_mutex);
    handle->state.motor_override().configure(
        override_timeout_sec, override_release_blend_sec);

    rclcpp::QoS sensor_qos(rclcpp::KeepLast(1));
    sensor_qos.best_effort();
    sensor_qos.durability_volatile();

    BxiFastIoHandle* raw = handle;
    if (motion_topic != nullptr && motion_topic[0] != '\0' &&
        !handle->motion_sub) {
      handle->motion_sub =
          handle->node->create_subscription<communication::msg::MotionCommands>(
              motion_topic,
              rclcpp::QoS(rclcpp::KeepLast(128)).best_effort(),
              [raw](communication::msg::MotionCommands::ConstSharedPtr msg) {
                if (!msg || raw->stopping.load(std::memory_order_relaxed)) {
                  return;
                }
                bxi_elf3_fast_io::MotionCommandSample s{};
                s.vel_des[0] = static_cast<float>(msg->vel_des.x);
                s.vel_des[1] = static_cast<float>(msg->vel_des.y);
                s.vel_des[2] = static_cast<float>(msg->yawdot_des);
                s.slots[0] = msg->mode;
                s.slots[1] = msg->btn_1;
                s.slots[2] = msg->btn_2;
                s.slots[3] = msg->btn_3;
                s.slots[4] = msg->btn_4;
                s.slots[5] = msg->btn_5;
                s.slots[6] = msg->btn_6;
                s.slots[7] = msg->btn_7;
                s.slots[8] = msg->btn_8;
                s.slots[9] = msg->btn_9;
                s.slots[10] = msg->btn_10;
                s.slots[11] = msg->axis_1;
                s.slots[12] = msg->axis_2;
                s.slots[13] = msg->axis_3;
                s.slots[14] = msg->axis_4;
                s.slots[15] = msg->axis_5;
                s.slots[16] = msg->axis_6;
                s.slots[17] = msg->axis_7;
                s.slots[18] = msg->axis_8;
                s.slots[19] = msg->axis_9;
                s.slots[20] = msg->axis_10;
                s.mono_ns = bxi_elf3_fast_io::RtMonotonicNowNs();
                raw->state.update_motion_command(s);
              });
    }

    if (override_topic != nullptr && override_topic[0] != '\0' &&
        !handle->override_sub) {
      handle->override_sub =
          handle->node->create_subscription<communication::msg::ActuatorCmds>(
              override_topic,
              sensor_qos,
              [raw](communication::msg::ActuatorCmds::ConstSharedPtr msg) {
                if (!msg || raw->stopping.load(std::memory_order_relaxed)) {
                  return;
                }
                std::string err;
                const int rc = raw->state.submit_motor_override(
                    msg->actuators_name,
                    msg->pos,
                    msg->kp,
                    msg->kd,
                    msg->vel,
                    msg->torque,
                    bxi_elf3_fast_io::RtMonotonicNowNs(),
                    &err);
                if (rc == 0) {
                  if (!raw->override_waiting_joints_warned) {
                    raw->override_waiting_joints_warned = true;
                    RCLCPP_WARN(
                        raw->node->get_logger(),
                        "[RL] 关节布局未初始化，忽略电机覆写指令");
                  }
                } else if (rc < 0) {
                  if (err != raw->last_override_error) {
                    raw->last_override_error = err;
                    RCLCPP_WARN(
                        raw->node->get_logger(),
                        "[RL] 忽略非法电机覆写指令 detail=%s",
                        err.c_str());
                  }
                } else {
                  raw->last_override_error.clear();
                  raw->override_waiting_joints_warned = false;
                }
              });
    }
    return 1;
  } catch (...) {
    return 0;
  }
}

void bxi_fast_io_destroy(BxiFastIoHandle* handle) {
  if (handle == nullptr) {
    return;
  }
  handle->stopping.store(true, std::memory_order_release);
  try {
    if (handle->executor) {
      handle->executor->cancel();
    }
    if (handle->context && handle->context->is_valid()) {
      handle->context->shutdown("bxi_elf3_fast_io destroy");
    }
  } catch (...) {
  }
  if (handle->spin_thread.joinable()) {
    handle->spin_thread.join();
  }
  try {
    handle->override_sub.reset();
    handle->motion_sub.reset();
#if BXI_HAS_ACTUATOR_STATES_MSG
    handle->actuator_sub.reset();
#endif
    handle->imu_sub.reset();
    handle->act_pub.reset();
    handle->executor.reset();
    handle->node.reset();
    handle->context.reset();
  } catch (...) {
  }
  delete handle;
}

int32_t bxi_fast_io_joint_count(const BxiFastIoHandle* handle) {
  if (handle == nullptr) {
    return 0;
  }
  return handle->state.joint_count();
}

int32_t bxi_fast_io_copy_joint_names(
    const BxiFastIoHandle* handle,
    char* out_buf,
    size_t buf_size) {
  if (handle == nullptr) {
    return 0;
  }
  return handle->state.copy_joint_names(out_buf, buf_size);
}

int32_t bxi_fast_io_snapshot_joints(
    const BxiFastIoHandle* handle,
    float* out_pos,
    float* out_vel,
    int32_t expected_dof,
    int64_t* out_timestamp_ns) {
  if (handle == nullptr) {
    return -1;
  }
  return handle->state.snapshot_joints(
      out_pos, out_vel, expected_dof, out_timestamp_ns);
}

int32_t bxi_fast_io_snapshot_joints_full(
    const BxiFastIoHandle* handle,
    float* out_pos,
    float* out_vel,
    float* out_effort,
    int32_t expected_dof,
    uint8_t* out_has_effort,
    int64_t* out_timestamp_ns) {
  if (handle == nullptr) {
    return -1;
  }
  return handle->state.snapshot_joints_full(
      out_pos, out_vel, out_effort, expected_dof, out_has_effort, out_timestamp_ns);
}

int32_t bxi_fast_io_snapshot_imu(
    const BxiFastIoHandle* handle,
    BxiFastIoImuSnapshot* out_imu) {
  if (handle == nullptr || out_imu == nullptr) {
    return 0;
  }
  handle->state.snapshot_imu(out_imu);
  return 1;
}

int32_t bxi_fast_io_snapshot_motion(
    const BxiFastIoHandle* handle,
    BxiFastIoMotionSnapshot* out_motion) {
  if (handle == nullptr || out_motion == nullptr) {
    return 0;
  }
  bxi_elf3_fast_io::MotionCommandSample s{};
  if (!handle->state.snapshot_motion_command(&s)) {
    return 0;
  }
  std::memcpy(out_motion->vel_des, s.vel_des, sizeof(s.vel_des));
  std::memcpy(out_motion->slots, s.slots, sizeof(s.slots));
  out_motion->mono_ns = s.mono_ns;
  return 1;
}

int32_t bxi_fast_io_pop_motion_edge(
    BxiFastIoHandle* handle,
    BxiFastIoMotionSnapshot* out_motion) {
  if (handle == nullptr || out_motion == nullptr) {
    return 0;
  }
  bxi_elf3_fast_io::MotionCommandSample s{};
  if (!handle->state.pop_motion_command_edge(&s)) {
    return 0;
  }
  std::memcpy(out_motion->vel_des, s.vel_des, sizeof(s.vel_des));
  std::memcpy(out_motion->slots, s.slots, sizeof(s.slots));
  out_motion->mono_ns = s.mono_ns;
  return 1;
}

int32_t bxi_fast_io_get_diagnostics(
    BxiFastIoHandle* handle,
    BxiFastIoDiagnostics* out_diag,
    int32_t reset_window) {
  if (handle == nullptr || out_diag == nullptr) {
    return 0;
  }
  handle->state.get_diagnostics(out_diag, reset_window != 0);
  return 1;
}

int32_t bxi_fast_io_publish_cmd(
    BxiFastIoHandle* handle,
    const float* pos,
    const float* vel,
    const float* torque,
    const float* kp,
    const float* kd,
    int32_t dof,
    int32_t stamp_sec,
    uint32_t stamp_nanosec) {
  if (handle == nullptr || pos == nullptr || vel == nullptr ||
      torque == nullptr || kp == nullptr || kd == nullptr || dof <= 0) {
    return -1;
  }
  if (handle->stopping.load(std::memory_order_acquire) || !handle->act_pub ||
      !handle->context || !handle->context->is_valid()) {
    return 0;
  }

  std::lock_guard<std::mutex> lock(handle->pub_mutex);
  const size_t n = static_cast<size_t>(dof);
  if (!handle->cmd_layout_initialized ||
      handle->cmd_msg.actuators_name.size() != n) {
    auto names = handle->state.copy_canonical_names();
    if (names.size() != n) {
      return 0;
    }
    handle->cmd_msg.header.frame_id = handle->frame_id;
    handle->cmd_msg.actuators_name = std::move(names);
    SetOwnerIdIfPresent(handle->cmd_msg, handle->owner_id);
    handle->cmd_msg.pos.resize(n);
    handle->cmd_msg.vel.resize(n);
    handle->cmd_msg.torque.resize(n);
    handle->cmd_msg.kp.resize(n);
    handle->cmd_msg.kd.resize(n);
    handle->cmd_layout_initialized = true;
  }

  if (stamp_sec < 0) {
    int64_t now_ns;
    try {
      now_ns = handle->node->now().nanoseconds();
    } catch (...) {
      return 0;
    }
    handle->cmd_msg.header.stamp.sec = static_cast<int32_t>(now_ns / 1000000000LL);
    handle->cmd_msg.header.stamp.nanosec =
        static_cast<uint32_t>(now_ns % 1000000000LL);
  } else {
    handle->cmd_msg.header.stamp.sec = stamp_sec;
    handle->cmd_msg.header.stamp.nanosec = stamp_nanosec;
  }

  const size_t bytes = n * sizeof(float);
  std::memcpy(handle->cmd_msg.pos.data(), pos, bytes);
  std::memcpy(handle->cmd_msg.vel.data(), vel, bytes);
  std::memcpy(handle->cmd_msg.torque.data(), torque, bytes);
  std::memcpy(handle->cmd_msg.kp.data(), kp, bytes);
  std::memcpy(handle->cmd_msg.kd.data(), kd, bytes);

  try {
    handle->act_pub->publish(handle->cmd_msg);
  } catch (...) {
    return 0;
  }
  return 1;
}

}  // extern "C"
