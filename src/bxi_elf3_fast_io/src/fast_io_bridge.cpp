#include "bxi_elf3_fast_io/fast_io_c_api.h"
#include "bxi_elf3_fast_io/fast_io_state.hpp"

#include <atomic>
#include <chrono>
#include <cstring>
#include <ctime>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <type_traits>
#include <vector>

namespace {

template <typename T, typename = void>
struct HasOwnerIdField : std::false_type {};

template <typename T>
struct HasOwnerIdField<T, std::void_t<decltype(std::declval<T&>().owner_id)>>
    : std::true_type {};

template <typename T>
inline void assign_owner_id_if_present(T& msg, const std::string& owner_id) {
  if constexpr (HasOwnerIdField<T>::value) {
    msg.owner_id = owner_id;
  } else {
    (void)msg;
    (void)owner_id;
  }
}

}  // namespace

#ifdef __linux__
#include <pthread.h>
#include <sched.h>
#endif

#include <communication/msg/actuator_cmds.hpp>
#include <communication/msg/actuator_states.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

namespace {

int64_t monotonic_now_ns() {
#ifdef __linux__
  struct timespec ts {};
  if (clock_gettime(CLOCK_MONOTONIC, &ts) == 0) {
    return static_cast<int64_t>(ts.tv_sec) * 1000000000LL +
           static_cast<int64_t>(ts.tv_nsec);
  }
#endif
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

int64_t wall_now_ns() {
#ifdef __linux__
  struct timespec ts {};
  if (clock_gettime(CLOCK_REALTIME, &ts) == 0) {
    return static_cast<int64_t>(ts.tv_sec) * 1000000000LL +
           static_cast<int64_t>(ts.tv_nsec);
  }
#endif
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::system_clock::now().time_since_epoch())
      .count();
}

void pin_current_thread_if_requested(int cpu) {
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
  rclcpp::Subscription<communication::msg::ActuatorStates>::SharedPtr actuator_sub;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub;
  rclcpp::Publisher<communication::msg::ActuatorCmds>::SharedPtr act_pub;

  std::mutex pub_mutex;
  communication::msg::ActuatorCmds cmd_msg;
  bool cmd_layout_initialized = false;

  std::atomic<bool> stopping{false};
  std::thread spin_thread;
};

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
              wall_now_ns(),
              monotonic_now_ns());
        });

    rclcpp::ExecutorOptions exec_opts;
    exec_opts.context = handle->context;
    handle->executor =
        std::make_unique<rclcpp::executors::SingleThreadedExecutor>(exec_opts);
    handle->executor->add_node(handle->node);

    handle->spin_thread = std::thread([raw]() {
      pin_current_thread_if_requested(raw->io_cpu);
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
    handle->actuator_sub.reset();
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
    assign_owner_id_if_present(handle->cmd_msg, handle->owner_id);
    handle->cmd_msg.pos.resize(n);
    handle->cmd_msg.vel.resize(n);
    handle->cmd_msg.torque.resize(n);
    handle->cmd_msg.kp.resize(n);
    handle->cmd_msg.kd.resize(n);
    handle->cmd_layout_initialized = true;
  }

  if (stamp_sec < 0) {
    const int64_t now_ns = wall_now_ns();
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
