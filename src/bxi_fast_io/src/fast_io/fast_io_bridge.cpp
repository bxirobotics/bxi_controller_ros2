#include "bxi_fast_io/fast_io/fast_io_bridge.hpp"
#include "bxi_fast_io/rt_engine/rt_scheduler.hpp"

#include <atomic>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

#ifdef __linux__
#include <pthread.h>
#include <sched.h>
#include <sys/resource.h>
#include <unistd.h>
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

namespace bxi_fast_io {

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
  if (cpu < 0 || cpu >= CPU_SETSIZE) {
    return;
  }
  const long online_cpus = ::sysconf(_SC_NPROCESSORS_ONLN);
  if (online_cpus > 0 && cpu >= online_cpus) {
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

bool IsPreemptRtKernel() {
#ifdef __linux__
  std::ifstream rt_file("/sys/kernel/realtime");
  int val = 0;
  return (rt_file >> val) && (val == 1);
#else
  return false;
#endif
}

void ApplyRealtimePriorityFromEnv(const char* env_name) {
#ifdef __linux__
  const char* raw = std::getenv(env_name);
  if (raw == nullptr || raw[0] == '\0') {
    return;
  }
  char* end = nullptr;
  const long parsed = std::strtol(raw, &end, 10);
  if (end == raw || parsed <= 0) {
    return;
  }
  if (!IsPreemptRtKernel()) {
    (void)setpriority(PRIO_PROCESS, 0, -15);
    return;
  }
  const int min_prio = sched_get_priority_min(SCHED_FIFO);
  const int max_prio = sched_get_priority_max(SCHED_FIFO);
  if (min_prio < 0 || max_prio < 0) {
    return;
  }
  int prio = static_cast<int>(parsed);
  if (prio < min_prio) prio = min_prio;
  if (prio > max_prio) prio = max_prio;
  struct sched_param param {};
  param.sched_priority = prio;
  (void)pthread_setschedparam(pthread_self(), SCHED_FIFO, &param);
#else
  (void)env_name;
#endif
}

}  // namespace

struct FastIoBridge::Impl {
  FastIoState state;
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
  std::atomic<bool> has_published_cmd{false};
  bool cmd_layout_initialized = false;
  std::string last_override_error;
  bool override_waiting_joints_warned = false;

  std::atomic<bool> stopping{false};
  std::thread spin_thread;
};

FastIoBridge::FastIoBridge(
    const std::string& node_name,
    const std::string& topic_prefix,
    const std::string& frame_id,
    const std::string& owner_id,
    int io_cpu) {
  if (node_name.empty()) {
    throw std::invalid_argument("FastIoBridge node_name must not be empty");
  }

  auto impl = std::make_unique<Impl>();
  impl->frame_id = frame_id;
  impl->owner_id = owner_id;
  impl->io_cpu = io_cpu;

  impl->context = std::make_shared<rclcpp::Context>();
  rclcpp::InitOptions init_opts;
  init_opts.shutdown_on_signal = false;
  impl->context->init(0, nullptr, init_opts);

  rclcpp::NodeOptions node_opts;
  node_opts.context(impl->context);
  node_opts.start_parameter_services(false);
  node_opts.start_parameter_event_publisher(false);
  impl->node = std::make_shared<rclcpp::Node>(node_name, node_opts);

  rclcpp::QoS sensor_qos(rclcpp::KeepLast(1));
  sensor_qos.best_effort();
  sensor_qos.durability_volatile();

  Impl* raw = impl.get();

  impl->act_pub = impl->node->create_publisher<communication::msg::ActuatorCmds>(
      topic_prefix + "actuators_cmds", sensor_qos);

#if BXI_HAS_ACTUATOR_STATES_MSG
  impl->actuator_sub =
      impl->node->create_subscription<communication::msg::ActuatorStates>(
          topic_prefix + "actuator_states",
          sensor_qos,
          [raw](communication::msg::ActuatorStates::ConstSharedPtr msg) {
            if (!msg || raw->stopping.load(std::memory_order_relaxed)) {
              return;
            }
            const int64_t ts_ns = RtWallNowNs();
            const int64_t mono_ns = RtMonotonicNowNs();
            raw->state.update_joints(
                msg->name,
                msg->position,
                msg->velocity,
                msg->effort,
                msg->motor_temperature,
                msg->driver_temperature,
                ts_ns,
                mono_ns);
          });
#else
  throw std::runtime_error(
      "communication/msg/actuator_states.hpp was not available at build time");
#endif

  impl->imu_sub = impl->node->create_subscription<sensor_msgs::msg::Imu>(
      topic_prefix + "imu_data",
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
            RtWallNowNs(),
            RtMonotonicNowNs());
      });

  rclcpp::ExecutorOptions exec_opts;
  exec_opts.context = impl->context;
  impl->executor =
      std::make_unique<rclcpp::executors::SingleThreadedExecutor>(exec_opts);
  impl->executor->add_node(impl->node);

  impl->spin_thread = std::thread([raw]() {
    PinCurrentThreadIfRequested(raw->io_cpu);
    ApplyRealtimePriorityFromEnv("BXI_FAST_IO_RT_PRIO");
#ifdef __linux__
    (void)pthread_setname_np(pthread_self(), "bxi-fast-io");
#endif
    try {
      raw->executor->spin();
    } catch (...) {
    }
  });

  impl_ = std::move(impl);
}

FastIoBridge::~FastIoBridge() { close(); }

void FastIoBridge::close() noexcept {
  if (!impl_) {
    return;
  }
  impl_->stopping.store(true, std::memory_order_release);
  try {
    if (impl_->executor) {
      impl_->executor->cancel();
    }
    if (impl_->context && impl_->context->is_valid()) {
      impl_->context->shutdown("bxi_fast_io close");
    }
  } catch (...) {
  }
  if (impl_->spin_thread.joinable()) {
    impl_->spin_thread.join();
  }
  try {
    impl_->override_sub.reset();
    impl_->motion_sub.reset();
#if BXI_HAS_ACTUATOR_STATES_MSG
    impl_->actuator_sub.reset();
#endif
    impl_->imu_sub.reset();
    impl_->act_pub.reset();
    impl_->executor.reset();
    impl_->node.reset();
    impl_->context.reset();
  } catch (...) {
  }
  impl_.reset();
}

bool FastIoBridge::has_published_cmd() const noexcept {
  return impl_ && impl_->has_published_cmd.load(std::memory_order_relaxed);
}

bool FastIoBridge::active() const noexcept {
  return impl_ != nullptr && !impl_->stopping.load(std::memory_order_acquire);
}

int FastIoBridge::io_cpu() const noexcept {
  return impl_ ? impl_->io_cpu : -1;
}

bool FastIoBridge::enable_remote_and_override(
    const std::string& motion_topic,
    const std::string& override_topic,
    double override_timeout_sec,
    double override_release_blend_sec) {
  if (!active() || !impl_->node) {
    return false;
  }
  try {
    std::lock_guard<std::mutex> lock(impl_->sub_setup_mutex);
    impl_->state.motor_override().configure(
        override_timeout_sec, override_release_blend_sec);

    rclcpp::QoS sensor_qos(rclcpp::KeepLast(1));
    sensor_qos.best_effort();
    sensor_qos.durability_volatile();

    Impl* raw = impl_.get();
    if (!motion_topic.empty() && !impl_->motion_sub) {
      impl_->motion_sub =
          impl_->node->create_subscription<communication::msg::MotionCommands>(
              motion_topic,
              rclcpp::QoS(rclcpp::KeepLast(128)).reliable().durability_volatile(),
              [raw](communication::msg::MotionCommands::ConstSharedPtr msg) {
                if (!msg || raw->stopping.load(std::memory_order_relaxed)) {
                  return;
                }
                MotionCommandSample s{};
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
                s.mono_ns = RtMonotonicNowNs();
                raw->state.update_motion_command(s);
              });
    }

    if (!override_topic.empty() && !impl_->override_sub) {
      impl_->override_sub =
          impl_->node->create_subscription<communication::msg::ActuatorCmds>(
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
                    RtMonotonicNowNs(),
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
    return true;
  } catch (...) {
    return false;
  }
}

int32_t FastIoBridge::joint_count() const noexcept {
  return impl_ ? impl_->state.joint_count() : 0;
}

std::vector<std::string> FastIoBridge::joint_names() const {
  return impl_ ? impl_->state.copy_canonical_names() : std::vector<std::string>{};
}

int32_t FastIoBridge::snapshot_joints(
    float* out_pos,
    float* out_vel,
    int32_t expected_dof,
    int64_t* out_timestamp_ns) const noexcept {
  if (!impl_) {
    return -1;
  }
  return impl_->state.snapshot_joints(
      out_pos, out_vel, expected_dof, out_timestamp_ns);
}

int32_t FastIoBridge::snapshot_joints_full(
    float* out_pos,
    float* out_vel,
    float* out_effort,
    int32_t expected_dof,
    uint8_t* out_has_effort,
    int64_t* out_timestamp_ns) const noexcept {
  if (!impl_) {
    return -1;
  }
  return impl_->state.snapshot_joints_full(
      out_pos, out_vel, out_effort, expected_dof, out_has_effort, out_timestamp_ns);
}

int32_t FastIoBridge::snapshot_temperatures(
    float* out_motor_c,
    float* out_driver_c,
    int32_t expected_dof,
    int64_t* out_mono_ns) const noexcept {
  if (!impl_) {
    return -1;
  }
  return impl_->state.snapshot_temperatures(
      out_motor_c, out_driver_c, expected_dof, out_mono_ns);
}

void FastIoBridge::snapshot_imu(ImuSnapshot* out_imu) const noexcept {
  if (out_imu == nullptr) {
    return;
  }
  if (!impl_) {
    *out_imu = ImuSnapshot{};
    return;
  }
  impl_->state.snapshot_imu(out_imu);
}

bool FastIoBridge::snapshot_motion(MotionCommandSample* out_motion) const noexcept {
  if (!impl_ || out_motion == nullptr) {
    return false;
  }
  return impl_->state.snapshot_motion_command(out_motion, RtMonotonicNowNs());
}

bool FastIoBridge::pop_motion_edge(MotionCommandSample* out_motion) noexcept {
  if (!impl_ || out_motion == nullptr) {
    return false;
  }
  return impl_->state.pop_motion_command_edge(out_motion);
}

void FastIoBridge::get_diagnostics(
    FastIoDiagnostics* out_diag, bool reset_window) noexcept {
  if (out_diag == nullptr) {
    return;
  }
  if (!impl_) {
    *out_diag = FastIoDiagnostics{};
    return;
  }
  impl_->state.get_diagnostics(out_diag, reset_window);
}

bool FastIoBridge::publish_cmd(
    const float* pos,
    const float* vel,
    const float* torque,
    const float* kp,
    const float* kd,
    int32_t dof,
    int32_t stamp_sec,
    uint32_t stamp_nanosec) noexcept {
  if (!impl_ || pos == nullptr || vel == nullptr || torque == nullptr ||
      kp == nullptr || kd == nullptr || dof <= 0) {
    return false;
  }
  if (impl_->stopping.load(std::memory_order_acquire) || !impl_->act_pub ||
      !impl_->context || !impl_->context->is_valid()) {
    return false;
  }

  std::lock_guard<std::mutex> lock(impl_->pub_mutex);
  const size_t n = static_cast<size_t>(dof);
  if (!impl_->cmd_layout_initialized ||
      impl_->cmd_msg.actuators_name.size() != n) {
    auto names = impl_->state.copy_canonical_names();
    if (names.size() != n) {
      return false;
    }
    impl_->cmd_msg.header.frame_id = impl_->frame_id;
    impl_->cmd_msg.actuators_name = std::move(names);
    SetOwnerIdIfPresent(impl_->cmd_msg, impl_->owner_id);
    impl_->cmd_msg.pos.resize(n);
    impl_->cmd_msg.vel.resize(n);
    impl_->cmd_msg.torque.resize(n);
    impl_->cmd_msg.kp.resize(n);
    impl_->cmd_msg.kd.resize(n);
    impl_->cmd_layout_initialized = true;
  }

  if (stamp_sec < 0) {
    const int64_t now_ns = RtWallNowNs();
    impl_->cmd_msg.header.stamp.sec = static_cast<int32_t>(now_ns / 1000000000LL);
    impl_->cmd_msg.header.stamp.nanosec =
        static_cast<uint32_t>(now_ns % 1000000000LL);
  } else {
    impl_->cmd_msg.header.stamp.sec = stamp_sec;
    impl_->cmd_msg.header.stamp.nanosec = stamp_nanosec;
  }

  const size_t bytes = n * sizeof(float);
  std::memcpy(impl_->cmd_msg.pos.data(), pos, bytes);
  std::memcpy(impl_->cmd_msg.vel.data(), vel, bytes);
  std::memcpy(impl_->cmd_msg.torque.data(), torque, bytes);
  std::memcpy(impl_->cmd_msg.kp.data(), kp, bytes);
  std::memcpy(impl_->cmd_msg.kd.data(), kd, bytes);

  try {
    impl_->act_pub->publish(impl_->cmd_msg);
    impl_->has_published_cmd.store(true, std::memory_order_relaxed);
  } catch (...) {
    return false;
  }
  return true;
}

FastIoState* FastIoBridge::state() noexcept {
  return impl_ ? &impl_->state : nullptr;
}

const FastIoState* FastIoBridge::state() const noexcept {
  return impl_ ? &impl_->state : nullptr;
}

}  // namespace bxi_fast_io
