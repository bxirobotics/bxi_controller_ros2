import ast
import math
import sys
from threading import Event
import time

import communication.msg as bxiMsg
import communication.srv as bxiSrv
import nav_msgs.msg
import numpy as np
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data

from bxi_example_py_elf3.elf3.fast_io import FastIoBridge
from bxi_example_py_elf3.elf3.model import (
    ELF3_BODY_JOINTS,
    ELF3_COMMAND_DEFAULTS,
    ROBOT_NAME as robot_name,
)
from bxi_example_py_elf3.elf3.ros_messages import (
    make_owner_id,
    robot_reset_request,
    simulation_reset_request,
)
from bxi_example_py_elf3.framework.joints import (
    CompiledCommandBinding,
    CompiledJointMap,
    JointLayout,
    JointParameterSet,
    JointStateBuffer,
)
from bxi_example_py_elf3.framework.mod_api import MotorFrame
from bxi_example_py_elf3.framework.runtime.native_engine import (
    create_normal_kernel,
    resolve_native_model,
)


def quaternion_to_euler_array(quat):
    # Ensure quaternion is in the correct format [x, y, z, w]
    x, y, z, w = quat

    # Roll (x-axis rotation)
    t0 = +2.0 * (w * x + y * z)
    t1 = +1.0 - 2.0 * (x * x + y * y)
    roll_x = np.arctan2(t0, t1)

    # Pitch (y-axis rotation)
    t2 = +2.0 * (w * y - z * x)
    t2 = np.clip(t2, -1.0, 1.0)
    pitch_y = np.arcsin(t2)

    # Yaw (z-axis rotation)
    t3 = +2.0 * (w * z + x * y)
    t4 = +1.0 - 2.0 * (y * y + z * z)
    yaw_z = np.arctan2(t3, t4)

    return np.array([roll_x, pitch_y, yaw_z])


class BxiExample(Node):
    def __init__(self):
        super().__init__("bxi_example_py")

        self.declare_parameter("/topic_prefix", "default_value")
        self.topic_prefix = (
            self.get_parameter("/topic_prefix").get_parameter_value().string_value
        )

        self.declare_parameter("/onnx_file", "default_value")
        self.onnx_file = (
            self.get_parameter("/onnx_file").get_parameter_value().string_value
        )
        self.get_logger().info(
            f"[RL] 启动 mjlab 控制器 topic_prefix={self.topic_prefix} onnx_file={self.onnx_file}"
        )

        self.owner_id = make_owner_id(self.get_name())
        self._lock_acquired = False
        self._emergency_stopped = False

        qos = QoSProfile(
            depth=1,
            durability=qos_profile_sensor_data.durability,
            reliability=qos_profile_sensor_data.reliability,
        )
        self.odom_sub = self.create_subscription(
            nav_msgs.msg.Odometry, self.topic_prefix + "odom", self.odom_callback, qos
        )
        self.touch_sub = self.create_subscription(
            bxiMsg.TouchSensor,
            self.topic_prefix + "touch_sensor",
            self.touch_callback,
            qos,
        )
        self.rest_srv = self.create_client(
            bxiSrv.RobotReset, self.topic_prefix + "robot_reset"
        )
        self.sim_rest_srv = self.create_client(
            bxiSrv.SimulationReset, self.topic_prefix + "sim_reset"
        )

        # High-rate sensor/remote/command I/O runs in C++ FastIoBridge (0-GIL).
        self._fast_io = FastIoBridge.create(
            node_name=f"{self.get_name()}_fast_io",
            topic_prefix=self.topic_prefix,
            frame_id=robot_name,
            owner_id=self.owner_id,
        )
        if not self._fast_io.enable_remote_and_override(
            motion_topic="motion_commands",
            override_topic="",
            override_timeout_sec=0.2,
            override_release_blend_sec=0.2,
        ):
            raise RuntimeError("failed to enable C++ motion_commands subscription")
        self.get_logger().info(
            f"[RL] 已启用 C++ 快速 I/O 桥接 topic_prefix={self.topic_prefix} "
            f"io_cpu={self._fast_io.io_cpu}"
        )

        model_info = resolve_native_model(self.onnx_file)
        metadata = model_info.metadata
        self.get_logger().debug(
            f"[RL] 已加载 ONNX 模型元数据 keys={','.join(sorted(metadata.keys()))}"
        )
        model_layout = JointLayout.create(
            tuple(name.strip() for name in metadata["joint_names"].split(",")),
            label="MJLab policy",
        )
        params = JointParameterSet.from_arrays(
            model_layout,
            default_position=ast.literal_eval(metadata["default_joint_pos"]),
            kp=ast.literal_eval(metadata["joint_stiffness"]),
            kd=ast.literal_eval(metadata["joint_damping"]),
            action_scale=ast.literal_eval(metadata["action_scale"]),
        )
        self._model_cmd = MotorFrame(
            model_layout, params.default_position.copy(), params.kp, params.kd
        )
        self._robot_cmd = None

        started = time.perf_counter()
        self._policy = create_normal_kernel(
            model_info,
            params.default_position,
            params.kp,
            params.kd,
            params.action_scale,
        )
        dur_ms = (time.perf_counter() - started) * 1000.0
        self.get_logger().info(
            f"[RL] C++ 推理核加载完成 path={self.onnx_file} "
            f"backend={self._policy.backend_label} dur_ms={dur_ms:.1f}"
        )

        self.qpos = np.zeros(model_layout.dof_num, dtype=np.float32)
        self.qvel = np.zeros(model_layout.dof_num, dtype=np.float32)
        self.omega = np.zeros(3, dtype=np.float64)
        self.quat_xyzw = np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float64)
        self.quat_wxyz = np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
        self.linear_accel = np.zeros(3, dtype=np.float64)
        self.cmd_vel = np.zeros(3, dtype=np.float32)

        # Warm up the native kernel once without advancing policy state.
        self._policy.reset(
            params.default_position,
            self.qvel,
            self.quat_wxyz,
            self.omega,
            self.cmd_vel,
        )
        self._policy.step_into(
            params.default_position,
            self.qvel,
            self.quat_wxyz,
            self.omega,
            self.cmd_vel,
            None,
            0.02,
            False,
            False,
            np.empty_like(self.qpos),
            None,
        )

        self.step = 0
        self.loop_count = 0
        self.dt = 0.02  # loop @50Hz
        self.inference_period = self.dt
        self.inference_timeout_tolerance = 0.001
        self.last_inference_frame_time = None
        self.inference_timeout_count = 0
        self._next_inference_timeout_log = 0.0
        self._suppressed_inference_timeouts = 0
        self.timer_callback_group_1 = MutuallyExclusiveCallbackGroup()
        self.timer = self.create_timer(
            self.dt, self.timer_callback, callback_group=self.timer_callback_group_1
        )

    def destroy_node(self):
        self._policy = None
        fast_io = getattr(self, "_fast_io", None)
        if fast_io is not None:
            try:
                fast_io.close()
            except Exception as exc:
                self.get_logger().warning(f"[RL] 清理 C++ 快速 I/O 失败 err={exc}")
        return super().destroy_node()

    def _bind_joint_layout(self, names):
        # FastIO 保留反馈帧的完整顺序，推理核只使用模型声明的关节。
        robot = JointLayout.create(names, label="FastIO feedback")
        model = self._model_cmd.layout
        self._observation_map = CompiledJointMap.compile(robot, model)
        self._command_map = CompiledCommandBinding(model, robot, ELF3_COMMAND_DEFAULTS)
        self._robot_state = JointStateBuffer(robot, dtype=np.float32)
        self._robot_cmd = MotorFrame.empty(robot)

    def _stop_control(self, reason):
        self._emergency_stopped = True
        self.get_logger().fatal(f"[RL] {reason}，停止控制并释放硬件锁")
        self.timer.cancel()
        if self._robot_cmd is not None:
            zeros = np.zeros_like(self._robot_cmd.qpos)
            try:
                if not self._fast_io.publish_cmd(zeros, zeros, zeros, zeros, zeros):
                    self.get_logger().warning("[RL] 发送零力矩命令失败")
            except Exception as exc:
                self.get_logger().warning(f"[RL] 发送零力矩命令失败 err={exc}")
        self.release_hardware_lock(timeout_sec=1.5)
        rclpy.try_shutdown()

    def timer_callback(self):
        if self.step == 0:
            if not self.robot_reset(1, False, lease_timeout_ms=15000, timeout_sec=10.0):
                rclpy.try_shutdown()
                return
            self._lock_acquired = True
            self.get_logger().info(f"[RL] 硬件上电抢锁成功 step=1 owner={self.owner_id}")
            self.step = 1
            self._joint_wait_started = time.monotonic()
            return
        if self._robot_cmd is None:
            names = self._fast_io.read_joint_names()
            if not names:
                # 在 15s 启动租期内给软启动保留 10s。
                if time.monotonic() - self._joint_wait_started >= 5.0:
                    self._stop_control("等待关节反馈超时")
                return
            try:
                self._bind_joint_layout(names)
            except ValueError as exc:
                self._stop_control(f"关节配置不匹配 err={exc}")
                return

        finish_startup = self.step == 1 and self.loop_count >= (10.0 / self.dt)
        if finish_startup and not self.robot_reset(2, True):
            self._stop_control("硬件复位失败")
            return
        if self.step == 2 or finish_startup:
            state = self._robot_state
            if self._fast_io.snapshot_joints_into(state.position, state.velocity) is None:
                self._stop_control("读取关节反馈失败")
                return
            self._observation_map.map_into(state.position, self.qpos)
            self._observation_map.map_into(state.velocity, self.qvel)
            self._fast_io.snapshot_imu_into(
                self.quat_xyzw, self.quat_wxyz, self.omega, self.linear_accel
            )

        if finish_startup:
            self.get_logger().info(
                f"[RL] 硬件复位完成，进入控制态 step=2 owner={self.owner_id}"
            )
            self.loop_count = 0
            self.step = 2
            self._policy.reset(
                self.qpos, self.qvel, self.quat_wxyz, self.omega, self.cmd_vel
            )
            self.reset_inference_timeout_monitor()
            return

        if self.step == 2:
            motion = self._fast_io.snapshot_motion()
            if motion is not None:
                vel = motion.vel_des
                self.cmd_vel[0] = float(np.clip(vel[0] * 3.0, -2.0, 3.0))
                self.cmd_vel[1] = float(vel[1] * 2.0)
                self.cmd_vel[2] = float(vel[2] * 2.0)

            eu_ang = quaternion_to_euler_array(self.quat_xyzw)
            limit_rad = math.pi / 3.0
            if (np.abs(eu_ang[0]) > limit_rad) or (np.abs(eu_ang[1]) > limit_rad):
                roll_deg = math.degrees(float(eu_ang[0]))
                pitch_deg = math.degrees(float(eu_ang[1]))
                limit_deg = math.degrees(limit_rad)
                self._stop_control(
                    f"机身倾角超限，触发急停 "
                    f"roll={roll_deg:.1f} pitch={pitch_deg:.1f} limit={limit_deg:.1f}"
                )
                return

            self._policy.step_into(
                self.qpos,
                self.qvel,
                self.quat_wxyz,
                self.omega,
                self.cmd_vel,
                None,
                self.dt,
                True,
                True,
                self._model_cmd.qpos,
                None,
            )
            self.check_inference_frame_timeout()
        cmd = self._robot_cmd
        self._command_map.resolve_into(self._model_cmd, cmd)
        if self.step == 1:
            cmd.kp[:] *= min(1.0, self.loop_count * self.dt)
        if not self._fast_io.publish_cmd(cmd.qpos, cmd.vel, cmd.torque, cmd.kp, cmd.kd):
            self._stop_control("发送关节命令失败")
            return
        self.loop_count += 1

    def robot_reset(self, reset_step, release, *, lease_timeout_ms=0, timeout_sec=2.0):
        req = robot_reset_request(
            reset_step,
            release,
            owner_id=self.owner_id,
            lease_timeout_ms=lease_timeout_ms,
        )

        wait_started = time.monotonic()
        next_wait_log = 0.0
        while not self.rest_srv.wait_for_service(timeout_sec=0.5):
            if not rclpy.ok():
                return False
            now = time.monotonic()
            if now >= next_wait_log:
                elapsed = now - wait_started
                if elapsed >= 10.0:
                    self.get_logger().warning(
                        f"[RL] 硬件复位服务长时间不可用，继续等待 "
                        f"service={self.topic_prefix}robot_reset elapsed={elapsed:.1f}s"
                    )
                else:
                    self.get_logger().info(
                        f"[RL] 等待硬件复位服务就绪 service={self.topic_prefix}robot_reset"
                    )
                next_wait_log = now + 5.0

        call_started = time.monotonic()
        done = Event()
        future = self.rest_srv.call_async(req)
        future.add_done_callback(lambda _f: done.set())
        if not done.wait(timeout=timeout_sec):
            dur_ms = (time.monotonic() - call_started) * 1000.0
            self.get_logger().error(
                f"[RL] 硬件复位请求超时 step={reset_step} owner={self.owner_id} "
                f"timeout={timeout_sec:.1f}s dur_ms={dur_ms:.0f}"
            )
            return False
        dur_ms = (time.monotonic() - call_started) * 1000.0
        try:
            response = future.result()
        except Exception as exc:
            self.get_logger().error(
                f"[RL] 硬件复位调用失败 step={reset_step} owner={self.owner_id} "
                f"dur_ms={dur_ms:.0f} err={exc}"
            )
            return False
        if response is None or not response.is_success:
            active = getattr(response, "active_owner_id", "") if response else ""
            msg = getattr(response, "message", "") if response else "empty response"
            error_code = getattr(response, "error_code", -1) if response else -1
            if "\n" in msg:
                self.get_logger().error(
                    f"[RL] 硬件复位被拒绝 step={reset_step} code={error_code} "
                    f"owner={self.owner_id} active_owner={active!r} dur_ms={dur_ms:.0f}\n{msg}"
                )
            else:
                self.get_logger().error(
                    f"[RL] 硬件复位被拒绝 step={reset_step} code={error_code} "
                    f"owner={self.owner_id} active_owner={active!r} dur_ms={dur_ms:.0f} detail={msg}"
                )
            self._lock_acquired = False
            return False

        msg = getattr(response, "message", "")
        if msg:
            if "\n" in msg:
                self.get_logger().info(
                    f"[RL] 硬件复位响应 step={reset_step} owner={self.owner_id} dur_ms={dur_ms:.0f}\n{msg}"
                )
            else:
                self.get_logger().info(
                    f"[RL] 硬件复位响应 step={reset_step} owner={self.owner_id} dur_ms={dur_ms:.0f} detail={msg}"
                )
        return True

    def release_hardware_lock(self, timeout_sec=3.0):
        if not self._lock_acquired:
            return
        self._lock_acquired = False
        if not self.context.ok() or not self.rest_srv.service_is_ready():
            self.get_logger().warning(
                f"[RL] 退出时跳过释放硬件锁，复位服务不可用 owner={self.owner_id}"
            )
            return
        req = robot_reset_request(0, False, owner_id=self.owner_id)
        started = time.monotonic()
        done = Event()
        try:
            future = self.rest_srv.call_async(req)
            future.add_done_callback(lambda _f: done.set())
            if not done.wait(timeout=timeout_sec):
                self.get_logger().warning(
                    f"[RL] 退出释放硬件锁超时 owner={self.owner_id} timeout={timeout_sec:.1f}s"
                )
                return
            response = future.result()
            dur_ms = (time.monotonic() - started) * 1000.0
            if response is not None and not response.is_success:
                self.get_logger().warning(
                    f"[RL] 退出释放硬件锁被拒绝 owner={self.owner_id} "
                    f"code={getattr(response, 'error_code', -1)} dur_ms={dur_ms:.0f}"
                )
                return
            self.get_logger().info(
                f"[RL] 退出已释放硬件锁 owner={self.owner_id} dur_ms={dur_ms:.0f}"
            )
        except Exception as exc:
            self.get_logger().warning(
                f"[RL] 退出时释放硬件锁失败 owner={self.owner_id} err={exc}"
            )

    def sim_robot_reset(self):
        req = simulation_reset_request(ELF3_BODY_JOINTS)

        wait_started = time.monotonic()
        next_wait_log = 0.0
        while not self.sim_rest_srv.wait_for_service(timeout_sec=0.5):
            if not rclpy.ok():
                return
            now = time.monotonic()
            if now >= next_wait_log:
                elapsed = now - wait_started
                if elapsed >= 10.0:
                    self.get_logger().warning(
                        f"[RL] 仿真复位服务长时间不可用，继续等待 "
                        f"service={self.topic_prefix}sim_reset elapsed={elapsed:.1f}s"
                    )
                else:
                    self.get_logger().info(
                        f"[RL] 等待仿真复位服务就绪 service={self.topic_prefix}sim_reset"
                    )
                next_wait_log = now + 5.0

        self.sim_rest_srv.call_async(req)

    def touch_callback(self, msg):
        _ = msg.value

    def odom_callback(self, msg):  # 全局里程计（上帝视角，仅限仿真使用）
        _ = msg.pose
        _ = msg.twist

    def reset_inference_timeout_monitor(self):
        self.last_inference_frame_time = None
        self.inference_timeout_count = 0
        self._next_inference_timeout_log = 0.0
        self._suppressed_inference_timeouts = 0

    def check_inference_frame_timeout(self):
        now = time.perf_counter()
        last = self.last_inference_frame_time
        self.last_inference_frame_time = now
        if last is None or self.inference_period <= 0.0:
            return

        frame_delay = now - last
        timeout_threshold = self.inference_period + self.inference_timeout_tolerance
        if frame_delay <= timeout_threshold:
            return

        self.inference_timeout_count += 1
        if now < self._next_inference_timeout_log:
            self._suppressed_inference_timeouts += 1
            return
        suppressed = self._suppressed_inference_timeouts
        self._suppressed_inference_timeouts = 0
        self._next_inference_timeout_log = now + 5.0
        self.get_logger().warning(
            f"[RL] 推理周期超时 delay_ms={frame_delay * 1000.0:.2f} "
            f"limit_ms={self.inference_period * 1000.0:.2f} "
            f"over_ms={(frame_delay - self.inference_period) * 1000.0:.2f} "
            f"count={self.inference_timeout_count} suppressed={suppressed}"
        )


def main(args=None):
    rclpy.init(args=args)
    node = BxiExample()

    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)

    emergency_stopped = False
    try:
        executor.spin()
    finally:
        emergency_stopped = bool(getattr(node, "_emergency_stopped", False))
        node.release_hardware_lock()
        executor.shutdown()
        node.destroy_node()

    if rclpy.ok():
        rclpy.shutdown()
    if emergency_stopped:
        sys.exit(1)


if __name__ == "__main__":
    main()
