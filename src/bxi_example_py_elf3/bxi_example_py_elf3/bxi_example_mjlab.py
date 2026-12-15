import rclpy
from rclpy.node import Node
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
import communication.msg as bxiMsg
import communication.srv as bxiSrv
import nav_msgs.msg 
import sensor_msgs.msg
from threading import Event, Lock
import numpy as np
# import torch
import time
import sys
import os
import math
from collections import deque
from std_msgs.msg import Header

import onnxruntime as ort
from bxi_example_py_elf3.framework.mod_api import MotorFrame
from bxi_example_py_elf3.framework.inference.backends.onnxruntime import periodic_session_options
import onnx
import ast

from bxi_example_py_elf3.elf3.model import ELF3_BODY_JOINTS, ROBOT_NAME as robot_name
from bxi_example_py_elf3.elf3.ros_messages import (
    make_owner_id, motor_command, robot_reset_request, simulation_reset_request,
)

dof_num = ELF3_BODY_JOINTS.dof_num
joint_name = ELF3_BODY_JOINTS.names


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
    
    # Returns roll, pitch, yaw in a NumPy array in radians
    return np.array([roll_x, pitch_y, yaw_z])

def projected_gravity_from_quat(quaternion, gravity=None):
    """计算世界坐标系单位重力 [0, 0, -1] 在机体坐标系中的投影（输入为 [x, y, z, w]）。"""
    x, y, z, w = quaternion
    if gravity is None:
        return np.array(
            [
                2.0 * (w * y - x * z),
                -2.0 * (w * x + y * z),
                2.0 * (x * x + y * y) - 1.0,
            ],
            dtype=np.float32,
        )
    gx, gy, gz = gravity
    # R^T @ g for quaternion (x, y, z, w)
    r00 = 1.0 - 2.0 * (y * y + z * z)
    r01 = 2.0 * (x * y - w * z)
    r02 = 2.0 * (x * z + w * y)
    r10 = 2.0 * (x * y + w * z)
    r11 = 1.0 - 2.0 * (x * x + z * z)
    r12 = 2.0 * (y * z - w * x)
    r20 = 2.0 * (x * z - w * y)
    r21 = 2.0 * (y * z + w * x)
    r22 = 1.0 - 2.0 * (x * x + y * y)
    return np.array(
        [
            r00 * gx + r10 * gy + r20 * gz,
            r01 * gx + r11 * gy + r21 * gz,
            r02 * gx + r12 * gy + r22 * gz,
        ],
        dtype=np.float32,
    )

class BxiExample(Node):

    def __init__(self):

        super().__init__('bxi_example_py')
        
        self.declare_parameter('/topic_prefix', 'default_value')
        self.topic_prefix = self.get_parameter('/topic_prefix').get_parameter_value().string_value

        self.declare_parameter('/onnx_file', 'default_value')
        self.onnx_file = self.get_parameter('/onnx_file').get_parameter_value().string_value
        self.get_logger().info(
            f"[RL] 启动 mjlab 控制器 topic_prefix={self.topic_prefix} onnx_file={self.onnx_file}"
        )

        qos = QoSProfile(depth=1, durability=qos_profile_sensor_data.durability, reliability=qos_profile_sensor_data.reliability)
        
        self.act_pub = self.create_publisher(bxiMsg.ActuatorCmds, self.topic_prefix+'actuators_cmds', qos)  # CHANGE
        
        self.odom_sub = self.create_subscription(nav_msgs.msg.Odometry, self.topic_prefix+'odom', self.odom_callback, qos)
        # self.joint_sub = self.create_subscription(sensor_msgs.msg.JointState, self.topic_prefix+'joint_states', self.joint_callback, qos)
        self.actuator_sub = self.create_subscription(bxiMsg.ActuatorStates, self.topic_prefix+'actuator_states', self.actuator_callback, qos)
        self.imu_sub = self.create_subscription(sensor_msgs.msg.Imu, self.topic_prefix+'imu_data', self.imu_callback, qos)
        self.touch_sub = self.create_subscription(bxiMsg.TouchSensor, self.topic_prefix+'touch_sensor', self.touch_callback, qos)
        self.joy_sub = self.create_subscription(bxiMsg.MotionCommands, 'motion_commands', self.joy_callback, qos)

        self.rest_srv = self.create_client(bxiSrv.RobotReset, self.topic_prefix+'robot_reset')
        self.sim_rest_srv = self.create_client(bxiSrv.SimulationReset, self.topic_prefix+'sim_reset')
        
        self.timer_callback_group_1 = MutuallyExclusiveCallbackGroup()
        
        model = onnx.load(self.onnx_file)
        metadata = {}
        for prop in model.metadata_props:
            metadata[prop.key] = prop.value
        # print(model.metadata_props)
        
        self.num_action = dof_num
        self.num_obs = 96
        
        self.get_logger().debug(
            f"[RL] 已加载 ONNX 模型元数据 keys={','.join(sorted(metadata.keys()))}"
        )
        self.joint_names = metadata["joint_names"]
        self.joint_stiffness = np.array(ast.literal_eval(metadata["joint_stiffness"]), dtype=np.float32)
        self.joint_damping = np.array(ast.literal_eval(metadata["joint_damping"]), dtype=np.float32)
        self.action_scale = np.array(ast.literal_eval(metadata["action_scale"]), dtype=np.float32)
        self.default_joint_pos = np.array(ast.literal_eval(metadata["default_joint_pos"]), dtype=np.float32)
        # self.default_joint_pos[[7,13]] += 0.05
        # exit()

        self.lock_in = Lock()
        self.lock_ou = self.lock_in #Lock()
        self.qpos = np.zeros(self.num_action,dtype=np.double)
        self.qvel = np.zeros(self.num_action,dtype=np.double)
        self.omega = np.zeros(3,dtype=np.double)
        self.quat = np.zeros(4,dtype=np.double)
        
        self.target_q = np.zeros(self.num_action, dtype=np.double)
        self.action = np.zeros(self.num_action, dtype=np.double)

        policy_input = np.zeros([1, self.num_obs], dtype=np.float32)
        self.get_logger().debug("[RL] 开始执行策略预热推理")

        self.initialize_onnx(self.onnx_file)
        self.action[:] = self.inference_step(policy_input)

        self.vx = 0.0
        self.vy = 0
        self.dyaw = 0

        self.owner_id = make_owner_id(self.get_name())
        self._lock_acquired = False
        self._emergency_stopped = False
        self.step = 0
        self.loop_count = 0
        self.dt = 0.02  # loop @50Hz
        self.inference_period = self.dt
        self.inference_timeout_tolerance = 0.001
        self.last_inference_frame_time = None
        self.inference_timeout_count = 0
        self._next_inference_timeout_log = 0.0
        self._suppressed_inference_timeouts = 0
        self.timer = self.create_timer(self.dt, self.timer_callback, callback_group=self.timer_callback_group_1)

    # 初始化部分（完整版）
    def initialize_onnx(self, model_path):
        started = time.perf_counter()
        # 配置执行提供者（根据硬件选择最优后端）
        providers = [
            'CUDAExecutionProvider',  # 优先使用GPU
            'CPUExecutionProvider'    # 回退到CPU
        ] if ort.get_device() == 'GPU' else ['CPUExecutionProvider']
        
        # 启用线程优化配置
        options = periodic_session_options()
        
        # 创建推理会话
        try:
            self.session = ort.InferenceSession(
                model_path,
                providers=providers,
                sess_options=options
            )
        except Exception as exc:
            self.get_logger().error(
                f"[RL] 推理模型加载失败 path={model_path} backend=onnxruntime err={exc}"
            )
            raise
        
        # 预存输入输出信息
        self.input_info = self.session.get_inputs()[0]
        self.output_info = self.session.get_outputs()[0]
        
        # 预分配输入内存（可选，适合固定输入尺寸）
        self.input_buffer = np.zeros(
            self.input_info.shape,
            dtype=np.float32
        )
        dur_ms = (time.perf_counter() - started) * 1000.0
        active_providers = ",".join(self.session.get_providers())
        self.get_logger().info(
            f"[RL] 推理模型加载完成 path={model_path} backend=onnxruntime "
            f"providers={active_providers} dur_ms={dur_ms:.1f}"
        )

    # 循环推理部分（极速版）
    def inference_step(self, obs_data):
        # 使用预分配内存（如果适用）
        np.copyto(self.input_buffer, obs_data)  # 比直接赋值更安全
        
        # 极简推理（比原版快5-15%）
        return self.session.run(
            [self.output_info.name], 
            {self.input_info.name: self.input_buffer}
        )[0][0]  # 直接获取第一个输出的第一个样本
 
    def timer_callback(self):
        
        # ptyhon 与 rclpy 多线程不太友好，这里使用定时间+简易状态机运行a
        if self.step == 0:
            if not self.robot_reset(1, False, lease_timeout_ms=15000, timeout_sec=10.0):
                rclpy.try_shutdown()
                return
            self._lock_acquired = True
            self.get_logger().info(f"[RL] 硬件上电抢锁成功 step=1 owner={self.owner_id}")
            self.step = 1
            return
        elif self.step == 1 and self.loop_count >= (10./self.dt): # 延迟10s
            if not self.robot_reset(2, True):
                rclpy.try_shutdown()
                return
            self.get_logger().info(f"[RL] 硬件复位完成，进入控制态 step=2 owner={self.owner_id}")
            self.loop_count = 0
            self.step = 2
            self.reset_inference_timeout_monitor()
            return
        
        if self.step == 1:
            soft_start = self.loop_count/(1./self.dt) # 1秒关节缓启动
            if soft_start > 1:
                soft_start = 1
                
            soft_joint_kp = self.joint_stiffness * soft_start #* 0.2
            soft_joint_kd = self.joint_damping #* 0.2
                
            frame = MotorFrame(ELF3_BODY_JOINTS, self.default_joint_pos, soft_joint_kp, soft_joint_kd)
            self.act_pub.publish(motor_command(frame, self.get_clock().now().to_msg(), owner_id=self.owner_id))
            
        elif self.step == 2:
            with self.lock_in:
                q = self.qpos.copy()
                dq = self.qvel.copy()
                quat = self.quat.copy()
                omega = self.omega.copy()
                
                x_vel_cmd = self.vx
                y_vel_cmd = self.vy
                yaw_vel_cmd = self.dyaw
            
            obs = np.zeros([1, self.num_obs], dtype=np.float32)
            
            eu_ang = quaternion_to_euler_array(quat)
            projected_gravity = projected_gravity_from_quat(quat)
            
            #check safe
            limit_rad = math.pi / 3.0
            if (np.abs(eu_ang[0]) > limit_rad) or (np.abs(eu_ang[1]) > limit_rad):
                roll_deg = math.degrees(float(eu_ang[0]))
                pitch_deg = math.degrees(float(eu_ang[1]))
                limit_deg = math.degrees(limit_rad)
                self._emergency_stopped = True
                self.get_logger().fatal(
                    f"[RL] 机身倾角超限，触发急停并释放硬件锁 "
                    f"roll={roll_deg:.1f} pitch={pitch_deg:.1f} limit={limit_deg:.1f}"
                )
                try:
                    zeros = np.zeros(self.num_action, dtype=np.float32)
                    safe_frame = MotorFrame(
                        ELF3_BODY_JOINTS, zeros, zeros, zeros, zeros, zeros
                    )
                    self.act_pub.publish(
                        motor_command(
                            safe_frame,
                            self.get_clock().now().to_msg(),
                            owner_id=self.owner_id,
                        )
                    )
                except Exception:
                    pass
                try:
                    self.timer.cancel()
                except Exception:
                    pass
                self.release_hardware_lock(timeout_sec=1.5)
                rclpy.try_shutdown()
                return

            obs[0, :3] = omega
            obs[0, 3:6] = projected_gravity
            obs[0, 6:6+self.num_action] = (q-self.default_joint_pos)
            obs[0, 6+(self.num_action*1):6+(self.num_action*2)] = dq
            obs[0, 6+(self.num_action*2):6+(self.num_action*3)] = self.action

            obs[0, -3] = x_vel_cmd 
            obs[0, -2] = y_vel_cmd
            obs[0, -1] = yaw_vel_cmd

            self.action[:] = self.inference_step(obs)
            self.check_inference_frame_timeout()
            self.target_q = self.action * self.action_scale
            qpos = self.default_joint_pos + self.target_q
            
            kp = self.joint_stiffness #* 0.9
            kd = self.joint_damping #* 0.2
            
            frame = MotorFrame(ELF3_BODY_JOINTS, qpos, kp, kd)
            self.act_pub.publish(motor_command(frame, self.get_clock().now().to_msg(), owner_id=self.owner_id))

        self.loop_count += 1

    def robot_reset(self, reset_step, release, *, lease_timeout_ms=0, timeout_sec=2.0):
        req = robot_reset_request(
            reset_step, release, owner_id=self.owner_id, lease_timeout_ms=lease_timeout_ms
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
            active = getattr(response, 'active_owner_id', '') if response else ''
            msg = getattr(response, 'message', '') if response else 'empty response'
            error_code = getattr(response, 'error_code', -1) if response else -1
            if '\n' in msg:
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

        msg = getattr(response, 'message', '')
        if msg:
            if '\n' in msg:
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
            self.get_logger().warning(f"[RL] 退出时释放硬件锁失败 owner={self.owner_id} err={exc}")
        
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
    
    def joint_callback(self, msg):
        joint_pos = msg.position
        joint_vel = msg.velocity
        joint_tor = msg.effort
        
        with self.lock_in:
            self.qpos[:] = joint_pos[: self.num_action]
            self.qvel[:] = joint_vel[: self.num_action]

    def actuator_callback(self, msg):
        joint_pos = msg.position
        joint_vel = msg.velocity
        joint_tor = msg.effort
        drv_temperature = msg.driver_temperature
        motor_temperature = msg.motor_temperature
        
        with self.lock_in:
            self.qpos[:] = joint_pos[: self.num_action]
            self.qvel[:] = joint_vel[: self.num_action]

    def joy_callback(self, msg):
        with self.lock_in:
            self.vx = msg.vel_des.x * 3
            self.vx = np.clip(self.vx, -2.0, 3.0)
            self.vy = msg.vel_des.y * 2
            self.dyaw = msg.yawdot_des * 2
        
    def imu_callback(self, msg):
        quat = msg.orientation
        avel = msg.angular_velocity
        acc = msg.linear_acceleration

        quat_tmp1 = np.array([quat.x, quat.y, quat.z, quat.w]).astype(np.double)

        with self.lock_in:
            self.quat = quat_tmp1
            self.omega = np.array([avel.x, avel.y, avel.z])

    def touch_callback(self, msg):
        foot_force = msg.value
        
    def odom_callback(self, msg): # 全局里程计（上帝视角，仅限仿真使用）
        base_pose = msg.pose
        base_twist = msg.twist

    # ---------------------------------------------------------------------------- #
    #                                     工具类函数                                    #
    # ---------------------------------------------------------------------------- #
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
    
    executor = MultiThreadedExecutor(num_threads=3)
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
        
if __name__ == '__main__':
    main()
    
