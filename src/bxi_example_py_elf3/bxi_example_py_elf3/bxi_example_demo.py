from bxi_example_py_elf3.framework.platform.cpu_affinity import (
    bootstrap_process_scheduling,
    CpuAffinityPlan,
)

_CPU_AFFINITY_PLAN = bootstrap_process_scheduling()

import rclpy
from rclpy.node import Node
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile, qos_profile_sensor_data
import communication.msg as bxiMsg
import communication.srv as bxiSrv
import nav_msgs.msg
import sensor_msgs.msg
from threading import Event, Lock
import numpy as np

import time
import json
import math
import os
from collections import deque
from pathlib import Path
from std_msgs.msg import String
from ament_index_python.packages import get_package_share_directory

from bxi_example_py_elf3.framework.runtime.state_machine import load_state_machine_config
from bxi_example_py_elf3.framework.joints import (
    JointLayout,
    JointStateBuffer,
    NamedJointCommandOverride,
)
from bxi_example_py_elf3.framework.mod_api import MotorFrame
from bxi_example_py_elf3.imu_freshness import ImuStampObserver
from bxi_example_py_elf3.imu_diagnostics import ImuReceiveDiagnostics
from bxi_example_py_elf3.framework.platform.status import CachedGraphStatusEncoder
from bxi_example_py_elf3.framework.platform import (
    NamedJointStateSource,
    RobotControlRuntime,
    RobotObservation,
)

from bxi_example_py_elf3.elf3.fast_io import FastIoBridge
from bxi_example_py_elf3.elf3.model import ELF3_COMMAND_DEFAULTS, ROBOT_NAME as robot_name
from bxi_example_py_elf3.elf3.ros_messages import (
    make_owner_id, motor_command, robot_reset_request,
)


class BxiExample(Node):
    def __init__(self, *, cpu_affinity_plan: CpuAffinityPlan):
        super().__init__("bxi_example_py")

        self._shutting_down = Event()
        # Context shutdown callbacks must never join workers or log.
        self.context.on_shutdown(self._begin_shutdown)
        self._imu_diagnostics = ImuReceiveDiagnostics()

        # 加载运行参数
        self.load_files()

        self._motor_override = NamedJointCommandOverride(
            timeout_sec=self.motor_override_timeout_sec,
            release_blend_sec=self.motor_override_release_blend_sec,
        )
        self._motor_override_last_names: tuple[str, ...] = ()
        self._motor_override_last_error = ""
        self._motor_override_waiting_for_joints_warned = False

        self.owner_id = make_owner_id(self.get_name())
        self._fast_io: FastIoBridge | None = None
        self._fast_io_layout: JointLayout | None = None

        # 订阅发布ros主题
        self.init_pub_sub()

        # 机器人状态变量(robot states)
        # Immutable callback sample, ordered as orientation (xyzw), gyro, acceleration.
        self._imu_sample = ((0.0,) * 4, (0.0,) * 3, (0.0,) * 3)
        self._imu_received = False
        self._imu_last_received_at = None
        self._imu_protection_latched = False
        self._next_imu_protection_err_log = 0.0
        self._suppressed_imu_protection_errs = 0
        self._imu_invalid_frame_count = 0
        self._next_imu_invalid_warning = 0.0
        self._imu_stamp_observer = ImuStampObserver()
        self._next_imu_stamp_warning = 0.0
        self._imu_stamp_warning_count = 0
        self._imu_startup_started_at = None
        self._imu_startup_timeout_logged = False
        self._next_imu_startup_warning = 0.0
        self.raw_cmd_vel = np.zeros(3, dtype=np.float32)
        self.pending_remote_events = deque()
        self._joint_source = NamedJointStateSource(dtype=np.float32)
        self._joint_received = False
        self._bad_joint_state_warned = False
        self._joint_snapshot: JointStateBuffer | None = None
        self._quat_xyzw_snapshot = np.zeros(4, dtype=np.float64)
        self._quat_wxyz_snapshot = np.zeros(4, dtype=np.float64)
        self._omega_snapshot = np.zeros(3, dtype=np.float64)
        self._linear_acceleration_snapshot = np.zeros(3, dtype=np.float64)
        self._cmd_snapshot = np.zeros(3, dtype=np.float32)
        self._observation: RobotObservation | None = None

        # 控制循环初始化
        self._lock_acquired = False
        self.step = 0
        self._second_reset_at = 0.0
        self.runtime = RobotControlRuntime(
            self.state_machine_config,
            built_in_mod_root=self.package_share / "mods",
            command_defaults=ELF3_COMMAND_DEFAULTS,
            ros_node=self,
            platform=self,
            cpu_affinity_plan=cpu_affinity_plan,
            fatal_callback=self._on_control_fatal,
        )
        # Drop duplicate Python subscriptions when C++ fast_io owns remote & override I/O.
        native_coord = getattr(self.runtime, "_native_coordinator", None)
        if native_coord is not None and getattr(native_coord, "_c_remote_active", False):
            if self.joy_sub is not None:
                self.destroy_subscription(self.joy_sub)
                self.joy_sub = None
            if self.motor_override_sub is not None:
                self.destroy_subscription(self.motor_override_sub)
                self.motor_override_sub = None
        self._state_machine_info_encoder = CachedGraphStatusEncoder()
        self.state_machine_info_timer = None
        self.imu_diagnostics_timer = self.create_timer(
            30.0, self._report_imu_diagnostics,
            callback_group=self.status_callback_group,
        )
        if self.state_machine_info_hz > 0.0:
            self.state_machine_info_timer = self.create_timer(
                1.0 / self.state_machine_info_hz,
                self.publish_state_machine_info,
                callback_group=self.status_callback_group,
            )

    def load_files(self):
        self.declare_parameter("/topic_prefix", "default_value")
        self.topic_prefix = (
            self.get_parameter("/topic_prefix").get_parameter_value().string_value
        )

        self.package_share = Path(get_package_share_directory("bxi_example_py_elf3"))
        self.declare_parameter(
            "/state_machine_config",
            os.path.join(
                self.package_share,
                "config",
                "elf3_state_machine.yaml",
            ),
        )
        state_machine_config_path = self.get_parameter("/state_machine_config").value
        self.state_machine_config = load_state_machine_config(state_machine_config_path)

        self.declare_parameter("/state_machine_info_topic", "")
        self.state_machine_info_topic = (
            self.get_parameter("/state_machine_info_topic")
            .get_parameter_value()
            .string_value
        )

        self.declare_parameter("/state_machine_info_hz", 10.0)
        self.state_machine_info_hz = float(
            self.get_parameter("/state_machine_info_hz").value
        )

        self.imu_required = self.topic_prefix.startswith("hardware/")
        self.declare_parameter("/imu_startup_timeout_sec", 15.0)
        self.imu_startup_timeout_sec = float(
            self.get_parameter("/imu_startup_timeout_sec").value
        )
        self.declare_parameter("/imu_runtime_timeout_sec", 1.0)
        self.imu_runtime_timeout_sec = float(
            self.get_parameter("/imu_runtime_timeout_sec").value
        )
        if self.imu_runtime_timeout_sec <= 0.0:
            raise ValueError("/imu_runtime_timeout_sec must be positive")
        self.declare_parameter("/imu_protection_allow_release", False)
        self.imu_protection_allow_release = bool(
            self.get_parameter("/imu_protection_allow_release").value
        )

        self.motor_override_topic = self.topic_prefix + "actuators_cmds_override"
        self.motor_override_timeout_sec = 0.2
        self.motor_override_release_blend_sec = 0.2
        self.motor_override_allow_in_zero_torque = False

    def _begin_shutdown(self):
        self._shutting_down.set()
        runtime = getattr(self, "runtime", None)
        if runtime is not None:
            runtime.request_stop()

    def _on_control_fatal(self, _message: str):
        self._begin_shutdown()
        rclpy.try_shutdown()

    def destroy_node(self):
        if self._lock_acquired and self.context.ok():
            self.release_hardware_lock()
        self._begin_shutdown()
        runtime = getattr(self, "runtime", None)
        if runtime is not None:
            try:
                runtime.close()
            except Exception as exc:
                self.get_logger().warning(f"[RL] 清理控制运行时失败 err={exc}")
        fast_io = getattr(self, "_fast_io", None)
        if fast_io is not None:
            try:
                fast_io.close()
            except Exception as exc:
                self.get_logger().warning(f"[RL] 清理 C++ 快速 I/O 失败 err={exc}")
        return super().destroy_node()

    # ---------------------------------------------------------------------------- #
    #                                    ROS话题部分                                   #
    # ---------------------------------------------------------------------------- #
    def init_pub_sub(self):
        # Keep IMU, joint state, remote, and status callbacks isolated so
        # high-rate IMU frames never queue behind joint decoding or remote I/O.
        self.imu_callback_group = MutuallyExclusiveCallbackGroup()
        self.io_callback_group = MutuallyExclusiveCallbackGroup()
        self.remote_callback_group = MutuallyExclusiveCallbackGroup()
        self.status_callback_group = MutuallyExclusiveCallbackGroup()
        qos = QoSProfile(
            depth=1,
            durability=qos_profile_sensor_data.durability,
            reliability=qos_profile_sensor_data.reliability,
        )

        self._fast_io = FastIoBridge.try_create(
            node_name=f"{self.get_name()}_fast_io",
            topic_prefix=self.topic_prefix,
            frame_id=robot_name,
            owner_id=self.owner_id,
        )

        self.act_pub = (
            None
            if self._fast_io is not None
            else self.create_publisher(
                bxiMsg.ActuatorCmds, self.topic_prefix + "actuators_cmds", qos
            )
        )
        state_machine_info_topic = self.state_machine_info_topic or (
            self.topic_prefix + "state_machine_info"
        )
        self.state_machine_info_pub = self.create_publisher(
            String, state_machine_info_topic, 10
        )

        if self._fast_io is not None:
            self.actuator_sub = None
            self.imu_sub = None
            self.get_logger().info(
                f"[RL] 已启用 C++ 快速 I/O 桥接 lib={self._fast_io.library_path} "
                f"topic_prefix={self.topic_prefix} io_cpu={self._fast_io.io_cpu}"
            )
        else:
            self.actuator_sub = self.create_subscription(
                bxiMsg.ActuatorStates,
                self.topic_prefix + "actuator_states",
                self._imu_diagnostics.wrap("joints", self.actuator_callback),
                qos,
                callback_group=self.io_callback_group,
            )
            self.imu_sub = self.create_subscription(
                sensor_msgs.msg.Imu,
                self.topic_prefix + "imu_data",
                self._imu_diagnostics.wrap("imu", self.imu_callback),
                qos,
                callback_group=self.imu_callback_group,
            )
        self.joy_sub = self.create_subscription(
            bxiMsg.MotionCommands,
            "motion_commands",
            self._imu_diagnostics.wrap("remote", self.joy_callback),
            qos,
            callback_group=self.remote_callback_group,
        )
        self.motor_override_sub = self.create_subscription(
            bxiMsg.ActuatorCmds,
            self.motor_override_topic,
            self._imu_diagnostics.wrap("override", self.motor_override_callback),
            qos,
            callback_group=self.remote_callback_group,
        )

        self.rest_srv = self.create_client(
            bxiSrv.RobotReset, self.topic_prefix + "robot_reset"
        )

        self.lock_in = Lock()

        self.get_logger().debug(
            f"[RL] 电机覆写输入已就绪 topic={self.motor_override_topic} "
            f"timeout={self.motor_override_timeout_sec:.3f}s "
            f"release_blend={self.motor_override_release_blend_sec:.3f}s "
            f"allow_in_zero_torque={self.motor_override_allow_in_zero_torque}"
        )

    # --------------------------- Runtime 平台适配接口 --------------------------- #

    def _sync_fast_io_startup(self) -> bool:
        fast_io = getattr(self, "_fast_io", None)
        if fast_io is None:
            return False
        if not self._imu_received:
            received, last_rx = fast_io.snapshot_imu_status()
            if received:
                self._imu_received = True
                self._imu_last_received_at = last_rx
                wait_suffix = (
                    f" wait_ms={(time.monotonic() - self._imu_startup_started_at) * 1000.0:.0f}"
                    if self._imu_startup_started_at is not None
                    else ""
                )
                self.get_logger().info(
                    f"[RL] 通过 C++ 快速 I/O 收到首帧 IMU 数据 "
                    f"topic={self.topic_prefix}imu_data{wait_suffix}"
                )
        if not self._joint_received and fast_io.joint_count() > 0:
            names = fast_io.read_joint_names()
            if names:
                layout = JointLayout.create(names, label="incoming joint state")
                self._fast_io_layout = layout
                self._joint_snapshot = JointStateBuffer(layout, dtype=np.float32)
                self._observation = RobotObservation(
                    joints=self._joint_snapshot.view,
                    quat_xyzw=self._quat_xyzw_snapshot,
                    quat_wxyz=self._quat_wxyz_snapshot,
                    omega=self._omega_snapshot,
                    raw_cmd_vel=self._cmd_snapshot,
                    linear_acceleration=self._linear_acceleration_snapshot,
                )
                with self.lock_in:
                    self._joint_received = True
                self.get_logger().info(
                    f"[RL] 已通过 C++ 快速 I/O 初始化关节布局 joints={layout.dof_num}"
                )
        return self._joint_received

    def startup_step(self, now: float) -> bool:
        """Perform the ELF3-specific two-stage reset before control starts."""
        if self._shutting_down.is_set() or not self.context.ok():
            return False
        if getattr(self, "_fast_io", None) is not None:
            self._sync_fast_io_startup()
        if self.imu_required and not self._imu_received:
            if self._imu_startup_started_at is None:
                self._imu_startup_started_at = now
            elif (
                not self._imu_startup_timeout_logged
                and now - self._imu_startup_started_at >= self.imu_startup_timeout_sec
            ):
                self.get_logger().error(
                    f"[RL] 启动等待 IMU 超时，未收到数据 "
                    f"topic={self.topic_prefix}imu_data timeout={self.imu_startup_timeout_sec:.1f}s"
                )
                self._imu_startup_timeout_logged = True
            if now >= self._next_imu_startup_warning:
                self.get_logger().warning(
                    f"[RL] 启动前等待 IMU 数据 topic={self.topic_prefix}imu_data"
                )
                self._next_imu_startup_warning = now + 5.0
            return False
        if self.step == 0:
            if self.robot_reset(1, False, lease_timeout_ms=15000, timeout_sec=10.0):
                self._lock_acquired = True
                self.get_logger().info(
                    f"[RL] 硬件上电抢锁成功 step=1 owner={self.owner_id}"
                )
                self._second_reset_at = now + 1.0
                self.step = 1
            return False
        if self.step == 1:
            if now < self._second_reset_at:
                return False
            if not self.robot_reset(2, True):
                return False
            self.get_logger().info(
                f"[RL] 硬件复位完成 step=2 owner={self.owner_id}"
            )
            self.step = 2
            if self.topic_prefix.find("simulation") != -1:
                self.runtime.request_state(
                    "com.bxi.basic_actions/pd_brake", trigger="AutoPdbreak"
                )
                self.runtime.request_state(
                    "com.bxi.basic_actions/normal", trigger="AutoRelease"
                )
            return False
        with self.lock_in:
            return self._joint_received

    def snapshot_control_inputs(self):
        """Copy the latest ROS inputs into one coherent framework observation."""
        fast_io = getattr(self, "_fast_io", None)
        if fast_io is not None:
            if self._joint_snapshot is None:
                self._sync_fast_io_startup()
            assert self._joint_snapshot is not None and self._observation is not None
            ts_ns = fast_io.snapshot_joints_into(
                self._joint_snapshot.position,
                self._joint_snapshot.velocity,
            )
            if ts_ns is not None:
                self._joint_snapshot.view.timestamp_ns = ts_ns
            imu_received, last_rx = fast_io.snapshot_imu_into(
                self._quat_xyzw_snapshot,
                self._quat_wxyz_snapshot,
                self._omega_snapshot,
                self._linear_acceleration_snapshot,
            )
            if imu_received:
                self._imu_received = True
                self._imu_last_received_at = last_rx
            with self.lock_in:
                np.copyto(self._cmd_snapshot, self.raw_cmd_vel)
                events = (
                    ()
                    if self._imu_protection_latched
                    else tuple(self.pending_remote_events)
                )
                self.pending_remote_events.clear()
            # The native watchdog publishes protection independently of Python.
            if self.imu_required and getattr(self.runtime, "_native_coordinator", None) is None:
                BxiExample._evaluate_imu_runtime_safety(
                    self, self._imu_received, self._imu_last_received_at
                )
            if self._imu_protection_latched:
                events = ()
            return self._observation, events

        with self.lock_in:
            latest_joints = self._joint_source.view
            if self._joint_snapshot is None:
                self._joint_snapshot = JointStateBuffer(
                    latest_joints.layout,
                    dtype=np.float32,
                )
                self._observation = RobotObservation(
                    joints=self._joint_snapshot.view,
                    quat_xyzw=self._quat_xyzw_snapshot,
                    quat_wxyz=self._quat_wxyz_snapshot,
                    omega=self._omega_snapshot,
                    raw_cmd_vel=self._cmd_snapshot,
                    linear_acceleration=self._linear_acceleration_snapshot,
                )
            self._joint_snapshot.update(
                latest_joints.position,
                latest_joints.velocity,
                timestamp_ns=latest_joints.timestamp_ns,
            )
            quat, gyro, acceleration = self._imu_sample
            imu_state = (self._imu_received, self._imu_last_received_at)
            np.copyto(self._cmd_snapshot, self.raw_cmd_vel)
            events = (
                ()
                if self._imu_protection_latched
                else tuple(self.pending_remote_events)
            )
            self.pending_remote_events.clear()
        if self.imu_required:
            BxiExample._evaluate_imu_runtime_safety(self, *imu_state)
        if self._imu_protection_latched:
            events = ()
        self._quat_xyzw_snapshot[:] = quat
        self._quat_wxyz_snapshot[:] = quat[3], quat[0], quat[1], quat[2]
        self._omega_snapshot[:] = gyro
        self._linear_acceleration_snapshot[:] = acceleration
        assert self._observation is not None
        return self._observation, events

    def _check_imu_runtime_safety(self):
        if self._shutting_down.is_set() or not self.context.ok():
            return
        if not self.imu_required:
            return
        fast_io = getattr(self, "_fast_io", None)
        if fast_io is not None:
            imu_received, last_received_at = fast_io.snapshot_imu_status()
            if imu_received:
                self._imu_received = True
                self._imu_last_received_at = last_received_at
            BxiExample._evaluate_imu_runtime_safety(
                self, self._imu_received, self._imu_last_received_at
            )
            return
        with self.lock_in:
            last_received_at = self._imu_last_received_at
            imu_received = self._imu_received
        BxiExample._evaluate_imu_runtime_safety(self, imu_received, last_received_at)

    @staticmethod
    def _evaluate_imu_runtime_safety(self, imu_received, last_received_at):
        if self._shutting_down.is_set() or not self.context.ok():
            return
        now = time.monotonic()
        if not imu_received or last_received_at is None:
            return
        if not self._imu_protection_latched and (
            now - last_received_at >= self.imu_runtime_timeout_sec
        ):
            if self._shutting_down.is_set() or not self.context.ok():
                return
            self._imu_protection_latched = True
            diag_payload = (
                self._fast_io.diagnostics_snapshot()
                if getattr(self, "_fast_io", None) is not None
                else self._imu_diagnostics.snapshot()
            )
            diagnosis = json.dumps(diag_payload, separators=(",", ":"))
            self.get_logger().error(
                f"[RL] IMU 数据超时，进入锁定保护态 gap={now - last_received_at:.3f}s "
                f"limit={self.imu_runtime_timeout_sec:.3f}s imu_receive_diag={diagnosis}"
            )
        if (
            not self._imu_protection_latched
            or self._shutting_down.is_set()
            or not self.context.ok()
        ):
            return
        protection_state = "com.bxi.basic_actions/imu_protection"
        if self.runtime.current_state_name != protection_state:
            accepted = self.runtime.request_state(
                protection_state,
                trigger="imu_timeout",
                force=True,
            )
            if not accepted:
                next_err = getattr(self, "_next_imu_protection_err_log", 0.0)
                if now < next_err:
                    self._suppressed_imu_protection_errs = (
                        getattr(self, "_suppressed_imu_protection_errs", 0) + 1
                    )
                else:
                    suppressed = getattr(self, "_suppressed_imu_protection_errs", 0)
                    self._suppressed_imu_protection_errs = 0
                    self._next_imu_protection_err_log = now + 5.0
                    self.get_logger().error(
                        f"[RL] 请求进入锁定 IMU 保护态失败 state={protection_state} "
                        f"suppressed={suppressed}"
                    )

    def _latch_imu_timeout_from_native(self) -> None:
        if self._shutting_down.is_set() or not self.context.ok():
            return
        fast_io = getattr(self, "_fast_io", None)
        last_received_at = self._imu_last_received_at
        if fast_io is not None:
            imu_received, last_rx = fast_io.snapshot_imu_status()
            if imu_received:
                self._imu_received = True
                self._imu_last_received_at = last_rx
                last_received_at = last_rx
        if not self._imu_protection_latched:
            self._imu_protection_latched = True
            now = time.monotonic()
            gap = (
                max(0.0, now - last_received_at)
                if last_received_at is not None
                else self.imu_runtime_timeout_sec
            )
            diag_payload = (
                fast_io.diagnostics_snapshot()
                if fast_io is not None
                else self._imu_diagnostics.snapshot()
            )
            diagnosis = json.dumps(diag_payload, separators=(",", ":"))
            self.get_logger().error(
                f"[RL] IMU 数据超时，进入锁定保护态 gap={gap:.3f}s "
                f"limit={self.imu_runtime_timeout_sec:.3f}s imu_receive_diag={diagnosis}"
            )

    def release_imu_protection(
        self, target_state: str = "com.bxi.basic_actions/zero_torque"
    ) -> bool:
        """Reserved recovery interface; disabled until explicitly enabled."""
        if not self.imu_protection_allow_release:
            self.get_logger().warning(
                "[RL] 拒绝解除 IMU 保护态，恢复接口未启用 allow_release=false"
            )
            return False
        fast_io = getattr(self, "_fast_io", None)
        if fast_io is not None:
            imu_received, last_rx = fast_io.snapshot_imu_status()
            if imu_received:
                with self.lock_in:
                    self._imu_received = True
                    self._imu_last_received_at = last_rx
        with self.lock_in:
            fresh = (
                self._imu_last_received_at is not None
                and time.monotonic() - self._imu_last_received_at
                < self.imu_runtime_timeout_sec
            )
        if not fresh:
            self.get_logger().warning(
                "[RL] 拒绝解除 IMU 保护态，IMU 数据仍过期 reason=stale_imu"
            )
            return False
        self._imu_protection_latched = False
        self._next_imu_protection_err_log = 0.0
        self._suppressed_imu_protection_errs = 0
        native_coord = getattr(self.runtime, "_native_coordinator", None)
        if native_coord is not None:
            native_coord.clear_imu_protection()
        accepted = self.runtime.request_state(
            target_state,
            trigger="imu_recovery",
            force=True,
        )
        if accepted:
            self.get_logger().info(f"[RL] 已解除 IMU 保护态 target={target_state}")
        else:
            self.get_logger().warning(
                f"[RL] 解除 IMU 保护态请求被拒绝 target={target_state}"
            )
        return accepted

    def publish_motor_frame(
        self,
        frame: MotorFrame,
        *,
        state_name: str | None = None,
    ):
        """Convert a framework motor frame into the ELF3 ROS command message."""
        if self._shutting_down.is_set() or not self.context.ok():
            return
        if state_name is None:
            state_name = self.runtime.current_state_name
        override_permitted = (
            not self._imu_protection_latched
            and state_name != "com.bxi.basic_actions/imu_protection"
            and (
                self.motor_override_allow_in_zero_torque
                or state_name != "com.bxi.basic_actions/zero_torque"
            )
        )
        frame = self._motor_override.apply(
            frame,
            now=time.monotonic(),
            permitted=override_permitted,
        )

        fast_io = getattr(self, "_fast_io", None)
        if fast_io is not None:
            if not self._shutting_down.is_set() and self.context.ok():
                # Use the Fast I/O node clock without allocating an rclpy Time.
                fast_io.publish_cmd(
                    frame.qpos,
                    frame.vel,
                    frame.torque,
                    frame.kp,
                    frame.kd,
                    stamp_sec=-1,
                    stamp_nanosec=0,
                )
            return

        msg = motor_command(
            frame, self.get_clock().now().to_msg(), owner_id=self.owner_id
        )
        if not self._shutting_down.is_set() and self.context.ok():
            self.act_pub.publish(msg)

    def _report_imu_diagnostics(self):
        if (not self.imu_required or self._shutting_down.is_set()
                or not self.context.ok()):
            return
        diag_payload = (
            self._fast_io.diagnostics_snapshot(reset_window=True)
            if getattr(self, "_fast_io", None) is not None
            else self._imu_diagnostics.snapshot(reset_window=True)
        )
        self.get_logger().debug(
            "[RL] IMU 接收周期诊断 imu_receive_diag="
            + json.dumps(diag_payload, separators=(",", ":"))
        )

    def publish_state_machine_info(self):
        encoder = self._state_machine_info_encoder
        info = self.runtime.snapshot(include_graph=encoder.needs_graph)
        if info is None:
            return
        now = self.get_clock().now()
        info.update(
            {
                "stamp": {
                    "sec": int(now.nanoseconds // 1000000000),
                    "nanosec": int(now.nanoseconds % 1000000000),
                },
                "step": int(self.step),
            }
        )

        msg = String()
        msg.data = encoder.encode(info)
        self.state_machine_info_pub.publish(msg)

    def robot_reset(
        self,
        reset_step,
        release,
        *,
        lease_timeout_ms: int = 0,
        timeout_sec: float = 2.0,
        abort_on_reject: bool = True,
    ):
        req = robot_reset_request(
            reset_step,
            release,
            owner_id=self.owner_id,
            lease_timeout_ms=lease_timeout_ms,
        )

        wait_started = time.monotonic()
        next_wait_log = 0.0
        while not self.rest_srv.wait_for_service(timeout_sec=0.2):
            if self._shutting_down.is_set() or not rclpy.ok():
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
            active_owner = getattr(response, "active_owner_id", "") if response else ""
            message = getattr(response, "message", "") if response else "empty response"
            error_code = getattr(response, "error_code", -1) if response else -1
            summary = message.splitlines()[0] if message else "empty response"
            if "\n" in message:
                self.get_logger().error(
                    f"[RL] 硬件复位被拒绝 step={reset_step} code={error_code} "
                    f"owner={self.owner_id} active_owner={active_owner!r} dur_ms={dur_ms:.0f}\n{message}"
                )
            else:
                self.get_logger().error(
                    f"[RL] 硬件复位被拒绝 step={reset_step} code={error_code} "
                    f"owner={self.owner_id} active_owner={active_owner!r} dur_ms={dur_ms:.0f} detail={message}"
                )
            if abort_on_reject:
                self._lock_acquired = False
                self._on_control_fatal(
                    f"robot reset step {reset_step} rejected "
                    f"(code={error_code}, active_owner={active_owner!r}): {summary}"
                )
            return False

        message = getattr(response, "message", "")
        if message:
            if "\n" in message:
                self.get_logger().info(
                    f"[RL] 硬件复位响应 step={reset_step} owner={self.owner_id} dur_ms={dur_ms:.0f}\n{message}"
                )
            else:
                self.get_logger().info(
                    f"[RL] 硬件复位响应 step={reset_step} owner={self.owner_id} dur_ms={dur_ms:.0f} detail={message}"
                )
        return True

    def release_hardware_lock(self, timeout_sec: float = 3.0) -> None:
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

    def actuator_callback(self, msg):
        self._update_joint_state(msg.name, msg.position, msg.velocity)

    def _update_joint_state(self, names, position, velocity):
        with self.lock_in:
            try:
                latest = self._joint_source.update(
                    names,
                    position,
                    velocity,
                    timestamp_ns=self.get_clock().now().nanoseconds,
                )
            except (TypeError, ValueError) as exc:
                if not self._bad_joint_state_warned:
                    self.get_logger().error(f"[RL] 关节状态消息非法 err={exc}")
                    self._bad_joint_state_warned = True
                return

            if not self._joint_received:
                self.get_logger().info(
                    f"[RL] 已从消息初始化关节布局 joints={latest.layout.dof_num}"
                )
            self._joint_received = True
            self._bad_joint_state_warned = False

    def joy_callback(self, msg):
        events = self.runtime.extract_remote_events(msg, sync_only=self.step < 2)
        with self.lock_in:
            self.raw_cmd_vel[:] = (
                msg.vel_des.x,
                msg.vel_des.y,
                msg.yawdot_des,
            )
            self.pending_remote_events.extend(events)

    def motor_override_callback(self, msg):
        """Validate and atomically replace the final named-joint override."""
        names = tuple(msg.actuators_name)
        if not names:
            if msg.pos or msg.kp or msg.kd or msg.vel or msg.torque:
                self._warn_motor_override(
                    "empty actuators_name disables override only when all command "
                    "arrays are also empty"
                )
                return
            self._motor_override.clear()
            if self._motor_override_last_names:
                self.get_logger().info("[RL] 收到电机覆写释放请求")
            self._motor_override_last_names = ()
            self._motor_override_last_error = ""
            return

        with self.lock_in:
            if not self._joint_received:
                if not self._motor_override_waiting_for_joints_warned:
                    self.get_logger().warning(
                        "[RL] 关节布局未初始化，忽略电机覆写指令"
                    )
                    self._motor_override_waiting_for_joints_warned = True
                return
            robot_layout = (
                self._fast_io_layout
                if self._fast_io is not None and self._fast_io_layout is not None
                else self._joint_source.view.layout
            )

        try:
            submitted_names = self._motor_override.submit(
                robot_layout,
                names,
                msg.pos,
                msg.kp,
                msg.kd,
                vel=msg.vel if msg.vel else None,
                torque=msg.torque if msg.torque else None,
                received_at=time.monotonic(),
            )
        except (TypeError, ValueError) as exc:
            self._warn_motor_override(str(exc))
            return

        self._motor_override_last_error = ""
        self._motor_override_waiting_for_joints_warned = False
        if submitted_names != self._motor_override_last_names:
            self.get_logger().info(
                f"[RL] 电机覆写已生效 joints={submitted_names}"
            )
            self._motor_override_last_names = submitted_names

    def _warn_motor_override(self, message: str):
        if message == self._motor_override_last_error:
            return
        self._motor_override_last_error = message
        self.get_logger().warning(f"[RL] 忽略非法电机覆写指令 detail={message}")

    def imu_callback(self, msg):
        if self.imu_required:
            stamp_status, stamp_age_ms = self._imu_stamp_observer.observe(msg.header.stamp)
            if stamp_status != "fresh":
                self._imu_stamp_warning_count += 1
                now = time.monotonic()
                if now >= self._next_imu_stamp_warning:
                    self._next_imu_stamp_warning = now + 5.0
                    age_str = "n/a" if stamp_age_ms is None else f"{stamp_age_ms:.1f}"
                    self.get_logger().warning(
                        f"[RL] IMU 时间戳异常 status={stamp_status} "
                        f"transport_age_ms={age_str} count={self._imu_stamp_warning_count}"
                    )
        quat = msg.orientation
        avel = msg.angular_velocity
        acceleration = msg.linear_acceleration
        x, y, z, w = quat.x, quat.y, quat.z, quat.w
        gyro = (avel.x, avel.y, avel.z)
        accel = (acceleration.x, acceleration.y, acceleration.z)
        quaternion_norm = math.sqrt(w * w + x * x + y * y + z * z)
        if not (
            0.9 <= quaternion_norm <= 1.1
            and all(map(math.isfinite, gyro))
            and all(map(math.isfinite, accel))
        ):
            self._imu_diagnostics.rejected()
            now = time.monotonic()
            with self.lock_in:
                self._imu_invalid_frame_count += 1
                invalid_count = self._imu_invalid_frame_count
                should_log = now >= self._next_imu_invalid_warning
                if should_log:
                    self._next_imu_invalid_warning = now + 5.0
            if should_log:
                self.get_logger().warning(
                    f"[RL] 丢弃异常 IMU 帧 quat_norm={quaternion_norm:.6f} count={invalid_count}"
                )
            return

        self._imu_diagnostics.phase("imu", "wait_input_lock")
        lock_started_ns = time.monotonic_ns()
        with self.lock_in:
            lock_wait_ns = time.monotonic_ns() - lock_started_ns
            self._imu_sample = ((x, y, z, w), gyro, accel)
            first_frame = not self._imu_received
            self._imu_received = True
            self._imu_last_received_at = time.monotonic()
        self._imu_diagnostics.accepted(lock_wait_ns)
        if first_frame:
            started_at = getattr(self, "_imu_startup_started_at", None)
            wait_suffix = (
                f" wait_ms={(time.monotonic() - started_at) * 1000.0:.0f}"
                if started_at is not None
                else ""
            )
            self.get_logger().info(
                f"[RL] 收到首帧 IMU 数据 topic={self.topic_prefix}imu_data{wait_suffix}"
            )


def main(args=None):
    rclpy.init(args=args)
    node = BxiExample(cpu_affinity_plan=_CPU_AFFINITY_PLAN)

    # High-rate sensor I/O runs in C++ (0-GIL) when fast_io is active, so the
    # Python executor only services low-rate remote/mod callbacks.
    executor_threads = 2 if node._fast_io is not None else 4
    executor = MultiThreadedExecutor(num_threads=executor_threads)
    try:
        executor.add_node(node)
        node.runtime.attach_executor(executor)
        if not node._shutting_down.is_set() and node.context.ok():
            node.runtime.start()
            executor.spin()
    finally:
        try:
            node.destroy_node()
        finally:
            executor.shutdown()

    # rclpy's signal handler may already have shut down the context before
    # executor.spin() returns. A second shutdown raises RuntimeError.
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == "__main__":
    main()
