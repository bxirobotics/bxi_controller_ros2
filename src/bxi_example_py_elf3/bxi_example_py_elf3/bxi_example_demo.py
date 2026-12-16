from bxi_example_py_elf3.framework.platform.cpu_affinity import (
    bootstrap_process_scheduling,
    CpuAffinityPlan,
)

_CPU_AFFINITY_PLAN = bootstrap_process_scheduling()

import json
import os
from pathlib import Path
from threading import Event
import time

from ament_index_python.packages import get_package_share_directory
import communication.srv as bxiSrv
import numpy as np
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String

from bxi_example_py_elf3.elf3.fast_io import FastIoBridge
from bxi_example_py_elf3.elf3.model import ELF3_COMMAND_DEFAULTS, ROBOT_NAME as robot_name
from bxi_example_py_elf3.elf3.ros_messages import make_owner_id, robot_reset_request
from bxi_example_py_elf3.framework.joints import JointLayout, JointStateBuffer
from bxi_example_py_elf3.framework.mod_api import MotorFrame
from bxi_example_py_elf3.framework.platform import RobotControlRuntime, RobotObservation
from bxi_example_py_elf3.framework.platform.status import CachedGraphStatusEncoder
from bxi_example_py_elf3.framework.runtime.state_machine import load_state_machine_config


class BxiExample(Node):
    def __init__(self, *, cpu_affinity_plan: CpuAffinityPlan):
        super().__init__("bxi_example_py")

        self._shutting_down = Event()
        # Context shutdown callbacks must never join workers or log.
        self.context.on_shutdown(self._begin_shutdown)

        self.load_files()

        self.owner_id = make_owner_id(self.get_name())
        self._fast_io: FastIoBridge | None = None
        self._fast_io_layout: JointLayout | None = None

        self.init_pub_sub()

        self._imu_received = False
        self._imu_last_received_at: float | None = None
        self._imu_protection_latched = False
        self._imu_startup_started_at: float | None = None
        self._imu_startup_timeout_logged = False
        self._next_imu_startup_warning = 0.0
        self.raw_cmd_vel = np.zeros(3, dtype=np.float32)
        self._joint_received = False
        self._joint_snapshot: JointStateBuffer | None = None
        self._quat_xyzw_snapshot = np.zeros(4, dtype=np.float64)
        self._quat_wxyz_snapshot = np.zeros(4, dtype=np.float64)
        self._omega_snapshot = np.zeros(3, dtype=np.float64)
        self._linear_acceleration_snapshot = np.zeros(3, dtype=np.float64)
        self._cmd_snapshot = np.zeros(3, dtype=np.float32)
        self._observation: RobotObservation | None = None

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
        self._state_machine_info_encoder = CachedGraphStatusEncoder()
        self.state_machine_info_timer = None
        self.imu_diagnostics_timer = self.create_timer(
            30.0,
            self._report_imu_diagnostics,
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
        self.status_callback_group = MutuallyExclusiveCallbackGroup()

        self._fast_io = FastIoBridge.create(
            node_name=f"{self.get_name()}_fast_io",
            topic_prefix=self.topic_prefix,
            frame_id=robot_name,
            owner_id=self.owner_id,
        )
        self.get_logger().info(
            f"[RL] 已启用 C++ 快速 I/O 桥接 topic_prefix={self.topic_prefix} "
            f"io_cpu={self._fast_io.io_cpu}"
        )

        state_machine_info_topic = self.state_machine_info_topic or (
            self.topic_prefix + "state_machine_info"
        )
        self.state_machine_info_pub = self.create_publisher(
            String, state_machine_info_topic, 10
        )
        self.rest_srv = self.create_client(
            bxiSrv.RobotReset, self.topic_prefix + "robot_reset"
        )

    # --------------------------- Runtime 平台适配接口 --------------------------- #

    def _sync_fast_io_startup(self) -> bool:
        fast_io = self._fast_io
        assert fast_io is not None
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
                self._joint_received = True
                self.get_logger().info(
                    f"[RL] 已通过 C++ 快速 I/O 初始化关节布局 joints={layout.dof_num}"
                )
        return self._joint_received

    def startup_step(self, now: float) -> bool:
        """Perform the ELF3-specific two-stage reset before control starts."""
        if self._shutting_down.is_set() or not self.context.ok():
            return False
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
            if "simulation" in self.topic_prefix:
                self.runtime.request_state(
                    "com.bxi.basic_actions/pd_brake", trigger="AutoPdbreak"
                )
                self.runtime.request_state(
                    "com.bxi.basic_actions/normal", trigger="AutoRelease"
                )
            return False
        return self._joint_received

    def snapshot_control_inputs(self):
        """Copy the latest C++ FastIoBridge snapshots into one framework observation."""
        fast_io = self._fast_io
        assert fast_io is not None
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
        np.copyto(self._cmd_snapshot, self.raw_cmd_vel)
        return self._observation, ()

    def _latch_imu_timeout_from_native(self) -> None:
        if self._shutting_down.is_set() or not self.context.ok():
            return
        fast_io = self._fast_io
        assert fast_io is not None
        last_received_at = self._imu_last_received_at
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
            diagnosis = json.dumps(fast_io.diagnostics_snapshot(), separators=(",", ":"))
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
        fast_io = self._fast_io
        assert fast_io is not None
        imu_received, last_rx = fast_io.snapshot_imu_status()
        if imu_received:
            self._imu_received = True
            self._imu_last_received_at = last_rx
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
        """Publish a motor frame directly through C++ FastIoBridge."""
        del state_name
        if self._shutting_down.is_set() or not self.context.ok():
            return
        fast_io = self._fast_io
        if fast_io is not None:
            fast_io.publish_cmd(
                frame.qpos,
                frame.vel,
                frame.torque,
                frame.kp,
                frame.kd,
                stamp_sec=-1,
                stamp_nanosec=0,
            )

    def _report_imu_diagnostics(self):
        if (
            not self.imu_required
            or self._shutting_down.is_set()
            or not self.context.ok()
            or self._fast_io is None
        ):
            return
        diag_payload = self._fast_io.diagnostics_snapshot(reset_window=True)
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


def main(args=None):
    rclpy.init(args=args)
    node = BxiExample(cpu_affinity_plan=_CPU_AFFINITY_PLAN)

    executor = MultiThreadedExecutor(num_threads=2)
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

    if rclpy.ok():
        rclpy.shutdown()


if __name__ == "__main__":
    main()
