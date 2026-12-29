from bxi_rl_framework.platform.cpu_affinity import (
    bootstrap_process_scheduling,
    CpuAffinityPlan,
)

_CPU_AFFINITY_PLAN = bootstrap_process_scheduling()

import json
import os
from pathlib import Path
import sys
from threading import Event
import time

from ament_index_python.packages import get_package_share_directory
import numpy as np
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String

from bxi_example_py_elf3.elf3.fast_io import FastIoBridge
from bxi_example_py_elf3.elf3.model import ELF3_COMMAND_DEFAULTS, ROBOT_NAME as robot_name
from bxi_example_py_elf3.elf3.parallel_power_on import ParallelPowerOnCoordinator
from bxi_example_py_elf3.elf3.ros_messages import make_owner_id
from bxi_example_py_elf3.elf3.worker import (
    close_reset_client,
    init_worker,
    prepare_reset_client,
    release_hardware,
    reset_hardware,
    spin_worker,
)
from bxi_rl_framework.joints import JointLayout, JointStateBuffer
from bxi_rl_framework.mod_api import MotorFrame
from bxi_rl_framework.platform import ActuatorTemperatures, RobotControlRuntime, RobotObservation
from bxi_rl_framework.platform.status import CachedGraphStatusEncoder
from bxi_rl_framework.runtime.resource_manager import StartupCancelledError
from bxi_rl_framework.runtime.state_machine import load_state_machine_config


class BxiExample(Node):
    def __init__(self, *, cpu_affinity_plan: CpuAffinityPlan, cancel_event: Event | None = None):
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
        self._motor_temp_buf: np.ndarray | None = None
        self._driver_temp_buf: np.ndarray | None = None
        self._last_temp_mono_sec: float | None = None
        self._quat_xyzw_snapshot = np.zeros(4, dtype=np.float64)
        self._quat_wxyz_snapshot = np.zeros(4, dtype=np.float64)
        self._omega_snapshot = np.zeros(3, dtype=np.float64)
        self._linear_acceleration_snapshot = np.zeros(3, dtype=np.float64)
        self._cmd_snapshot = np.zeros(3, dtype=np.float32)
        self._observation: RobotObservation | None = None

        self._lock_acquired = False
        self.step = 0
        self._startup_cancel_event = cancel_event or Event()
        self._startup_failed = False
        self._startup_failure_reason = ""
        self._parallel_power_on: ParallelPowerOnCoordinator | None = None
        self.runtime: RobotControlRuntime | None = None
        self.imu_diagnostics_timer = None
        self.state_machine_info_timer = None

        if self.parallel_hardware_reset:
            self._parallel_power_on = ParallelPowerOnCoordinator(
                cancel_event=self._startup_cancel_event,
                check_imu_ready=self._check_imu_ready_for_parallel_startup,
                power_on=lambda: reset_hardware(self, 1, timeout=10.0),
                release_lock=lambda: release_hardware(self),
                imu_required=self.imu_required,
                imu_timeout_sec=self.imu_startup_timeout_sec,
                should_abort=lambda: self._shutting_down.is_set() or not self.context.ok(),
                log_info=lambda msg: self.get_logger().info(msg),
                log_warn=lambda msg: self.get_logger().warning(msg),
                log_error=lambda msg: self.get_logger().error(msg),
            )
            self._parallel_power_on.start()

        try:
            self._init_status_timers()
            self.runtime = RobotControlRuntime(
                self.state_machine_config,
                built_in_mod_root=self.package_share / "mods",
                extra_mod_roots=self.extra_mod_roots,
                command_defaults=ELF3_COMMAND_DEFAULTS,
                ros_node=self,
                platform=self,
                cpu_affinity_plan=cpu_affinity_plan,
                fatal_callback=self._on_control_fatal,
                cancel_event=self._startup_cancel_event,
            )
        except StartupCancelledError as exc:
            snap = (
                self._parallel_power_on.snapshot()
                if self._parallel_power_on is not None
                else None
            )
            if self._parallel_power_on is not None:
                self._parallel_power_on.abort_and_rollback(reason="startup_cancelled")
            self._startup_failed = True
            self._startup_failure_reason = (
                snap.message if snap is not None and snap.message else str(exc)
            )
            self._shutting_down.set()
            self.get_logger().error(
                f"[RL] 并行启动已中止，退出控制器 reason={self._startup_failure_reason}"
            )
            return
        except BaseException:
            if self._parallel_power_on is not None:
                self._parallel_power_on.abort_and_rollback(reason="runtime_init_failed")
            close_reset_client(self)
            if self._fast_io is not None:
                try:
                    self._fast_io.close()
                except Exception:
                    pass
                self._fast_io = None
            raise

    def _init_status_timers(self):
        self._state_machine_info_encoder = CachedGraphStatusEncoder()
        self.imu_diagnostics_timer = self.create_timer(
            60.0,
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

        self.declare_parameter("/extra_mod_paths", "")
        raw_extra_mods = (
            self.get_parameter("/extra_mod_paths").get_parameter_value().string_value
        )
        self.extra_mod_roots: tuple[Path, ...] | None = (
            tuple(Path(p.strip()) for p in raw_extra_mods.split(os.pathsep) if p.strip())
            if raw_extra_mods.strip()
            else None
        )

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

        # 真机与仿真统一等待首帧 IMU 并启用运行期 IMU 失联保护（MuJoCo 每 2ms 持续发布 imu_data）
        self.imu_required = True
        self.declare_parameter("/parallel_hardware_reset", True)
        self.parallel_hardware_reset = bool(
            self.get_parameter("/parallel_hardware_reset").value
        )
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
        cancel_ev = getattr(self, "_startup_cancel_event", None)
        if cancel_ev is not None:
            cancel_ev.set()
        runtime = getattr(self, "runtime", None)
        if runtime is not None:
            runtime.request_stop()

    def _on_control_fatal(self, message: str):
        self._startup_failed = True
        if message and not self._startup_failure_reason:
            self._startup_failure_reason = message
        self._begin_shutdown()

    def destroy_node(self):
        self._begin_shutdown()
        parallel = self._parallel_power_on
        if parallel is not None:
            parallel.abort_and_rollback(reason="destroy_node")
        runtime = getattr(self, "runtime", None)
        if runtime is not None:
            try:
                runtime.close()
            except Exception as exc:
                self.get_logger().warning(f"[RL] 清理控制运行时失败 err={exc}")
        if self._lock_acquired:
            self._lock_acquired = not release_hardware(self)
            if self._lock_acquired:
                self._startup_failed = True
        close_reset_client(self)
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
        self.get_logger().debug(
            f"[RL] 已启用 C++ 快速 I/O 桥接 topic_prefix={self.topic_prefix} "
            f"io_cpu={self._fast_io.io_cpu}"
        )

        state_machine_info_topic = self.state_machine_info_topic or (
            self.topic_prefix + "state_machine_info"
        )
        self.state_machine_info_pub = self.create_publisher(
            String, state_machine_info_topic, 10
        )
        prepare_reset_client(self)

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
                self.get_logger().debug(
                    f"[RL] 通过 C++ 快速 I/O 收到首帧 IMU 数据 "
                    f"topic={self.topic_prefix}imu_data{wait_suffix}"
                )
        if not self._joint_received and fast_io.joint_count() > 0:
            names = fast_io.read_joint_names()
            if names:
                layout = JointLayout.create(names, label="incoming joint state")
                self._fast_io_layout = layout
                self._joint_snapshot = JointStateBuffer(layout, dtype=np.float32)
                self._motor_temp_buf = np.zeros(layout.dof_num, dtype=np.float32)
                self._driver_temp_buf = np.zeros(layout.dof_num, dtype=np.float32)
                self._observation = RobotObservation(
                    joints=self._joint_snapshot.view,
                    quat_xyzw=self._quat_xyzw_snapshot,
                    quat_wxyz=self._quat_wxyz_snapshot,
                    omega=self._omega_snapshot,
                    raw_cmd_vel=self._cmd_snapshot,
                    linear_acceleration=self._linear_acceleration_snapshot,
                )
                self._joint_received = True
                self.get_logger().debug(
                    f"[RL] 已通过 C++ 快速 I/O 初始化关节布局 joints={layout.dof_num}"
                )
        return self._joint_received

    def startup_step(self, now: float) -> bool:
        """Perform the single-step (reset_step=1) reset before control starts."""
        if self._shutting_down.is_set() or not self.context.ok():
            return False
        if self._startup_cancel_event.is_set():
            self._on_control_fatal("startup cancelled")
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
                self._on_control_fatal("IMU startup timeout")
            if now >= self._next_imu_startup_warning:
                self.get_logger().warning(
                    f"[RL] 启动前等待 IMU 数据 topic={self.topic_prefix}imu_data"
                )
                self._next_imu_startup_warning = now + 5.0
            return False
        if self.step == 0:
            if self._parallel_power_on is not None:
                status, snap = self._parallel_power_on.poll_for_startup()
                if status == "pending":
                    return False
                if status == "succeeded" and snap is not None:
                    self._lock_acquired = True
                    self.step = 1
                    self.get_logger().info(
                        f"[RL] 并行上电与全控使能完成 step=1 owner={self.owner_id} "
                        f"dur_ms={snap.dur_ms:.0f}"
                    )
                    if "simulation" in self.topic_prefix:
                        self.runtime.request_state(
                            "com.bxi.basic_actions/pd_brake", trigger="AutoPdbreak"
                        )
                        self.runtime.request_state(
                            "com.bxi.basic_actions/normal", trigger="AutoRelease"
                        )
                    return False
                err_msg = snap.message if snap is not None else "parallel power-on failed"
                err_code = snap.error_code if snap is not None else -1
                active_owner = snap.active_owner if snap is not None else ""
                summary = err_msg.splitlines()[0] if err_msg else "parallel power-on failed"
                self._lock_acquired = False
                self._on_control_fatal(
                    f"robot reset step 1 rejected "
                    f"(code={err_code}, active_owner={active_owner!r}): {summary}"
                )
                return False
            result = reset_hardware(self, 1, timeout=10.0)
            self._lock_acquired = result.success or result.outcome_unknown
            if not result.success:
                self._on_control_fatal(result.message)
                return False
            self.get_logger().info(
                f"[RL] 上电与全控使能完成 step=1 owner={self.owner_id}"
            )
            self.step = 1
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
        if self._motor_temp_buf is not None and self._driver_temp_buf is not None and self._fast_io_layout is not None:
            temp_mono = fast_io.snapshot_temperatures_into(
                self._motor_temp_buf,
                self._driver_temp_buf,
                self._fast_io_layout.dof_num,
            )
            if temp_mono is not None and temp_mono != self._last_temp_mono_sec:
                self._last_temp_mono_sec = temp_mono
                self._observation.actuator_temperatures = ActuatorTemperatures(
                    names=self._fast_io_layout.names,
                    motor_c=tuple(float(x) for x in self._motor_temp_buf),
                    driver_c=tuple(float(x) for x in self._driver_temp_buf),
                    received_at=temp_mono,
                )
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

    def _latch_protection_from_native(self, reason: str) -> None:
        if self._shutting_down.is_set() or not self.context.ok():
            return
        fast_io = self._fast_io
        assert fast_io is not None
        if reason != "imu_timeout":
            self._imu_protection_latched = True
            message = {
                "actuator_timeout": "关节反馈超时",
                "imu_and_actuator_timeout": "IMU 与关节反馈同时超时",
                "protection_requested": "收到保护请求",
            }[reason]
            self.get_logger().error(f"[RL] {message}，进入锁定保护态 reason={reason}")
            return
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
        native_coord = getattr(self.runtime, "_native_coordinator", None)
        if native_coord is not None and not native_coord.clear_imu_protection():
            self.get_logger().warning("[RL] 拒绝解除保护态，无法确认关节反馈与 IMU 数据均已恢复")
            return False
        self._imu_protection_latched = False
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

    def _check_imu_ready_for_parallel_startup(self) -> bool:
        self._sync_fast_io_startup()
        return self._imu_received


def main(args=None):
    cancel = init_worker(args)
    node = None
    executor = MultiThreadedExecutor(num_threads=2)
    exit_code = 0
    try:
        node = BxiExample(cpu_affinity_plan=_CPU_AFFINITY_PLAN, cancel_event=cancel)
        if node.runtime is not None and not cancel.is_set():
            executor.add_node(node)
            node.runtime.attach_executor(executor)
            node.runtime.start()
            spin_worker(node, executor, cancel)
    finally:
        try:
            if node is not None:
                node.destroy_node()
                if node._startup_failed:
                    exit_code = 2
        finally:
            executor.shutdown()
            rclpy.try_shutdown()

    if exit_code != 0:
        sys.exit(exit_code)


if __name__ == "__main__":
    main()
