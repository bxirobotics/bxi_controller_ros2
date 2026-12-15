"""Framework-owned control-loop orchestration independent of ROS timers."""

from __future__ import annotations

from collections.abc import Mapping
import gc
from pathlib import Path
from queue import Empty, SimpleQueue
import sys
from threading import current_thread, Event, Lock, Thread
import time
from typing import Callable

from rclpy.logging import get_logger

from bxi_example_py_elf3.framework.joints import JointCommandDefaults
from bxi_example_py_elf3.framework.mod_api import TransitionSpec

from bxi_example_py_elf3.framework.runtime._schema import log_at
from bxi_example_py_elf3.framework.runtime.control_scheduler import (
    ControlCycleResult,
    ControlScheduler,
)
from bxi_example_py_elf3.framework.runtime.controller import RobotControlFramework
from bxi_example_py_elf3.framework.runtime.logging import LoggingConfig, ScopedLoggers
from bxi_example_py_elf3.framework.runtime.mod_nodes import ExecutorLike
from bxi_example_py_elf3.framework.runtime.native_engine import NativeControlCoordinator
from .api import ControlPlatformAdapter
from .cpu_usage import SystemCpuUsage
from .config import ControlRuntimeConfig
from .cpu_affinity import CpuAffinityPlan


class RobotControlRuntime:
    """Own the framework, deterministic scheduler and background supervision."""

    def __init__(
        self,
        system_config: Mapping[str, object],
        *,
        built_in_mod_root: Path,
        command_defaults: JointCommandDefaults,
        ros_node: object,
        platform: ControlPlatformAdapter,
        cpu_affinity_plan: CpuAffinityPlan,
        fatal_callback: Callable[[str], None] | None = None,
    ) -> None:
        self.config = ControlRuntimeConfig.from_mapping(
            system_config.get("control_runtime")
        )
        self.logging_config = LoggingConfig.from_mapping(system_config.get("logging"))
        framework_config = {
            key: value
            for key, value in system_config.items()
            if key not in {"control_runtime", "logging"}
        }
        self._platform = platform
        self._built_in_mod_root = built_in_mod_root.resolve()
        root_logger = ros_node.get_logger()
        self.loggers = ScopedLoggers(
            root_logger,
            self.logging_config,
            logger_factory=get_logger,
        )
        self._logger = self.loggers.framework("runtime")
        self._external_fatal_callback = fatal_callback
        self._framework_lock = Lock()
        # The edge adapter owns only immutable mappings and previous button
        # values. Never make sensor delivery wait for the control/inference lock.
        self._remote_event_lock = Lock()
        self._stop_event = Event()
        self._maintenance_thread: Thread | None = None
        self._deadline_miss_queue: SimpleQueue[dict[str, object]] = SimpleQueue()
        self._pending_deadline_summary: dict[str, object] | None = None
        self._last_deadline_warning_at = 0.0
        self._cpu_usage = SystemCpuUsage()
        self._started = False
        self._closed = False
        self._original_python_switch_interval: float | None = None
        self._last_control_events: tuple[str, ...] = ()
        self._last_reported_total_cycles = 0
        self._last_reported_total_budget_overruns = 0
        self._last_reported_total_deadline_misses = 0
        self._last_reported_total_skipped_periods = 0

        self.cpu_affinity_plan = cpu_affinity_plan
        control_cpus = self.cpu_affinity_plan.resolve(
            self.config.cpu_affinity,
            context="control_runtime.cpu_affinity",
        )

        self.framework = RobotControlFramework(
            framework_config,
            built_in_mod_root=built_in_mod_root,
            command_defaults=command_defaults,
            ros_node=ros_node,
            loggers=self.loggers,
            control_period=self.config.period_sec,
            cpu_affinity_plan=self.cpu_affinity_plan,
        )
        self.scheduler = ControlScheduler(
            self._run_control_cycle,
            period_sec=self.config.period_sec,
            compute_budget_sec=self.config.compute_budget_sec,
            deadline_tolerance_sec=self.config.deadline_tolerance_sec,
            cpu_affinity=control_cpus,
            realtime_priority=self.config.realtime_priority,
            logger=self.loggers.framework("scheduler"),
            fatal_callback=self._on_control_fatal,
            deadline_miss_callback=self._enqueue_deadline_miss,
        )
        self._native_coordinator = NativeControlCoordinator.try_create(
            runtime=self,
            fast_io=getattr(platform, "_fast_io", None),
            control_cpus=control_cpus,
        )
        self.framework._native_coordinator = self._native_coordinator
        self._transition_logs: SimpleQueue[str] = SimpleQueue()
        if self._native_coordinator is not None:
            # rclpy discovers caller locations with inspect and filesystem I/O.
            # Keep transition INFO output off the control thread.
            self.framework.state_machine.transition_info = self._transition_logs.put
        self._log("debug", f"[RL] CPU 亲和性规划完成 detail={self.cpu_affinity_plan.describe()}")
        self.framework.log_startup()

    @property
    def is_running(self) -> bool:
        if self._native_coordinator is not None:
            return self._started and self._native_coordinator.is_running
        return self._started and self.scheduler.is_running

    @property
    def period_sec(self) -> float:
        return self.scheduler.period_sec

    @property
    def current_state_name(self) -> str:
        """Return the active state through the runtime's public interface."""
        with self._framework_lock:
            return self.framework.current_state_name

    def start(self) -> None:
        if self._closed:
            raise RuntimeError("RobotControlRuntime is closed")
        if self._started:
            return

        self._stop_event.clear()
        self._cpu_usage = SystemCpuUsage()  # Exclude stopped time on restart.
        # Freeze long-lived startup objects (ROS2/numpy/models/mods) out of
        # Gen-2 GC traversal to eliminate ~20ms periodic stop-the-world pauses.
        gc.collect()
        if hasattr(gc, "freeze"):
            gc.freeze()
        original_interval = sys.getswitchinterval()
        self._original_python_switch_interval = original_interval
        sys.setswitchinterval(self.config.python_switch_interval_sec)
        maintenance_thread = Thread(
            target=self._maintenance_loop,
            name="bxi-maintenance",
            daemon=False,
        )
        self._maintenance_thread = maintenance_thread
        try:
            maintenance_thread.start()
            if self._native_coordinator is not None:
                self._native_coordinator.start()
                self._log(
                    "info",
                    f"[RL] C++ 零 GIL 实时控制引擎已启动 period_ms={self.config.period_sec * 1000.0:.2f} "
                    f"budget_ms={self.config.compute_budget_sec * 1000.0:.2f}",
                )
            else:
                self.scheduler.start()
            self._started = True
        except BaseException:
            self._stop_event.set()
            if self._native_coordinator is not None:
                self._native_coordinator.stop()
            else:
                self.scheduler.stop()
            self._join_maintenance_thread()
            self._restore_python_switch_interval()
            if hasattr(gc, "unfreeze"):
                gc.unfreeze()
            raise

    def request_stop(self) -> None:
        """Nonblocking cancellation; normal close() still joins and cleans up."""
        self._stop_event.set()
        if self._native_coordinator is not None:
            self._native_coordinator.request_stop()
        self.scheduler.request_stop()

    def stop(self) -> None:
        self.request_stop()
        first_error: Exception | None = None
        try:
            if self._native_coordinator is not None:
                self._native_coordinator.stop()
            self.scheduler.stop()
        except Exception as exc:
            first_error = exc

        background_error = self._join_maintenance_thread()
        self._drain_transition_logs()
        if first_error is None:
            first_error = background_error
        self._started = False
        self._restore_python_switch_interval()
        if hasattr(gc, "unfreeze"):
            gc.unfreeze()
        if first_error is not None:
            raise first_error

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        first_error: Exception | None = None
        try:
            self.stop()
        except Exception as exc:
            first_error = exc
        try:
            if self._native_coordinator is not None:
                self._native_coordinator.close()
                self._native_coordinator = None
            with self._framework_lock:
                self.framework.close()
        except Exception as exc:
            if first_error is None:
                first_error = exc
            else:
                self._log("warning", f"[RL] 清理控制框架失败 err={exc}")
        finally:
            if hasattr(gc, "unfreeze"):
                gc.unfreeze()
        if first_error is not None:
            raise first_error

    def attach_executor(self, executor: ExecutorLike) -> None:
        with self._framework_lock:
            self.framework.attach_executor(executor)

    def detach_executor(self) -> None:
        with self._framework_lock:
            self.framework.detach_executor()

    def extract_remote_events(
        self,
        values: object,
        *,
        sync_only: bool = False,
    ) -> list[str]:
        with self._remote_event_lock:
            return self.framework.extract_remote_events(values, sync_only=sync_only)

    def request_state(
        self,
        state_name: str,
        *,
        trigger: str,
        transition: TransitionSpec = None,
        delay: float = 0.0,
        force: bool = False,
    ) -> bool:
        coord = self._native_coordinator
        if coord is not None:
            return coord.request_state(
                state_name, trigger=trigger, transition=transition, delay=delay, force=force
            )
        with self._framework_lock:
            return self.framework.request_state(
                state_name,
                trigger=trigger,
                transition=transition,
                delay=delay,
                force=force,
            )

    def snapshot(self, *, include_graph: bool = False) -> dict[str, object] | None:
        """Allow one control period to find a safe window for a fresh snapshot."""
        # A periodic status timer can land in the same guard window every tick.
        if not self._wait_for_maintenance_window(self.period_sec):
            return None
        if not self._framework_lock.acquire(blocking=False):
            return None
        try:
            if self._native_coordinator is not None:
                self._native_coordinator.sync_telemetry_to_framework()
            info = self.framework.snapshot(include_graph=include_graph)
            info["control_timing"] = (
                self._native_coordinator.status_snapshot()
                if self._native_coordinator is not None
                else self.scheduler.status_snapshot()
            )
        finally:
            self._framework_lock.release()
        info["events"] = list(self._last_control_events)
        return info

    def _run_control_cycle(self) -> ControlCycleResult:
        if self._stop_event.is_set():
            return ControlCycleResult(state="stopping", active=False)
        if not self._platform.startup_step(time.monotonic()):
            return ControlCycleResult(state="startup", active=False)

        observation, events = self._platform.snapshot_control_inputs()
        if self._stop_event.is_set():
            return ControlCycleResult(state="stopping", active=False)
        events = tuple(events)
        self._last_control_events = events

        with self._framework_lock:
            if self._stop_event.is_set():
                return ControlCycleResult(state="stopping", active=False)
            cycle_period_sec = self.scheduler.period_sec
            frame = self.framework.update(
                observation,
                events,
                cycle_period_sec,
            )
            state_name = self.framework.current_state_name
            next_period_sec = self.framework.desired_control_period

        if frame is not None and not self._stop_event.is_set():
            self._platform.publish_motor_frame(frame, state_name=state_name)
        return ControlCycleResult(
            state=state_name,
            next_period_sec=next_period_sec,
        )

    def _maintenance_loop(self) -> None:
        self._cpu_usage.sample()  # Baseline before the first maintenance wait.
        period_sec = 1.0 / self.config.maintenance_hz
        next_maintenance_at = time.monotonic() + period_sec
        next_statistics_at = time.monotonic() + self.config.statistics_interval_sec
        while not self._stop_event.is_set():
            delay = max(0.0, next_maintenance_at - time.monotonic())
            if self._stop_event.wait(delay):
                break
            now = time.monotonic()
            next_maintenance_at += period_sec
            if now >= next_maintenance_at:
                skipped = int((now - next_maintenance_at) // period_sec) + 1
                next_maintenance_at += skipped * period_sec

            self._drain_transition_logs()
            self._drain_deadline_misses()

            if self._wait_for_maintenance_window(self.period_sec):
                if self._framework_lock.acquire(blocking=False):
                    try:
                        if self._native_coordinator is not None:
                            self._native_coordinator.sync_telemetry_to_framework()
                        self.framework.maintenance_update()
                    except Exception as exc:
                        self._log("warning", f"[RL] 后台维护任务执行失败 err={exc}")
                    finally:
                        self._framework_lock.release()

            self._cpu_usage.sample()
            now = time.monotonic()
            if now >= next_statistics_at:
                self._report_control_timing()
                next_statistics_at = now + self.config.statistics_interval_sec

    def _drain_transition_logs(self) -> None:
        while True:
            try:
                message = self._transition_logs.get_nowait()
            except Empty:
                return
            self.loggers.framework("state_machine").info(message)

    def _enqueue_deadline_miss(self, miss: dict[str, object]) -> None:
        # Wake-only misses remain in scheduler statistics, but do not trigger
        # warning I/O or pollute a later completion-deadline warning summary.
        if float(miss["finish_late_ms"]) <= self.config.deadline_tolerance_sec * 1000.0:
            return
        self._deadline_miss_queue.put(dict(miss))

    def _drain_deadline_misses(self) -> None:
        tolerance_ms = self.config.deadline_tolerance_sec * 1000.0
        if self._native_coordinator is not None:
            for miss in self._native_coordinator.drain_completion_misses():
                self._merge_deadline_miss(miss, tolerance_ms=tolerance_ms)
        while True:
            try:
                miss = self._deadline_miss_queue.get_nowait()
            except Empty:
                break
            self._merge_deadline_miss(miss, tolerance_ms=tolerance_ms)

        summary = self._pending_deadline_summary
        if summary is None:
            return
        now = time.monotonic()
        if (
            now - self._last_deadline_warning_at
            < self.config.deadline_warning_interval_sec
        ):
            return

        budget_ms = self.config.compute_budget_sec * 1000.0
        period_ms = float(summary["period_ms"])
        wake_events = int(summary["wake_events"])
        finish_events = int(summary["finish_events"])
        cause = "cycle_overrun" if wake_events == 0 else "wake_and_cycle_overrun"
        logged = self._log(
            "warning",
            f"[RL] 控制周期时序超限 state={summary['state']} events={summary['events']} "
            f"wake_over={wake_events} finish_over={finish_events} "
            f"max_wake_ms={summary['max_wake_late_ms']:.2f} tol_ms={tolerance_ms:.2f} "
            f"max_cycle_ms={summary['max_cycle_ms']:.2f} budget_ms={budget_ms:.2f} "
            f"period_ms={period_ms:.2f} max_finish_late_ms={summary['max_finish_late_ms']:.2f} "
            f"cause={cause} total={summary['latest_count']}",
        )
        if logged:
            self._pending_deadline_summary = None
            self._last_deadline_warning_at = now

    def _merge_deadline_miss(
        self,
        miss: dict[str, object],
        *,
        tolerance_ms: float,
    ) -> None:
        """Merge hot-path timing events without doing log I/O per cycle."""
        wake_late_ms = float(miss["wake_late_ms"])
        cycle_ms = float(miss["cycle_ms"])
        finish_late_ms = float(miss["finish_late_ms"])
        summary = self._pending_deadline_summary
        if summary is None:
            summary = {
                "state": str(miss["state"]),
                "period_ms": float(miss["period_ms"]),
                "events": 0,
                "wake_events": 0,
                "finish_events": 0,
                "max_wake_late_ms": 0.0,
                "max_cycle_ms": 0.0,
                "max_finish_late_ms": 0.0,
                "latest_count": 0,
            }
            self._pending_deadline_summary = summary
        summary["state"] = str(miss["state"])
        summary["period_ms"] = float(miss["period_ms"])
        summary["events"] = int(summary["events"]) + 1
        if wake_late_ms > tolerance_ms:
            summary["wake_events"] = int(summary["wake_events"]) + 1
        if finish_late_ms > tolerance_ms:
            summary["finish_events"] = int(summary["finish_events"]) + 1
        summary["max_wake_late_ms"] = max(
            float(summary["max_wake_late_ms"]), wake_late_ms
        )
        summary["max_cycle_ms"] = max(
            float(summary["max_cycle_ms"]), cycle_ms
        )
        summary["max_finish_late_ms"] = max(
            float(summary["max_finish_late_ms"]), finish_late_ms
        )
        summary["latest_count"] = max(
            int(summary["latest_count"]), int(miss["count"])
        )

    def _join_maintenance_thread(self) -> Exception | None:
        thread = self._maintenance_thread
        if thread is not None and thread is not current_thread() and thread.ident:
            thread.join(timeout=5.0)
            if thread.is_alive():
                return RuntimeError(
                    "control maintenance thread did not stop within timeout"
                )
        self._maintenance_thread = None
        return None

    def _wait_for_maintenance_window(self, timeout_sec: float) -> bool:
        coord = self._native_coordinator
        if coord is not None and not coord.uses_python_cycle:
            # Steady-state C++ 50 Hz loop runs lock-free outside Python; maintenance is safe immediately.
            return not self._stop_event.is_set()
        wait_deadline = time.monotonic() + max(0.0, timeout_sec)
        while True:
            if self._stop_event.is_set():
                return False
            wait_sec = (
                coord.maintenance_wait_sec(self.config.maintenance_guard_sec)
                if coord is not None
                else self.scheduler.maintenance_wait_sec(
                    self.config.maintenance_guard_sec
                )
            )
            if wait_sec <= 0.0:
                return True
            remaining = wait_deadline - time.monotonic()
            if remaining <= 0.0:
                return False
            if self._stop_event.wait(min(wait_sec, remaining)):
                return False

    def _report_control_timing(self) -> None:
        timing = (
            self._native_coordinator.timing_snapshot(reset_window=True)
            if self._native_coordinator is not None
            else self.scheduler.timing_snapshot(reset_window=True)
        )
        total_cycles = int(timing["total_cycles"])
        total_budget_overruns = int(timing["total_budget_overruns"])
        total_misses = int(timing["total_deadline_misses"])
        total_skipped = int(timing["total_skipped_periods"])
        cycles_since_report = max(
            0,
            total_cycles - self._last_reported_total_cycles,
        )
        budget_overruns_since_report = max(
            0,
            total_budget_overruns - self._last_reported_total_budget_overruns,
        )
        misses_since_report = max(
            0,
            total_misses - self._last_reported_total_deadline_misses,
        )
        skipped_since_report = max(
            0,
            total_skipped - self._last_reported_total_skipped_periods,
        )
        wake = timing["wake_late_ms"]
        cycle = timing["cycle_ms"]
        interval = timing["frame_interval_ms"]
        period_ms = float(timing["period_ms"])
        budget_ms = self.config.compute_budget_sec * 1000.0
        miss_rate = (
            100.0 * misses_since_report / cycles_since_report
            if cycles_since_report > 0
            else 0.0
        )
        cpu = self._cpu_usage.snapshot()
        if cpu.samples:
            cpu_detail = (
                f"cpu_min={cpu.minimum:.1f}% cpu_max={cpu.maximum:.1f}% "
                f"cpu_avg={cpu.average:.1f}% cpu_samples={cpu.samples}"
            )
        else:
            cpu_detail = f"cpu=unavailable cpu_invalid={cpu.unavailable_samples}"
        message = (
            f"[RL] 控制周期性能统计 state={timing['state']} cycles={cycles_since_report} "
            f"misses={misses_since_report} miss_rate={miss_rate:.2f}% "
            f"budget_over={budget_overruns_since_report} skipped={skipped_since_report} "
            f"p99_wake_ms={wake['p99']:.2f} p99_cycle_ms={cycle['p99']:.2f} "
            f"max_cycle_ms={cycle['max']:.2f} p99_interval_ms={interval['p99']:.2f} "
            f"max_interval_ms={interval['max']:.2f} period_ms={period_ms:.2f} "
            f"budget_ms={budget_ms:.2f} total_misses={total_misses} {cpu_detail}"
        )
        logged = self._log("debug", message)
        if logged:
            self._cpu_usage.snapshot(reset_window=True)
            self._last_reported_total_cycles = total_cycles
            self._last_reported_total_budget_overruns = total_budget_overruns
            self._last_reported_total_deadline_misses = total_misses
            self._last_reported_total_skipped_periods = total_skipped

    def _on_control_fatal(self, message: str) -> None:
        self._stop_event.set()
        callback = self._external_fatal_callback
        if callback is not None:
            callback(message)

    def _restore_python_switch_interval(self) -> None:
        original = self._original_python_switch_interval
        self._original_python_switch_interval = None
        if original is not None:
            sys.setswitchinterval(original)

    def _log(self, level: str, message: str) -> bool:
        return log_at(self._logger, level, message)


__all__ = [
    "ControlPlatformAdapter",
    "ControlRuntimeConfig",
    "RobotControlRuntime",
]
