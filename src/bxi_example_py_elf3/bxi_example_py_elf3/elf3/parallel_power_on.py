"""Parallel hardware power-on coordinator with cancellation and rollback."""

from __future__ import annotations

from dataclasses import dataclass, replace
from threading import Event, Lock, Thread
import time
from typing import Callable


@dataclass(frozen=True, slots=True)
class PowerOnAttemptResult:
    """Outcome of a single hardware reset_step=1 power-on request."""

    success: bool
    error_code: int = 0
    active_owner: str = ""
    message: str = ""
    rejected: bool = False
    timed_out: bool = False
    dur_ms: float = 0.0
    outcome_unknown: bool = False


@dataclass(slots=True)
class ParallelPowerOnState:
    """Thread-safe snapshot of parallel hardware power-on progress."""

    started: bool = False
    finished: bool = False
    succeeded: bool = False
    cancelled: bool = False
    transferred: bool = False
    rolled_back: bool = False
    outcome_unknown: bool = False
    completed_at: float = 0.0
    error_code: int = 0
    active_owner: str = ""
    message: str = ""
    rejected: bool = False
    timed_out: bool = False
    dur_ms: float = 0.0


class ParallelPowerOnCoordinator:
    """Run hardware reset_step=1 concurrently with Mod/model loading.

    Guarantees:
    1. If hardware power-on fails or is rejected, ``cancel_event`` is set
       immediately so Mod/model loading aborts early.
    2. If Mod/model loading fails or process shuts down early after power-on
       succeeded, ``abort_and_rollback`` waits for any in-flight power-on RPC
       and sends reset_step=0 to power off and release the hardware lock.
    3. Succeeding ``reset_step=1`` enables full actuator control directly
       (no secondary ``reset_step=2`` or extra settle wait).
    """

    def __init__(
        self,
        *,
        cancel_event: Event,
        check_imu_ready: Callable[[], bool],
        power_on: Callable[[], PowerOnAttemptResult],
        release_lock: Callable[[], bool],
        imu_required: bool,
        imu_timeout_sec: float,
        should_abort: Callable[[], bool] | None = None,
        log_info: Callable[[str], None] | None = None,
        log_warn: Callable[[str], None] | None = None,
        log_error: Callable[[str], None] | None = None,
    ) -> None:
        self._cancel_event = cancel_event
        self._check_imu_ready = check_imu_ready
        self._power_on = power_on
        self._release_lock = release_lock
        self._imu_required = bool(imu_required)
        self._imu_timeout_sec = max(0.1, float(imu_timeout_sec))
        self._should_abort = should_abort or (lambda: False)
        self._log_info = log_info or (lambda _m: None)
        self._log_warn = log_warn or (lambda _m: None)
        self._log_error = log_error or (lambda _m: None)

        self._lock = Lock()
        self._rollback_lock = Lock()
        self._done = Event()
        self._state = ParallelPowerOnState()
        self._thread: Thread | None = None

    def start(self) -> None:
        with self._lock:
            if self._state.started:
                return
            self._state.started = True
        self._thread = Thread(
            target=self._run,
            name="bxi-parallel-power-on",
            daemon=False,
        )
        self._thread.start()

    def is_done(self) -> bool:
        return self._done.is_set()

    def snapshot(self) -> ParallelPowerOnState:
        with self._lock:
            return replace(self._state)

    def poll_for_startup(self) -> tuple[str, ParallelPowerOnState | None]:
        if not self._done.is_set():
            return "pending", None
        with self._lock:
            if self._state.succeeded and not self._cancel_event.is_set():
                self._state.transferred = True
                return "succeeded", replace(self._state)
            return "failed", replace(self._state)

    def abort_and_rollback(self, *, reason: str = "startup_aborted") -> bool:
        """The RPC has its own deadline. Keep ROS alive until its outcome is known."""
        self._cancel_event.set()
        if self._thread is not None:
            self._thread.join()
        with self._rollback_lock:
            state = self.snapshot()
            if state.transferred or state.rolled_back or not (state.succeeded or state.outcome_unknown):
                return False
            self._log_warn(f"[RL] 取消启动，按本次 owner 下电释锁 reason={reason}")
            try:
                released = self._release_lock()
            except Exception as exc:
                self._log_error(f"[RL] 回滚释放硬件锁异常 reason={reason} err={exc}")
                return False
            if released:
                with self._lock:
                    self._state.rolled_back = True
            else:
                self._log_warn(f"[RL] 回滚释放硬件锁未确认成功 reason={reason}")
            return released

    def _run(self) -> None:
        try:
            if self._imu_required and not self._wait_for_imu():
                return
            if self._cancel_event.is_set() or self._should_abort():
                with self._lock:
                    self._state.finished = True
                    self._state.cancelled = True
                    self._state.message = "cancelled before power-on request"
                return

            self._log_info("[RL] 启动并行硬件上电抢锁（与 Mod/模型加载并发） step=1")
            result = self._power_on()
            completed_at = time.monotonic()
            with self._lock:
                self._state.finished = True
                self._state.succeeded = bool(result.success)
                self._state.outcome_unknown = result.outcome_unknown
                self._state.completed_at = completed_at
                self._state.error_code = int(result.error_code)
                self._state.active_owner = str(result.active_owner or "")
                self._state.message = str(result.message or "")
                self._state.rejected = bool(result.rejected)
                self._state.timed_out = bool(result.timed_out)
                self._state.dur_ms = float(result.dur_ms)
            if not result.success:
                self._cancel_event.set()
        except BaseException as exc:
            with self._lock:
                self._state.finished = True
                self._state.succeeded = False
                self._state.error_code = -1
                self._state.message = str(exc)
            self._log_error(f"[RL] 并行硬件上电线程异常 err={exc}")
            self._cancel_event.set()
        finally:
            self._done.set()

    def _wait_for_imu(self) -> bool:
        started = time.monotonic()
        next_warn = started + 2.0
        while not self._check_imu_ready():
            if self._cancel_event.is_set() or self._should_abort():
                with self._lock:
                    self._state.finished = True
                    self._state.cancelled = True
                    self._state.message = "cancelled while waiting for IMU"
                return False
            now = time.monotonic()
            if now - started >= self._imu_timeout_sec:
                msg = (
                    f"IMU startup timeout ({self._imu_timeout_sec:.1f}s) "
                    "before hardware power-on"
                )
                self._log_error(
                    f"[RL] 并行启动等待 IMU 超时，中止硬件上电 timeout={self._imu_timeout_sec:.1f}s"
                )
                with self._lock:
                    self._state.finished = True
                    self._state.succeeded = False
                    self._state.timed_out = True
                    self._state.error_code = -2
                    self._state.message = msg
                self._cancel_event.set()
                return False
            if now >= next_warn:
                self._log_warn("[RL] 并行启动等待首帧 IMU 数据中")
                next_warn = now + 5.0
            time.sleep(0.01)
        return True


__all__ = [
    "ParallelPowerOnCoordinator",
    "ParallelPowerOnState",
    "PowerOnAttemptResult",
]
