"""Shared shutdown, startup readiness and owner-scoped reset for ELF3 workers."""

import os
import signal
from threading import Event, Lock
import time

from communication.srv import RobotReset
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String

from .parallel_power_on import PowerOnAttemptResult
from .ros_messages import robot_reset_request

_RESET_CLIENT_ATTR = "_hardware_reset_client"
_RESET_CLIENT_LOCK = Lock()


def init_worker(args) -> Event:
    # The default signal handlers invalidate the ROS context before reset_step=0.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    cancel = Event()

    def request_stop(_signum, _frame):
        cancel.set()

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    return cancel


def spin_worker(node, executor, cancel: Event) -> None:
    worker_id = os.environ.get("BXI_RL_WORKER_ID")
    if worker_id:
        ready = node.create_publisher(
            String, "/rl/runtime/worker_ready",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
    while node.context.ok() and not cancel.is_set():
        executor.spin_once(timeout_sec=0.05)
        if worker_id and node.step == 1 and node._fast_io.native.has_published_cmd:
            ready.publish(String(data=f"{worker_id}:{node.owner_id}"))
            worker_id = None


class _HardwareResetClient:
    """Reusable dedicated ROS 2 node and executor for owner-scoped robot_reset RPCs."""

    def __init__(self, parent_node, service: str) -> None:
        self.service = service
        self.context = parent_node.context
        self._call_lock = Lock()
        self._closed = False
        self._client_node = rclpy.create_node(
            f"{parent_node.get_name()}_reset_{os.getpid()}",
            context=parent_node.context,
            use_global_arguments=False,
        )
        self._executor = SingleThreadedExecutor(context=parent_node.context)
        try:
            self._executor.add_node(self._client_node)
            self._client = self._client_node.create_client(RobotReset, service)
        except Exception:
            self._closed = True
            try:
                self._executor.shutdown()
            except Exception:
                pass
            try:
                self._client_node.destroy_node()
            except Exception:
                pass
            raise

    @property
    def is_usable(self) -> bool:
        return not self._closed and self.context.ok()

    def matches(self, parent_node, service: str) -> bool:
        return (
            self.is_usable
            and self.service == service
            and self.context is parent_node.context
        )

    def call(
        self,
        parent_node,
        step: int,
        *,
        timeout: float,
        release: bool | None = None,
    ) -> tuple[PowerOnAttemptResult, bool]:
        """Run one robot_reset RPC; returns (result, should_rebuild_client)."""
        with self._call_lock:
            if not self.is_usable:
                return (
                    PowerOnAttemptResult(
                        False,
                        error_code=-1,
                        outcome_unknown=False,
                        message="reset client closed",
                    ),
                    True,
                )
            sent = False
            try:
                deadline = time.monotonic() + timeout
                while not self._client.wait_for_service(timeout_sec=0.1):
                    if step and parent_node._startup_cancel_event.is_set():
                        return (
                            PowerOnAttemptResult(False, error_code=-3, message="cancelled"),
                            False,
                        )
                    if time.monotonic() >= deadline or not parent_node.context.ok():
                        parent_node.get_logger().error(
                            f"[RL] 等待复位服务超时 service={self.service}"
                        )
                        return (
                            PowerOnAttemptResult(
                                False,
                                error_code=-2,
                                timed_out=True,
                                message="reset service unavailable",
                            ),
                            False,
                        )
                if step and parent_node._startup_cancel_event.is_set():
                    return (
                        PowerOnAttemptResult(False, error_code=-3, message="cancelled"),
                        False,
                    )

                effective_release = (step == 1) if release is None else bool(release)
                request = robot_reset_request(
                    step,
                    effective_release,
                    owner_id=parent_node.owner_id,
                    lease_timeout_ms=15000 if step == 1 else 0,
                )
                started = time.monotonic()
                future = self._client.call_async(request)
                sent = True
                self._executor.spin_until_future_complete(future, timeout_sec=timeout)
                duration = (time.monotonic() - started) * 1000.0
                if not future.done():
                    try:
                        self._client.remove_pending_request(future)
                    except Exception:
                        pass
                    parent_node.get_logger().error(
                        f"[RL] 硬件复位超时 step={step} owner={parent_node.owner_id}"
                    )
                    return (
                        PowerOnAttemptResult(
                            False,
                            error_code=-2,
                            timed_out=True,
                            outcome_unknown=True,
                            dur_ms=duration,
                            message="reset timeout",
                        ),
                        False,
                    )
                response = future.result()
                ok = response.is_success
                owner = response.active_owner_id
                log = parent_node.get_logger().info if ok else parent_node.get_logger().error
                log(
                    f"[RL] 硬件复位 step={step} owner={parent_node.owner_id} "
                    f"active_owner={owner!r} code={response.error_code} "
                    f"dur_ms={duration:.0f} detail={response.message}"
                )
                return (
                    PowerOnAttemptResult(
                        ok,
                        error_code=response.error_code,
                        active_owner=owner,
                        message=response.message,
                        rejected=not ok,
                        outcome_unknown=not ok and owner == parent_node.owner_id,
                        dur_ms=duration,
                    ),
                    False,
                )
            except Exception as exc:
                parent_node.get_logger().error(f"[RL] 硬件复位失败 step={step} err={exc}")
                return (
                    PowerOnAttemptResult(
                        False,
                        error_code=-1,
                        outcome_unknown=sent,
                        message=str(exc),
                    ),
                    True,
                )

    def close(self) -> None:
        with self._call_lock:
            if self._closed:
                return
            self._closed = True
            try:
                self._executor.shutdown()
            except Exception:
                pass
            try:
                self._client_node.destroy_node()
            except Exception:
                pass


def _get_or_create_reset_client(node) -> _HardwareResetClient:
    service = node.topic_prefix + "robot_reset"
    stale: _HardwareResetClient | None = None
    with _RESET_CLIENT_LOCK:
        existing = getattr(node, _RESET_CLIENT_ATTR, None)
        if existing is not None and existing.matches(node, service):
            return existing
        stale = existing
        created = _HardwareResetClient(node, service)
        setattr(node, _RESET_CLIENT_ATTR, created)
    if stale is not None:
        stale.close()
    return created


def prepare_reset_client(node) -> None:
    """Pre-create the dedicated robot_reset client so DDS discovery overlaps startup."""
    _get_or_create_reset_client(node)


def close_reset_client(node) -> None:
    """Destroy the dedicated robot_reset client after shutdown/release completes."""
    with _RESET_CLIENT_LOCK:
        existing = getattr(node, _RESET_CLIENT_ATTR, None)
        if existing is not None:
            setattr(node, _RESET_CLIENT_ATTR, None)
    if existing is not None:
        existing.close()


def reset_hardware(
    node,
    step: int,
    *,
    timeout: float,
    release: bool | None = None,
) -> PowerOnAttemptResult:
    """Call owner-scoped robot_reset on the worker's dedicated reusable client."""
    try:
        client = _get_or_create_reset_client(node)
    except Exception as exc:
        node.get_logger().error(f"[RL] 硬件复位失败 step={step} err={exc}")
        return PowerOnAttemptResult(False, error_code=-1, outcome_unknown=False, message=str(exc))
    result, broken = client.call(node, step, timeout=timeout, release=release)
    if broken:
        with _RESET_CLIENT_LOCK:
            if getattr(node, _RESET_CLIENT_ATTR, None) is client:
                setattr(node, _RESET_CLIENT_ATTR, None)
        client.close()
    return result


def release_hardware(node) -> bool:
    # Step 0 is idempotent. The hardware checks owner_id and force remains false.
    for _ in range(2):
        result = reset_hardware(node, 0, timeout=1.5)
        if result.success:
            return True
        if result.active_owner and result.active_owner != node.owner_id:
            break
    node.get_logger().error(f"[RL] 下电释锁未确认 owner={node.owner_id}")
    return False
