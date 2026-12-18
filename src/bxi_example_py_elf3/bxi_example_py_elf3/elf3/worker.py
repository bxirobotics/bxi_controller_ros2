"""Shared shutdown, startup readiness and owner-scoped reset for ELF3 workers."""

import os
import signal
from threading import Event
import time

from communication.srv import RobotReset
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String

from .parallel_power_on import PowerOnAttemptResult
from .ros_messages import robot_reset_request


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
        if worker_id and node.step == 2 and node._fast_io.native.has_published_cmd:
            ready.publish(String(data=f"{worker_id}:{node.owner_id}"))
            worker_id = None


def reset_hardware(node, step: int, *, timeout: float) -> PowerOnAttemptResult:
    """Use an independent executor before startup and after the control loop stops."""
    service = node.topic_prefix + "robot_reset"
    client_node = rclpy.create_node(
        f"{node.get_name()}_reset_{step}_{os.getpid()}",
        context=node.context, use_global_arguments=False,
    )
    executor = SingleThreadedExecutor(context=node.context)
    sent = False
    try:
        client = client_node.create_client(RobotReset, service)
        deadline = time.monotonic() + timeout
        while not client.wait_for_service(timeout_sec=0.1):
            if step and node._startup_cancel_event.is_set():
                return PowerOnAttemptResult(False, error_code=-3, message="cancelled")
            if time.monotonic() >= deadline or not node.context.ok():
                node.get_logger().error(f"[RL] 等待复位服务超时 service={service}")
                return PowerOnAttemptResult(False, error_code=-2, timed_out=True,
                                            message="reset service unavailable")
        if step and node._startup_cancel_event.is_set():
            return PowerOnAttemptResult(False, error_code=-3, message="cancelled")
        request = robot_reset_request(
            step, step == 2, owner_id=node.owner_id, lease_timeout_ms=15000 if step == 1 else 0,
        )
        started = time.monotonic()
        future = client.call_async(request)
        sent = True
        executor.add_node(client_node)
        executor.spin_until_future_complete(future, timeout_sec=timeout)
        duration = (time.monotonic() - started) * 1000
        if not future.done():
            node.get_logger().error(f"[RL] 硬件复位超时 step={step} owner={node.owner_id}")
            return PowerOnAttemptResult(False, error_code=-2, timed_out=True,
                                        outcome_unknown=True, dur_ms=duration, message="reset timeout")
        response = future.result()
        ok = response.is_success
        owner = response.active_owner_id
        log = node.get_logger().info if ok else node.get_logger().error
        log(f"[RL] 硬件复位 step={step} owner={node.owner_id} active_owner={owner!r} "
            f"code={response.error_code} dur_ms={duration:.0f} detail={response.message}")
        return PowerOnAttemptResult(
            ok, error_code=response.error_code, active_owner=owner, message=response.message,
            rejected=not ok, outcome_unknown=not ok and owner == node.owner_id, dur_ms=duration,
        )
    except Exception as exc:
        node.get_logger().error(f"[RL] 硬件复位失败 step={step} err={exc}")
        return PowerOnAttemptResult(False, error_code=-1, outcome_unknown=sent, message=str(exc))
    finally:
        executor.shutdown()
        client_node.destroy_node()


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
