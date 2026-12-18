"""Resident ROS 2 RL lifecycle manager service (bxi-rl-controller.service)."""

from __future__ import annotations

import json
from pathlib import Path
import time
import signal
import sys

import communication.msg as bxiMsg
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
from std_srvs.srv import SetBool

from bxi_rl_framework.rl_runtime_manager import (
    DEFAULT_LAUNCH_FILE,
    DEFAULT_PACKAGE_NAME,
    RlLifecycleController,
    encode_json_payload,
)


class RlManagerNode(Node):
    """Thin resident daemon exposing /rl/runtime/set_active and /rl/runtime/status."""

    def __init__(self) -> None:
        super().__init__("bxi_rl_manager")

        self.declare_parameter("service_name", "/rl/runtime/set_active")
        self.declare_parameter("status_topic", "/rl/runtime/status")
        self.declare_parameter("control_owner_topic", "/hardware/control_owner")
        self.declare_parameter("diagnostics_topic", "/hardware/diagnostics")
        self.declare_parameter("start_timeout_sec", 25.0)
        self.declare_parameter("stop_grace_sec", 17.0)
        self.declare_parameter("default_launch", DEFAULT_LAUNCH_FILE)
        self.declare_parameter("default_package", DEFAULT_PACKAGE_NAME)

        service_name = str(self.get_parameter("service_name").value)
        status_topic = str(self.get_parameter("status_topic").value)
        owner_topic = str(self.get_parameter("control_owner_topic").value)
        diag_topic = str(self.get_parameter("diagnostics_topic").value)
        start_timeout = float(self.get_parameter("start_timeout_sec").value)
        stop_grace = float(self.get_parameter("stop_grace_sec").value)
        default_launch = str(self.get_parameter("default_launch").value)
        default_package = str(self.get_parameter("default_package").value)

        self._cb_group = ReentrantCallbackGroup()

        latched_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        # Humble rclpy drops DDS timestamps. Never replay historical fault edges.
        diag_qos = QoSProfile(depth=100, durability=DurabilityPolicy.VOLATILE)
        self._diagnostics = {}
        for catalog in (
            "/opt/bxi/bxi_diagnose/share/bxi_diagnose/config/diagnostic_codes.json",
            "/opt/bxi/bxi_ros2_pkg/share/communication/config/diagnostic_codes.json",
        ):
            try:
                errors = json.loads(Path(catalog).read_text())["errors"]
                if isinstance(errors, dict):
                    self._diagnostics = errors
                    break
            except (OSError, ValueError, KeyError, TypeError):
                continue

        self._status_pub = self.create_publisher(String, status_topic, latched_qos)

        self.controller = RlLifecycleController(
            on_status_changed=self._publish_status,
            start_timeout_sec=start_timeout,
            stop_grace_sec=stop_grace,
            default_launch=default_launch,
            default_package=default_package,
            log_info=lambda msg: self.get_logger().info(msg),
            log_warn=lambda msg: self.get_logger().warning(msg),
            log_error=lambda msg: self.get_logger().error(msg),
        )

        self._owner_sub = self.create_subscription(
            String,
            owner_topic,
            self._on_control_owner,
            latched_qos,
            callback_group=self._cb_group,
        )
        self._ready_sub = self.create_subscription(
            String, "/rl/runtime/worker_ready", self._on_worker_ready, latched_qos,
            callback_group=self._cb_group,
        )
        self._diag_sub = self.create_subscription(
            bxiMsg.DiagnosticEvent,
            diag_topic,
            self._on_diagnostic,
            diag_qos,
            callback_group=self._cb_group,
        )

        self._srv = self.create_service(
            SetBool,
            service_name,
            self._handle_set_active,
            callback_group=self._cb_group,
        )
        self._health_timer = self.create_timer(
            0.1,
            self.controller.poll_health,
            callback_group=self._cb_group,
        )

        self._publish_status(self.controller.status_snapshot())
        self.get_logger().info(
            f"[RL] 常驻 RL 生命周期管理服务已就绪 service={service_name} "
            f"status_topic={status_topic} default_package={default_package} "
            f"default_launch={default_launch}"
        )

    def _publish_status(self, payload: dict) -> None:
        if not self.context.ok():
            return
        msg = String()
        msg.data = encode_json_payload(payload)
        try:
            self._status_pub.publish(msg)
        except Exception:
            pass

    def _on_control_owner(self, msg: String) -> None:
        self.controller.on_control_owner(msg.data)

    def _on_worker_ready(self, msg: String) -> None:
        worker_id, _, owner = msg.data.partition(":")
        if worker_id and owner:
            self.controller.on_worker_ready(worker_id, owner)

    def _on_diagnostic(self, msg: bxiMsg.DiagnosticEvent) -> None:
        if not msg.active or not msg.source or len(msg.source) > 256:
            return
        entry = self._diagnostics.get(f"0x{msg.code & 0xDFFF:04X}")
        fault = {"source": msg.source, "code": msg.code, "priority": msg.code >> 14,
                 "blocking": bool(msg.code & 0x2000)}
        if isinstance(entry, dict):
            for key in ("condition", "description", "troubleshooting"):
                if key in entry:
                    fault[key] = entry[key]
        self.controller.on_diagnostic_event(fault, time.time_ns())

    def _handle_set_active(
        self, request: SetBool.Request, response: SetBool.Response
    ) -> SetBool.Response:
        result = self.controller.set_active(bool(request.data))
        response.success = bool(result.get("success", False))
        response.message = encode_json_payload(result)
        return response

    def destroy_node(self) -> bool:
        self.controller.shutdown()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = RlManagerNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)

    stopping = False

    def _signal_handler(_signum, _frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGTERM, _signal_handler)
    signal.signal(signal.SIGINT, _signal_handler)

    try:
        while not stopping and node.context.ok():
            executor.spin_once(timeout_sec=0.1)
    finally:
        try:
            node.destroy_node()
        finally:
            executor.shutdown()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main(sys.argv)
