"""Standalone motion_commands alternating test publisher (also available in tools/remote_motion_test.py)."""

from __future__ import annotations

import argparse
import math
import sys
import time

import communication.msg as bxiMsg
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from rclpy.utilities import remove_ros_args


class RemotePyTestNode(Node):
    def __init__(self, *, speed: float = 0.2, period_sec: float = 2.0) -> None:
        super().__init__("remote_py_test")
        qos = QoSProfile(
            depth=1,
            durability=qos_profile_sensor_data.durability,
            reliability=qos_profile_sensor_data.reliability,
        )
        self.joy_pub = self.create_publisher(bxiMsg.MotionCommands, "motion_commands", qos)
        self.dir = -1
        self.speed = abs(float(speed))
        self._period_ns = max(10_000_000, int(round(period_sec * 1e9)))
        self.timer = self.create_timer(0.01, self.timer_callback)

    def timer_callback(self) -> None:
        if self.timer.timer_period_ns != self._period_ns:
            self.timer.timer_period_ns = self._period_ns
            self.timer.reset()

        msg = bxiMsg.MotionCommands()
        msg.vel_des.y = 0.0
        msg.yawdot_des = 0.0
        msg.vel_des.x = self.speed if self.dir == 1 else -self.speed
        self.dir *= -1
        self.joy_pub.publish(msg)
        self.get_logger().info(f"[RL] 发送测试速度指令 vel_des_x={msg.vel_des.x:.2f}")

    def publish_zero(self) -> None:
        if not self.context.ok():
            return
        msg = bxiMsg.MotionCommands()
        msg.vel_des.x = 0.0
        msg.vel_des.y = 0.0
        msg.yawdot_des = 0.0
        self.joy_pub.publish(msg)


def main(args=None) -> None:
    parser = argparse.ArgumentParser(
        description="Send alternating forward/backward motion_commands.", allow_abbrev=False
    )
    parser.add_argument("--delay-sec", type=float, default=0.0, help="Initial startup delay in seconds.")
    parser.add_argument("--speed", type=float, default=0.2, help="Alternating vx magnitude (m/s).")
    parser.add_argument("--period-sec", type=float, default=2.0, help="Toggle interval in seconds.")
    argv = sys.argv if args is None else [sys.argv[0], *args]
    parsed = parser.parse_args(remove_ros_args(argv)[1:])
    if not math.isfinite(parsed.speed):
        parser.error("--speed must be finite")
    if not math.isfinite(parsed.delay_sec) or parsed.delay_sec < 0:
        parser.error("--delay-sec must be finite and non-negative")
    if not math.isfinite(parsed.period_sec) or parsed.period_sec <= 0:
        parser.error("--period-sec must be finite and positive")
    if parsed.delay_sec > 0.0:
        time.sleep(parsed.delay_sec)

    rclpy.init(args=argv)
    node = RemotePyTestNode(speed=parsed.speed, period_sec=parsed.period_sec)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.publish_zero()
        except Exception:
            pass
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
