import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
import communication.msg as bxiMsg


class RemotePyTestNode(Node):

    def __init__(self):
        super().__init__('remote_py_test')

        qos = QoSProfile(
            depth=1,
            durability=qos_profile_sensor_data.durability,
            reliability=qos_profile_sensor_data.reliability,
        )
        self.joy_pub = self.create_publisher(bxiMsg.MotionCommands, 'motion_commands', qos)

        self.dir = -1
        self.vel_forward = 0.2
        self.vel_back = -0.2

        # Send the first command after 10 ms, then alternate every two seconds.
        self.timer = self.create_timer(0.01, self.timer_callback)

    def timer_callback(self):
        if self.timer.timer_period_ns != 2_000_000_000:
            self.timer.timer_period_ns = 2_000_000_000
            self.timer.reset()

        msg = bxiMsg.MotionCommands()
        msg.vel_des.y = 0.0
        msg.yawdot_des = 0.0
        msg.vel_des.x = self.vel_forward if self.dir == 1 else self.vel_back
        self.dir *= -1
        self.joy_pub.publish(msg)
        self.get_logger().info(f"[RL] 发送测试速度指令 vel_des_x={msg.vel_des.x:.2f}")

    def publish_zero(self):
        if not self.context.ok():
            return
        msg = bxiMsg.MotionCommands()
        msg.vel_des.x = 0.0
        msg.vel_des.y = 0.0
        msg.yawdot_des = 0.0
        self.joy_pub.publish(msg)


def main(args=None):
    time.sleep(5)

    rclpy.init(args=args)
    node = RemotePyTestNode()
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
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
    
