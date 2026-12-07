import rclpy
from rclpy.node import Node
import communication.msg as bxiMsg


class BmsSubscriber(Node):
    def __init__(self):
        super().__init__('bxi_example_bms')
        self.subscription = self.create_subscription(
            bxiMsg.BatteryStates,
            'battery_states',
            self.listener_callback,
            10,
        )

    def listener_callback(self, msg):
        self.get_logger().info(
            f"voltage={msg.voltage} current={msg.current} "
            f"soc={msg.soc}% temp={msg.battery_temperature}"
        )


def main(args=None):
    rclpy.init(args=args)
    bms_subscriber = BmsSubscriber()
    try:
        rclpy.spin(bms_subscriber)
    except KeyboardInterrupt:
        pass
    finally:
        bms_subscriber.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()