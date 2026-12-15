import rclpy
from rclpy.node import Node
import communication.msg as bxiMsg


class BmsSubscriber(Node):
    _LOW_SOC_THRESHOLD = 15.0
    _HIGH_TEMP_THRESHOLD = 60.0

    def __init__(self):
        super().__init__('bxi_example_bms')
        self._last_logged_soc = None
        self._active_faults: tuple[str, ...] = ()
        self.subscription = self.create_subscription(
            bxiMsg.BatteryStates,
            'battery_states',
            self.listener_callback,
            10,
        )

    def listener_callback(self, msg):
        soc = float(msg.soc)
        temp = float(msg.battery_temperature)
        voltage = float(msg.voltage)
        current = float(msg.current)

        faults = []
        if soc <= self._LOW_SOC_THRESHOLD:
            faults.append("low_soc")
        if temp >= self._HIGH_TEMP_THRESHOLD:
            faults.append("high_temp")
        if voltage <= 0.0:
            faults.append("invalid_voltage")

        fault_tuple = tuple(faults)
        if fault_tuple:
            if fault_tuple != self._active_faults:
                self.get_logger().warning(
                    f"[HW] 电池状态异常 faults={','.join(fault_tuple)} "
                    f"soc={soc:.1f}% voltage={voltage:.2f}V current={current:.2f}A temp={temp:.1f}C"
                )
            else:
                self.get_logger().debug(
                    f"[HW] 电池持续异常 faults={','.join(fault_tuple)} "
                    f"soc={soc:.1f}% voltage={voltage:.2f}V current={current:.2f}A temp={temp:.1f}C"
                )
            self._active_faults = fault_tuple
            self._last_logged_soc = soc
            return

        if self._active_faults:
            self._active_faults = ()
            self._last_logged_soc = soc
            self.get_logger().info(
                f"[HW] 电池状态已恢复正常 soc={soc:.1f}% "
                f"voltage={voltage:.2f}V current={current:.2f}A temp={temp:.1f}C"
            )
            return

        if self._last_logged_soc is None or abs(soc - self._last_logged_soc) >= 1.0:
            self._last_logged_soc = soc
            self.get_logger().info(
                f"[HW] 电池电量更新 soc={soc:.1f}% "
                f"voltage={voltage:.2f}V current={current:.2f}A temp={temp:.1f}C"
            )
        else:
            self.get_logger().debug(
                f"[HW] 电池状态快照 soc={soc:.1f}% "
                f"voltage={voltage:.2f}V current={current:.2f}A temp={temp:.1f}C"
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