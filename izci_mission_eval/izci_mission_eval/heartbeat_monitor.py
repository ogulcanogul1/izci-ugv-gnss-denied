import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String


class HeartbeatMonitor(Node):
    """Subscribes to /izci/heartbeat and logs measured message frequency."""

    def __init__(self) -> None:
        super().__init__('heartbeat_monitor')
        self._last_stamp_ns: int | None = None
        self._subscription = self.create_subscription(
            String,
            '/izci/heartbeat',
            self._on_heartbeat,
            10,
        )
        self.get_logger().info('Listening for IZCI heartbeat on /izci/heartbeat...')

    def _on_heartbeat(self, msg: String) -> None:
        now_ns = self.get_clock().now().nanoseconds
        if self._last_stamp_ns is None:
            self.get_logger().info(f'Received: "{msg.data}"')
        else:
            dt_sec = (now_ns - self._last_stamp_ns) * 1e-9
            hz = 1.0 / dt_sec if dt_sec > 0.0 else 0.0
            self.get_logger().info(f'Received: "{msg.data}" ({hz:.2f} Hz)')
        self._last_stamp_ns = now_ns


def main(args=None) -> None:
    rclpy.init(args=args)
    node = HeartbeatMonitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
