"""Placeholder ROS 2 <-> ESP32 USB Serial bridge node (Subteam A + D: M1 + M7)."""

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu, Range


class Esp32BridgeNode(Node):
    """Bridges /cmd_vel <-> ESP32 230400-baud Serial CSV and publishes raw telemetry."""

    def __init__(self) -> None:
        super().__init__('esp32_bridge_node')
        self.declare_parameter('serial_port', '/dev/ttyUSB0')
        self.declare_parameter('baud_rate', 230400)

        self.create_subscription(Twist, '/cmd_vel', self._cmd_cb, 10)
        self.odom_pub = self.create_publisher(Odometry, '/wheel/odom_raw', 10)
        self.imu_pub = self.create_publisher(Imu, '/imu/data_raw', 10)
        self.tof_pub = self.create_publisher(Range, '/tof/range', 10)

        self.get_logger().info(
            'esp32_bridge_node placeholder started (waiting for serial implementation).'
        )

    def _cmd_cb(self, msg: Twist) -> None:
        # TODO(M1, M7): Serialize CMD,<v>,<w>,<estop>*<chk>\n over USB-UART @ 230400 baud.
        _ = msg


def main(args=None) -> None:
    rclpy.init(args=args)
    node = Esp32BridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
