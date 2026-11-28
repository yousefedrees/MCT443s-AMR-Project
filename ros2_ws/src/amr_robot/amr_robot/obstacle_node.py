"""Placeholder ROS 2 obstacle detection & filtering node (Subteam B: M2)."""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Range

from amr_interfaces.msg import ObstacleState


class ObstacleNode(Node):
    """Filters raw /tof/range (VL53L1X) and publishes /perception/obstacle_state."""

    def __init__(self) -> None:
        super().__init__('obstacle_node')
        self.create_subscription(Range, '/tof/range', self._range_cb, 10)
        self.obstacle_pub = self.create_publisher(
            ObstacleState, '/perception/obstacle_state', 10
        )
        self.get_logger().info('obstacle_node placeholder started (waiting for implementation).')

    def _range_cb(self, msg: Range) -> None:
        # TODO(M2): Implement median filtering, spike rejection, and hysteresis thresholds.
        out = ObstacleState()
        out.header = msg.header
        out.detected = False
        out.dist_m = float(msg.range)
        out.raw_m = float(msg.range)
        self.obstacle_pub.publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ObstacleNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
