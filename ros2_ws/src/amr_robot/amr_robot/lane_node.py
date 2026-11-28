"""Placeholder ROS 2 lane detection wrapper node (Subteam B: M2 + M5)."""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Int8

from amr_interfaces.msg import LaneState
from amr_robot.lane_vision_core import detect_lane


class LaneNode(Node):
    """Wraps lane_vision_core.detect_lane and publishes /perception/lane_state."""

    def __init__(self) -> None:
        super().__init__('lane_node')
        self.active_lane = 1  # +1 = Right lane, -1 = Left lane

        self.create_subscription(Image, '/camera/image_raw', self._image_cb, 10)
        self.create_subscription(Int8, '/task/active_lane', self._lane_cb, 10)
        self.lane_pub = self.create_publisher(LaneState, '/perception/lane_state', 10)
        self.debug_pub = self.create_publisher(Image, '/perception/debug_image', 10)

        self.get_logger().info('lane_node placeholder started (waiting for implementation).')

    def _lane_cb(self, msg: Int8) -> None:
        self.active_lane = int(msg.data)

    def _image_cb(self, msg: Image) -> None:
        # TODO(M2): Convert ROS Image <-> OpenCV via cv_bridge and call detect_lane().
        e_y, e_psi, confidence, _ = detect_lane(None, self.active_lane)
        out = LaneState()
        out.header = msg.header
        out.e_y = float(e_y)
        out.e_psi = float(e_psi)
        out.confidence = float(confidence)
        self.lane_pub.publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LaneNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
