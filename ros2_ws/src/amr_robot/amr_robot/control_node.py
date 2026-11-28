"""Placeholder ROS 2 motion control & Task 1/2 FSM node (Subteam C: M3 + M6)."""

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Int8

from amr_interfaces.msg import LaneState, ObstacleState


class ControlNode(Node):
    """Runs Stanley/PID lateral+heading control and sensor-triggered Task 1/2 FSM."""

    def __init__(self) -> None:
        super().__init__('control_node')
        self.declare_parameter('mode', 'safe')

        self.create_subscription(LaneState, '/perception/lane_state', self._lane_cb, 10)
        self.create_subscription(
            ObstacleState, '/perception/obstacle_state', self._obstacle_cb, 10
        )
        self.create_subscription(Odometry, '/odometry/filtered', self._odom_cb, 10)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.active_lane_pub = self.create_publisher(Int8, '/task/active_lane', 10)

        self.create_timer(0.05, self._control_loop)  # 20 Hz placeholder timer
        self.get_logger().info('control_node placeholder started (waiting for implementation).')

    def _lane_cb(self, msg: LaneState) -> None:
        _ = msg

    def _obstacle_cb(self, msg: ObstacleState) -> None:
        _ = msg

    def _odom_cb(self, msg: Odometry) -> None:
        _ = msg

    def _control_loop(self) -> None:
        # TODO(M3): Implement sensor-triggered Task 1 & 2 FSM + Stanley/PID controller.
        lane_msg = Int8()
        lane_msg.data = 1  # Default right lane (+1)
        self.active_lane_pub.publish(lane_msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
