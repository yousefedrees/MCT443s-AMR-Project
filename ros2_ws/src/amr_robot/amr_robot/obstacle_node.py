"""ROS 2 ToF obstacle detection (Subteam B: M2)."""
from collections import deque
from math import isfinite, isinf
from statistics import median

import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Range
from amr_interfaces.msg import ObstacleState


class ObstacleFilter:
    """Three-sample median, isolated-spike rejection and hysteresis."""

    def __init__(self, enter=0.60, exit=0.80, spike=0.25, confirm_count=2, confirm_tol=0.12):
        if not 0 < enter < exit or not spike > 0 or int(confirm_count) < 2:
            raise ValueError('Require 0 < enter < exit, spike > 0, and confirm_count >= 2')
        self.enter, self.exit, self.spike = enter, exit, spike
        self.confirm_count = int(confirm_count)
        self.confirm_tol = min(float(spike), max(0.02, float(confirm_tol)))
        self.reset()

    def reset(self):
        self.samples = deque(maxlen=3)
        self.pending = []
        self.detected = False

    def update(self, raw):
        if (
            len(self.samples) >= 2
            and abs(raw - median(self.samples)) > self.spike
            and abs(raw - self.samples[-1]) > self.spike
        ):
            # Reject isolated / 50Hz-duplicated 33ms downward ToF glitches (require confirm_count),
            # while allowing faster upward recovery (2 samples) when turning clear of an obstacle edge.
            needed = 2 if raw > median(self.samples) else self.confirm_count
            if not self.pending or abs(raw - self.pending[0]) > self.confirm_tol:
                self.pending = [raw]
            else:
                self.pending.append(raw)
                if len(self.pending) >= needed:
                    self.samples.clear()
                    self.samples.extend(self.pending[-3:])
                    self.pending.clear()
        else:
            self.pending.clear()
            self.samples.append(raw)
        dist = float(median(self.samples))
        if dist <= self.enter:
            self.detected = True
        elif dist >= self.exit:
            self.detected = False
        return dist, self.detected


class ObstacleNode(Node):
    def __init__(self):
        super().__init__('obstacle_node')
        self.declare_parameter('detect_distance_m', 0.60)
        self.declare_parameter('clear_distance_m', 0.80)
        self.declare_parameter('spike_threshold_m', 0.25)
        self.declare_parameter('confirm_samples', 7)
        self.declare_parameter('confirm_tol_m', 0.18)
        self.declare_parameter('publish_rate_hz', 25.0)
        self.declare_parameter('sensor_timeout_s', 0.25)
        p = lambda name: self.get_parameter(name).value
        self.filter = ObstacleFilter(p('detect_distance_m'), p('clear_distance_m'),
                                     p('spike_threshold_m'), p('confirm_samples'),
                                     p('confirm_tol_m'))
        self.timeout = p('sensor_timeout_s')
        rate = p('publish_rate_hz')
        if not (isfinite(rate) and rate > 0 and isfinite(self.timeout) and self.timeout > 0):
            raise ValueError('Publish rate and timeout must be positive and finite')
        self.latest = None
        self.last_valid_ns = None
        self.create_subscription(Range, '/tof/range', self._range_cb,
                                 qos_profile_sensor_data)
        self.obstacle_pub = self.create_publisher(
            ObstacleState, '/perception/obstacle_state', 10)
        self.create_timer(1.0 / rate, self._publish)
        self.get_logger().info('Obstacle detection ready; waiting for /tof/range')

    def _range_cb(self, msg):
        raw = float(msg.range)
        # Validate sensor range metadata first.
        if not (isfinite(msg.min_range) and isfinite(msg.max_range)
                and 0 <= msg.min_range < msg.max_range):
            return
        # REP-117:
        #   +inf denotes clear path beyond max_range (sensor healthy, no obstacle).
        #   -inf denotes object CLOSER than min_range (imminent collision -> clamp to min_range!).
        if isinf(raw) and raw > 0:
            raw = float(msg.max_range)
        elif isinf(raw) and raw < 0:
            raw = float(msg.min_range)
        elif not (isfinite(raw) and msg.min_range <= raw <= msg.max_range and raw > 0):
            return
        now = self.get_clock().now().nanoseconds
        if self.last_valid_ns is not None and (now - self.last_valid_ns) / 1e9 > self.timeout:
            self.filter.reset()
        self.last_valid_ns = now
        dist, detected = self.filter.update(raw)
        out = ObstacleState()
        out.header = msg.header
        out.raw_m = raw
        out.dist_m = dist
        out.detected = detected
        self.latest = out

    def _publish(self):
        if self.last_valid_ns is None:
            return
        now = self.get_clock().now().nanoseconds
        if (now - self.last_valid_ns) / 1e9 > self.timeout:
            self.latest = None
            self.last_valid_ns = None
            self.filter.reset()
            self.get_logger().warning('ToF data stale; obstacle output paused')
            return
        if self.latest is not None:
            self.obstacle_pub.publish(self.latest)
            self.latest = None


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, RCLError):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
