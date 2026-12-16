"""Local Environment Representation & Trajectory Visualization Node (Sections 5.3 & 5.6).

Publishes lightweight RViz2 visualization artifacts representing the AMR's live
perceived environment and localization comparison:
  - /viz/ekf_path            (nav_msgs/msg/Path)              EKF filtered trajectory in odom
  - /viz/raw_odom_path       (nav_msgs/msg/Path)              Raw wheel odometry trajectory in odom
  - /viz/environment_markers (visualization_msgs/msg/MarkerArray)
      * Detected active lane boundaries & centerline in base_footprint
      * Detected 3D obstacle bounding box (when ToF obstacle is active)
      * Floating live telemetry HUD (FSM state, active lane, speed, e_y, ToF range)
"""

import math
from typing import Optional

from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Odometry, Path
import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import ColorRGBA, Int8, String
from visualization_msgs.msg import Marker, MarkerArray

from amr_interfaces.msg import LaneState, ObstacleState


class EnvVizNode(Node):
    """Publishes RViz2 local environment markers and EKF vs. raw odometry paths."""

    def __init__(self) -> None:
        super().__init__('env_viz_node')

        self.declare_parameter('lane_width_m', 0.40)
        self.declare_parameter('bev_x_min_m', 0.27)
        self.declare_parameter('bev_x_max_m', 1.47)
        self.declare_parameter('tof_x_m', 0.182)
        self.declare_parameter('tof_z_m', 0.175)
        self.declare_parameter('path_min_step_m', 0.03)
        self.declare_parameter('max_path_poses', 1500)
        self.declare_parameter('publish_rate_hz', 10.0)
        self.declare_parameter('odom_topic', '/odometry/filtered')

        self.odom_topic = str(self.get_parameter('odom_topic').value)
        self.lane_width_m = float(self.get_parameter('lane_width_m').value)
        self.bev_x_min_m = float(self.get_parameter('bev_x_min_m').value)
        self.bev_x_max_m = float(self.get_parameter('bev_x_max_m').value)
        self.tof_x_m = float(self.get_parameter('tof_x_m').value)
        self.tof_z_m = float(self.get_parameter('tof_z_m').value)
        self.path_min_step_m = float(self.get_parameter('path_min_step_m').value)
        self.max_path_poses = int(self.get_parameter('max_path_poses').value)
        rate_hz = max(1.0, float(self.get_parameter('publish_rate_hz').value))

        self._lane: Optional[LaneState] = None
        self._obs: Optional[ObstacleState] = None
        self._active_lane: int = 1
        self._ctrl_state: str = 'WAIT_SENSORS'
        self._ekf_v: float = 0.0

        self._ekf_path = Path()
        self._ekf_path.header.frame_id = 'odom'
        self._last_ekf_xy: Optional[tuple[float, float]] = None

        self._raw_path = Path()
        self._raw_path.header.frame_id = 'odom'
        self._last_raw_xy: Optional[tuple[float, float]] = None

        self.create_subscription(Odometry, self.odom_topic, self._ekf_cb, 10)
        self.create_subscription(Odometry, '/wheel/odom_raw', self._raw_odom_cb, 10)
        self.create_subscription(LaneState, '/perception/lane_state', self._lane_cb, 10)
        self.create_subscription(ObstacleState, '/perception/obstacle_state', self._obs_cb, 10)
        self.create_subscription(Int8, '/task/active_lane', self._active_lane_cb, 10)
        self.create_subscription(String, '/control/state', self._state_cb, 10)

        self.ekf_path_pub = self.create_publisher(Path, '/viz/ekf_path', 10)
        self.raw_path_pub = self.create_publisher(Path, '/viz/raw_odom_path', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/viz/environment_markers', 10)

        self.create_timer(1.0 / rate_hz, self._publish_viz)
        self.get_logger().info('env_viz_node started (local environment representation & paths).')

    def _append_path(
        self,
        path: Path,
        last_xy: Optional[tuple[float, float]],
        msg: Odometry,
    ) -> Optional[tuple[float, float]]:
        px = float(msg.pose.pose.position.x)
        py = float(msg.pose.pose.position.y)
        if last_xy is not None and math.hypot(px - last_xy[0], py - last_xy[1]) < self.path_min_step_m:
            return last_xy
        ps = PoseStamped()
        ps.header = msg.header
        ps.header.frame_id = 'odom'
        ps.pose = msg.pose.pose
        path.poses.append(ps)
        if len(path.poses) > self.max_path_poses:
            path.poses.pop(0)
        return (px, py)

    def _ekf_cb(self, msg: Odometry) -> None:
        self._ekf_v = float(msg.twist.twist.linear.x)
        self._last_ekf_xy = self._append_path(self._ekf_path, self._last_ekf_xy, msg)

    def _raw_odom_cb(self, msg: Odometry) -> None:
        self._last_raw_xy = self._append_path(self._raw_path, self._last_raw_xy, msg)

    def _lane_cb(self, msg: LaneState) -> None:
        self._lane = msg

    def _obs_cb(self, msg: ObstacleState) -> None:
        self._obs = msg

    def _active_lane_cb(self, msg: Int8) -> None:
        self._active_lane = 1 if int(msg.data) >= 0 else -1

    def _state_cb(self, msg: String) -> None:
        self._ctrl_state = msg.data

    @staticmethod
    def _rgba(r: float, g: float, b: float, a: float) -> ColorRGBA:
        c = ColorRGBA()
        c.r, c.g, c.b, c.a = float(r), float(g), float(b), float(a)
        return c

    def _make_line_marker(
        self,
        marker_id: int,
        ns: str,
        stamp,
        p0: tuple[float, float, float],
        p1: tuple[float, float, float],
        width: float,
        color: ColorRGBA,
    ) -> Marker:
        m = Marker()
        m.header.frame_id = 'base_footprint'
        m.header.stamp = stamp
        m.ns = ns
        m.id = marker_id
        m.type = Marker.LINE_STRIP
        m.action = Marker.ADD
        m.scale.x = float(width)
        m.color = color
        pt0 = Point(x=float(p0[0]), y=float(p0[1]), z=float(p0[2]))
        pt1 = Point(x=float(p1[0]), y=float(p1[1]), z=float(p1[2]))
        m.points = [pt0, pt1]
        return m

    def _publish_viz(self) -> None:
        stamp = self.get_clock().now().to_msg()

        if self._ekf_path.poses:
            self._ekf_path.header.stamp = stamp
            self.ekf_path_pub.publish(self._ekf_path)
        if self._raw_path.poses:
            self._raw_path.header.stamp = stamp
            self.raw_path_pub.publish(self._raw_path)

        markers = MarkerArray()
        x0 = self.bev_x_min_m
        x1 = self.bev_x_max_m
        half_w = 0.5 * self.lane_width_m

        # 1. Perceived active lane corridor (centerline + left/right boundaries)
        if self._lane is not None and self._lane.confidence >= 0.30:
            ey = float(self._lane.e_y)
            epsi = float(self._lane.e_psi)
            slope = math.tan(max(-1.0, min(1.0, epsi)))
            y_c0 = ey + slope * x0
            y_c1 = ey + slope * x1

            # Centerline (yellow)
            markers.markers.append(
                self._make_line_marker(
                    0, 'lane_corridor', stamp,
                    (x0, y_c0, 0.01), (x1, y_c1, 0.01),
                    0.015, self._rgba(1.0, 0.9, 0.1, 0.95),
                )
            )
            # Right active boundary (bright green)
            markers.markers.append(
                self._make_line_marker(
                    1, 'lane_corridor', stamp,
                    (x0, y_c0 - half_w, 0.01), (x1, y_c1 - half_w, 0.01),
                    0.022, self._rgba(0.1, 0.95, 0.25, 0.95),
                )
            )
            # Left active boundary (bright green)
            markers.markers.append(
                self._make_line_marker(
                    2, 'lane_corridor', stamp,
                    (x0, y_c0 + half_w, 0.01), (x1, y_c1 + half_w, 0.01),
                    0.022, self._rgba(0.1, 0.95, 0.25, 0.95),
                )
            )
        else:
            for mid in (0, 1, 2):
                m = Marker()
                m.header.frame_id = 'base_footprint'
                m.header.stamp = stamp
                m.ns = 'lane_corridor'
                m.id = mid
                m.action = Marker.DELETE
                markers.markers.append(m)

        # 2. Perceived obstacle 3D bounding box (red cube when detected)
        obs_m = Marker()
        obs_m.header.frame_id = 'base_footprint'
        obs_m.header.stamp = stamp
        obs_m.ns = 'obstacle'
        obs_m.id = 10
        if self._obs is not None and self._obs.detected and math.isfinite(self._obs.dist_m):
            obs_m.type = Marker.CUBE
            obs_m.action = Marker.ADD
            obs_m.pose.position.x = self.tof_x_m + float(self._obs.dist_m) + 0.11
            obs_m.pose.position.y = 0.0
            obs_m.pose.position.z = 0.125
            obs_m.pose.orientation.w = 1.0
            obs_m.scale.x = 0.22
            obs_m.scale.y = 0.22
            obs_m.scale.z = 0.25
            obs_m.color = self._rgba(0.95, 0.15, 0.15, 0.80)
        else:
            obs_m.action = Marker.DELETE
        markers.markers.append(obs_m)

        # 3. Floating telemetry HUD above robot
        hud = Marker()
        hud.header.frame_id = 'base_footprint'
        hud.header.stamp = stamp
        hud.ns = 'hud'
        hud.id = 20
        hud.type = Marker.TEXT_VIEW_FACING
        hud.action = Marker.ADD
        hud.pose.position.x = 0.0
        hud.pose.position.y = 0.0
        hud.pose.position.z = 0.42
        hud.pose.orientation.w = 1.0
        hud.scale.z = 0.06
        hud.color = self._rgba(0.95, 0.98, 1.0, 1.0)
        lane_str = 'RIGHT (+1)' if self._active_lane >= 0 else 'LEFT (-1)'
        ey_str = f'{self._lane.e_y * 100.0:+.1f} cm' if self._lane is not None else 'n/a'
        obs_str = (
            f'{self._obs.dist_m:.2f} m (OBS!)'
            if (self._obs is not None and self._obs.detected)
            else (f'{self._obs.dist_m:.2f} m' if self._obs is not None else 'n/a')
        )
        hud.text = (
            f'{self._ctrl_state} | Lane: {lane_str}\n'
            f'v={self._ekf_v:.2f} m/s | e_y={ey_str} | ToF={obs_str}'
        )
        markers.markers.append(hud)

        self.marker_pub.publish(markers)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = EnvVizNode()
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
