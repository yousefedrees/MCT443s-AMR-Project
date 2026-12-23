#!/usr/bin/env python3
"""50 Hz localhost ROS 2 telemetry CSV logger for final physical Raspberry Pi 4 runs.

Subscribes read-only to all sensor, EKF, raw odometry, lane perception, obstacle,
and control topics (NEVER publishes /cmd_vel). Works seamlessly in Zero-Wi-Fi-DDS
Race Mode directly on the Raspberry Pi 4.

Usage on Raspberry Pi 4 (in a second SSH terminal before or alongside real.launch.py):
    source /opt/ros/jazzy/setup.bash
    source ~/MCT443s-AMR-Project/ros2_ws/install/setup.bash
    python3 ~/MCT443s-AMR-Project/scripts/record_physical_run.py \
        --out ~/MCT443s-AMR-Project/docs/hardware_validation/final_runs/t1_fast_run1.csv
"""
from __future__ import annotations

import argparse
import csv
import math
import os
import signal
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Int8, String

from amr_interfaces.msg import LaneState, ObstacleState


def _quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class PhysicalRunRecorder(Node):
    def __init__(self, out_csv: str, rate_hz: float = 50.0) -> None:
        super().__init__('physical_run_recorder')
        self.out_csv = out_csv
        self.t0 = time.monotonic()
        self.state = 'INIT'
        self.active_lane = 1
        self.cmd_v = self.cmd_w = 0.0
        self.ekf_x = self.ekf_y = self.ekf_yaw = self.ekf_vx = self.ekf_wz = 0.0
        self.ekf_vx_cov = self.ekf_wz_cov = 0.0
        self.odom_x = self.odom_y = self.odom_yaw = self.odom_vx = self.odom_wz = 0.0
        self.imu_gz = self.imu_ax = self.imu_ay = self.imu_az = 0.0
        self.v_wheels = [0.0, 0.0, 0.0, 0.0]  # M1=RL, M2=RR, M3=FL, M4=FR [m/s]
        self.lane_ey = self.lane_epsi = self.lane_conf = 0.0
        self.obs_det = 0
        self.obs_dist = float('nan')
        self.obs_raw = float('nan')
        self.rows: list[list] = []

        qos_best = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=5)
        self.create_subscription(String, '/control/state', self._state_cb, qos_best)
        self.create_subscription(Int8, '/task/active_lane', self._lane_id_cb, qos_best)
        self.create_subscription(Twist, '/cmd_vel', self._cmd_cb, qos_best)
        self.create_subscription(Odometry, '/odometry/filtered', self._ekf_cb, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/wheel/odom_raw', self._odom_cb, qos_profile_sensor_data)
        self.create_subscription(Imu, '/imu/data_raw', self._imu_cb, qos_profile_sensor_data)
        self.create_subscription(JointState, '/joint_states', self._js_cb, qos_profile_sensor_data)
        self.create_subscription(LaneState, '/perception/lane_state', self._lane_cb, qos_best)
        self.create_subscription(ObstacleState, '/perception/obstacle_state', self._obs_cb, qos_best)

        self.create_timer(1.0 / max(10.0, rate_hz), self._sample)
        self.get_logger().info(f'Recording physical run telemetry -> {out_csv} (Ctrl+C to save & exit)')

    def _state_cb(self, m: String) -> None:
        self.state = m.data

    def _lane_id_cb(self, m: Int8) -> None:
        self.active_lane = int(m.data)

    def _cmd_cb(self, m: Twist) -> None:
        self.cmd_v = float(m.linear.x)
        self.cmd_w = float(m.angular.z)

    def _ekf_cb(self, m: Odometry) -> None:
        p, q, t = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist
        self.ekf_x, self.ekf_y = float(p.x), float(p.y)
        self.ekf_yaw = _quat_to_yaw(q.x, q.y, q.z, q.w)
        self.ekf_vx, self.ekf_wz = float(t.linear.x), float(t.angular.z)
        self.ekf_vx_cov = float(m.twist.covariance[0])
        self.ekf_wz_cov = float(m.twist.covariance[35])

    def _odom_cb(self, m: Odometry) -> None:
        p, q, t = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist
        self.odom_x, self.odom_y = float(p.x), float(p.y)
        self.odom_yaw = _quat_to_yaw(q.x, q.y, q.z, q.w)
        self.odom_vx, self.odom_wz = float(t.linear.x), float(t.angular.z)

    def _imu_cb(self, m: Imu) -> None:
        self.imu_gz = float(m.angular_velocity.z)
        self.imu_ax = float(m.linear_acceleration.x)
        self.imu_ay = float(m.linear_acceleration.y)
        self.imu_az = float(m.linear_acceleration.z)

    def _js_cb(self, m: JointState) -> None:
        if len(m.velocity) >= 4:
            r_nom = 0.042332
            self.v_wheels = [float(m.velocity[i]) * r_nom for i in range(4)]

    def _lane_cb(self, m: LaneState) -> None:
        self.lane_ey = float(m.e_y)
        self.lane_epsi = float(m.e_psi)
        self.lane_conf = float(m.confidence)

    def _obs_cb(self, m: ObstacleState) -> None:
        self.obs_det = 1 if m.detected else 0
        self.obs_dist = float(m.dist_m)
        self.obs_raw = float(m.raw_m)

    def _sample(self) -> None:
        t_rel = time.monotonic() - self.t0
        self.rows.append([
            round(t_rel, 4), self.state, self.active_lane,
            round(self.cmd_v, 4), round(self.cmd_w, 4),
            round(self.ekf_x, 5), round(self.ekf_y, 5), round(self.ekf_yaw, 5),
            round(self.ekf_vx, 4), round(self.ekf_wz, 4),
            round(self.ekf_vx_cov, 5), round(self.ekf_wz_cov, 5),
            round(self.odom_x, 5), round(self.odom_y, 5), round(self.odom_yaw, 5),
            round(self.odom_vx, 4), round(self.odom_wz, 4),
            round(self.imu_gz, 5), round(self.imu_ax, 4), round(self.imu_ay, 4), round(self.imu_az, 4),
            round(self.v_wheels[0], 4), round(self.v_wheels[1], 4),
            round(self.v_wheels[2], 4), round(self.v_wheels[3], 4),
            round(self.lane_ey, 5), round(self.lane_epsi, 5), round(self.lane_conf, 3),
            self.obs_det,
            round(self.obs_dist, 4) if math.isfinite(self.obs_dist) else 'nan',
            round(self.obs_raw, 4) if math.isfinite(self.obs_raw) else 'nan',
        ])

    def save(self) -> None:
        os.makedirs(os.path.dirname(os.path.abspath(self.out_csv)), exist_ok=True)
        header = [
            't_rel_s', 'fsm_state', 'active_lane', 'cmd_v', 'cmd_w',
            'ekf_x', 'ekf_y', 'ekf_yaw', 'ekf_vx', 'ekf_wz', 'ekf_vx_cov', 'ekf_wz_cov',
            'odom_x', 'odom_y', 'odom_yaw', 'odom_vx', 'odom_wz',
            'imu_gz', 'imu_ax', 'imu_ay', 'imu_az',
            'v_m1_rl', 'v_m2_rr', 'v_m3_fl', 'v_m4_fr',
            'lane_ey', 'lane_epsi', 'lane_conf', 'obs_det', 'obs_dist_m', 'obs_raw_m',
        ]
        with open(self.out_csv, 'w', newline='', encoding='utf-8') as f:
            w = csv.writer(f)
            w.writerow(header)
            w.writerows(self.rows)
        print(f'Saved {len(self.rows)} samples -> {self.out_csv}')


def main() -> None:
    parser = argparse.ArgumentParser(description='50 Hz physical run ROS 2 telemetry CSV recorder.')
    parser.add_argument('--out', required=True, help='Output CSV path')
    parser.add_argument('--rate', type=float, default=50.0, help='Sampling rate [Hz]')
    args = parser.parse_args()

    rclpy.init()
    node = PhysicalRunRecorder(args.out, args.rate)
    stop = False

    def _sig(_s, _f):
        nonlocal stop
        stop = True

    signal.signal(signal.SIGINT, _sig)
    signal.signal(signal.SIGTERM, _sig)

    try:
        while rclpy.ok() and not stop:
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        node.save()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
