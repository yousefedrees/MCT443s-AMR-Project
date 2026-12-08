#!/usr/bin/env python3
"""Automated runtime verification of imu_calib (do_calib_node + apply_calib_node) on ROS 2 Jazzy."""

import math
import os
import random
import subprocess
import threading
import time
import yaml

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu

G = 9.80665
# Synthetic sensor distortion: raw = A_dist * true + b_raw
# Note: true = inv(A_dist) * raw - inv(A_dist) * b_raw = SM * raw - bias
S_TRUE = [
    [1.05, 0.01, 0.00],
    [-0.01, 0.96, 0.005],
    [0.005, -0.01, 1.03],
]
B_RAW = [0.35, -0.25, 0.42]
GYRO_BIAS = [0.012, -0.008, 0.015]

ORIENTATIONS = [
    ('X+', [ G, 0.0, 0.0]),
    ('X-', [-G, 0.0, 0.0]),
    ('Y+', [0.0,  G, 0.0]),
    ('Y-', [0.0, -G, 0.0]),
    ('Z+', [0.0, 0.0,  G]),
    ('Z-', [0.0, 0.0, -G]),
]


def matvec(M, v):
    return [sum(M[i][j] * v[j] for j in range(3)) for i in range(3)]


class SyntheticImuPub(Node):
    def __init__(self):
        super().__init__('synthetic_imu_pub')
        self.pub = self.create_publisher(Imu, '/imu/data_raw', 10)
        self.sub = self.create_subscription(Imu, '/imu/data_calib', self._cb, 10)
        self.true_a = [0.0, 0.0, G]
        self.calib_msgs = []
        self.rng = random.Random(42)
        self.create_timer(0.02, self._tick)  # 50 Hz

    def _tick(self):
        raw_a = matvec(S_TRUE, self.true_a)
        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'imu_link'
        msg.linear_acceleration.x = raw_a[0] + B_RAW[0] + self.rng.gauss(0.0, 0.005)
        msg.linear_acceleration.y = raw_a[1] + B_RAW[1] + self.rng.gauss(0.0, 0.005)
        msg.linear_acceleration.z = raw_a[2] + B_RAW[2] + self.rng.gauss(0.0, 0.005)
        msg.angular_velocity.x = GYRO_BIAS[0] + self.rng.gauss(0.0, 0.0005)
        msg.angular_velocity.y = GYRO_BIAS[1] + self.rng.gauss(0.0, 0.0005)
        msg.angular_velocity.z = GYRO_BIAS[2] + self.rng.gauss(0.0, 0.0005)
        self.pub.publish(msg)

    def _cb(self, msg: Imu):
        self.calib_msgs.append(msg)


def main():
    rclpy.init()
    node = SyntheticImuPub()
    stop_flag = threading.Event()
    spin_thread = threading.Thread(target=lambda: [rclpy.spin_once(node, timeout_sec=0.02) for _ in iter(lambda: stop_flag.is_set(), True)], daemon=True)
    spin_thread.start()

    env = os.environ.copy()
    yaml_out = '/home/metro/sensor_calibration_ws/test_imu_calib.yaml'
    if os.path.exists(yaml_out):
        os.remove(yaml_out)

    # 1. Run do_calib_node
    print('=== Testing do_calib_node ===')
    proc = subprocess.Popen(
        [
            'ros2', 'run', 'imu_calib', 'do_calib_node',
            '--ros-args',
            '-r', '/imu:=/imu/data_raw',
            '-p', 'measurements:=50',
            '-p', f'output_file:={yaml_out}',
        ],
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        env=env,
    )
    time.sleep(0.8)
    for label, vec in ORIENTATIONS:
        node.true_a = vec
        time.sleep(0.15)
        proc.stdin.write('\n')
        proc.stdin.flush()
        time.sleep(1.35)  # 50 samples @ 50 Hz = 1.0 s + margin
    # Wait for exit
    try:
        out, err = proc.communicate(timeout=5.0)
    except subprocess.TimeoutExpired:
        proc.kill()
        out, err = proc.communicate()
    print('do_calib_node exit:', proc.returncode)
    print('do_calib_node stdout:', out.strip())
    if err.strip():
        print('do_calib_node stderr:', err.strip())

    assert os.path.exists(yaml_out), 'YAML calibration file was not created!'
    with open(yaml_out) as f:
        cal = yaml.safe_load(f)
    print('\n=== Generated YAML ===')
    print(yaml.dump(cal, sort_keys=False))

    # 2. Run apply_calib_node
    print('=== Testing apply_calib_node ===')
    node.true_a = [0.0, 0.0, G]
    node.calib_msgs.clear()
    proc2 = subprocess.Popen(
        [
            'ros2', 'run', 'imu_calib', 'apply_calib_node',
            '--ros-args',
            '-r', '/raw:=/imu/data_raw',
            '-r', '/corrected:=/imu/data_calib',
            '-p', f'calib_file:={yaml_out}',
            '-p', 'calibrate_gyros:=true',
            '-p', 'gyro_calib_samples:=50',
        ],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        env=env,
    )
    time.sleep(2.5)  # 1.0 s gyro calib + 1.5 s corrected publishing
    proc2.terminate()
    out2, err2 = proc2.communicate(timeout=5.0)
    print('apply_calib_node stderr:', err2.strip())
    print(f'Received {len(node.calib_msgs)} calibrated messages on /imu/data_calib')

    if node.calib_msgs:
        ax = sum(m.linear_acceleration.x for m in node.calib_msgs) / len(node.calib_msgs)
        ay = sum(m.linear_acceleration.y for m in node.calib_msgs) / len(node.calib_msgs)
        az = sum(m.linear_acceleration.z for m in node.calib_msgs) / len(node.calib_msgs)
        gx = sum(m.angular_velocity.x for m in node.calib_msgs) / len(node.calib_msgs)
        gy = sum(m.angular_velocity.y for m in node.calib_msgs) / len(node.calib_msgs)
        gz = sum(m.angular_velocity.z for m in node.calib_msgs) / len(node.calib_msgs)
        print(f'Mean /imu/data_calib accel (true=[0, 0, {G:.5f}]): [{ax:.5f}, {ay:.5f}, {az:.5f}]')
        print(f'  Accel residual error: [{ax:.5f}, {ay:.5f}, {az - G:.5f}] m/s^2')
        print(f'Mean /imu/data_calib gyro  (true=[0, 0, 0]):       [{gx:.6f}, {gy:.6f}, {gz:.6f}] rad/s')

        # Compare with exact SM * raw - bias
        SM = [cal['accel_scale'][i*3:(i+1)*3] for i in range(3)]
        b = cal['accel_bias']
        raw_z = [matvec(S_TRUE, [0.0, 0.0, G])[i] + B_RAW[i] for i in range(3)]
        exact = [matvec(SM, raw_z)[i] - b[i] for i in range(3)]
        buggy = matvec(SM, [raw_z[i] - b[i] for i in range(3)])
        print(f'Expected with exact (SM*raw - b):    [{exact[0]:.5f}, {exact[1]:.5f}, {exact[2]:.5f}] (err_z={exact[2]-G:.5f})')
        print(f'Expected with buggy SM*(raw - b):    [{buggy[0]:.5f}, {buggy[1]:.5f}, {buggy[2]:.5f}] (err_z={buggy[2]-G:.5f})')

    stop_flag.set()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
