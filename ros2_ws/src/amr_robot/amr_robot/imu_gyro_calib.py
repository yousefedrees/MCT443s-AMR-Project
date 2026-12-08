#!/usr/bin/env python3
"""
Minimal hardware IMU calibration helper filling the two gaps in ROS 2 `imu_calib`:
  1. Stationary gyroscope bias + empirical noise covariance (saved to YAML for EKF / boot).
  2. Gyroscope Z-axis (yaw) scale-factor check via known physical rotation (e.g., 360 deg).

Accelerometer 6-orientation affine calibration (`accel_scale`, `accel_bias`) is handled
by the external `imu_calib` package (`do_calib_node` / `apply_calib_node`). This tool
merges gyro parameters into the same `imu_calib.yaml` without disturbing `imu_calib` keys.
"""

import argparse
import datetime
import math
import statistics
import sys
import threading

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import Imu
import yaml


def _stamp_sec(msg: Imu) -> float:
    return float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9


class ImuCollector(Node):
    def __init__(self, topic: str):
        super().__init__('imu_gyro_calib')
        self.samples = []  # (t_hdr, gx, gy, gz, ax, ay, az)
        self.collecting = False
        self.lock = threading.Lock()
        self.create_subscription(Imu, topic, self._cb, qos_profile_sensor_data)

    def _cb(self, msg: Imu):
        with self.lock:
            if not self.collecting:
                return
            self.samples.append((
                _stamp_sec(msg),
                float(msg.angular_velocity.x),
                float(msg.angular_velocity.y),
                float(msg.angular_velocity.z),
                float(msg.linear_acceleration.x),
                float(msg.linear_acceleration.y),
                float(msg.linear_acceleration.z),
            ))


def _load_yaml(path: str) -> dict:
    try:
        with open(path, 'r') as f:
            data = yaml.safe_load(f)
            return data if isinstance(data, dict) else {}
    except FileNotFoundError:
        return {}


def _save_yaml(path: str, data: dict) -> None:
    with open(path, 'w') as f:
        yaml.safe_dump(data, f, sort_keys=False)


def run_stationary(node: ImuCollector, num_samples: int, yaml_path: str, dry_run: bool) -> dict:
    print(f'[stationary] Keep robot completely still. Collecting {num_samples} samples...')
    with node.lock:
        node.samples.clear()
        node.collecting = True

    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.05)
        with node.lock:
            n = len(node.samples)
        if n >= num_samples:
            break

    with node.lock:
        node.collecting = False
        data = list(node.samples[:num_samples])

    gxs = [s[1] for s in data]
    gys = [s[2] for s in data]
    gzs = [s[3] for s in data]
    axs = [s[4] for s in data]
    ays = [s[5] for s in data]
    azs = [s[6] for s in data]

    gyro_bias = [statistics.mean(gxs), statistics.mean(gys), statistics.mean(gzs)]
    gyro_var = [statistics.variance(gxs), statistics.variance(gys), statistics.variance(gzs)]
    accel_var = [statistics.variance(axs), statistics.variance(ays), statistics.variance(azs)]

    dts = [data[i + 1][0] - data[i][0] for i in range(len(data) - 1) if data[i + 1][0] > data[i][0]]
    rate_hz = (1.0 / statistics.mean(dts)) if dts else 0.0

    # Motion guard: warn if robot moved during stationary capture
    max_g_std = max(math.sqrt(v) for v in gyro_var)
    if max_g_std > 0.05:
        print(f'WARNING: High gyro std ({max_g_std:.4f} rad/s) — robot may have moved!', file=sys.stderr)

    result = {
        'samples': len(data),
        'measured_rate_hz': round(rate_hz, 3),
        'gyro_bias': [round(x, 8) for x in gyro_bias],
        'gyro_std_rad_s': [round(math.sqrt(v), 8) for v in gyro_var],
        'angular_velocity_covariance_diag': [round(v, 10) for v in gyro_var],
        'accel_std_m_s2': [round(math.sqrt(v), 8) for v in accel_var],
        'linear_acceleration_covariance_diag': [round(v, 10) for v in accel_var],
    }

    if not dry_run and yaml_path:
        doc = _load_yaml(yaml_path)
        doc['status'] = 'CALIBRATED_GYRO_STATIONARY'
        doc['calibrated_at_utc'] = datetime.datetime.now(datetime.timezone.utc).isoformat()
        doc['gyro_bias'] = result['gyro_bias']
        doc['angular_velocity_covariance_diag'] = result['angular_velocity_covariance_diag']
        doc['linear_acceleration_covariance_diag'] = result['linear_acceleration_covariance_diag']
        _save_yaml(yaml_path, doc)
        print(f'[stationary] Saved gyro bias & noise covariances to {yaml_path}')

    print(yaml.safe_dump(result, sort_keys=False))
    return result


def run_z_scale(node: ImuCollector, target_deg: float, gyro_bias_z: float, yaml_path: str, dry_run: bool) -> dict:
    target_rad = math.radians(target_deg)
    print(f'[z-scale] Align robot at reference mark (target rotation = {target_deg:+.2f} deg = {target_rad:+.5f} rad).')
    input('Press Enter to START recording, rotate robot smoothly, then press Enter to STOP...')

    with node.lock:
        node.samples.clear()
        node.collecting = True

    stop_evt = threading.Event()
    def _wait_enter():
        input()
        stop_evt.set()
    t = threading.Thread(target=_wait_enter, daemon=True)
    t.start()

    while rclpy.ok() and not stop_evt.is_set():
        rclpy.spin_once(node, timeout_sec=0.02)

    with node.lock:
        node.collecting = False
        data = list(node.samples)

    if len(data) < 5:
        raise RuntimeError('Too few IMU samples collected during rotation.')

    # Trapezoidal integration of bias-corrected gz over header timestamps
    integrated = 0.0
    for i in range(len(data) - 1):
        dt = data[i + 1][0] - data[i][0]
        if dt <= 0.0:
            continue
        w0 = data[i][3] - gyro_bias_z
        w1 = data[i + 1][3] - gyro_bias_z
        integrated += 0.5 * (w0 + w1) * dt

    if abs(integrated) < 1e-3:
        raise RuntimeError('Integrated yaw near zero; rotation was not detected.')

    scale_factor = target_rad / integrated
    pct_err = ((integrated - target_rad) / target_rad) * 100.0
    result = {
        'samples': len(data),
        'target_rad': round(target_rad, 6),
        'integrated_gz_rad': round(integrated, 6),
        'gyro_bias_z_used': round(gyro_bias_z, 8),
        'gyro_z_scale': round(scale_factor, 6),
        'raw_scale_error_pct': round(pct_err, 4),
    }

    if not dry_run and yaml_path:
        doc = _load_yaml(yaml_path)
        doc['gyro_z_scale'] = result['gyro_z_scale']
        _save_yaml(yaml_path, doc)
        print(f'[z-scale] Saved gyro_z_scale={result["gyro_z_scale"]} to {yaml_path}')

    print(yaml.safe_dump(result, sort_keys=False))
    return result


def main(args=None):
    parser = argparse.ArgumentParser(description='Stationary gyro bias/noise & Z-scale IMU calibration helper.')
    parser.add_argument('--mode', choices=['stationary', 'z-scale'], required=True)
    parser.add_argument('--topic', default='/imu/data_raw')
    parser.add_argument('--samples', type=int, default=500, help='Sample count for stationary mode (500 @ 50 Hz = 10 s).')
    parser.add_argument('--target-deg', type=float, default=360.0, help='Known physical rotation angle [deg] for z-scale mode (+CCW / -CW).')
    parser.add_argument('--gyro-bias-z', type=float, default=None, help='Override gyro Z bias [rad/s] for z-scale mode (defaults to YAML value or 0.0).')
    parser.add_argument('--yaml', default='', help='Path to imu_calib.yaml to read/update.')
    parser.add_argument('--dry-run', action='store_true', help='Print results without writing YAML.')

    cli_argv = remove_ros_args(args=sys.argv if args is None else args)[1:]
    parsed = parser.parse_args(cli_argv)

    rclpy.init(args=args)
    node = ImuCollector(parsed.topic)
    try:
        if parsed.mode == 'stationary':
            run_stationary(node, parsed.samples, parsed.yaml, parsed.dry_run)
        else:
            bias_z = parsed.gyro_bias_z
            if bias_z is None:
                doc = _load_yaml(parsed.yaml) if parsed.yaml else {}
                gb = doc.get('gyro_bias')
                bias_z = float(gb[2]) if isinstance(gb, list) and len(gb) == 3 and gb[2] is not None else 0.0
            run_z_scale(node, parsed.target_deg, bias_z, parsed.yaml, parsed.dry_run)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
