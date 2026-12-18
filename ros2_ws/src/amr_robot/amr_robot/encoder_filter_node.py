#!/usr/bin/env python3
"""Wheel Encoder Filtering, Spike Rejection & 4WD Calibration Node.

Pipeline on real hardware (real.launch.py):
    ESP32 -> esp32_bridge_node -> /wheel/odom_unfiltered -> encoder_filter_node -> /wheel/odom_raw -> ekf_filter_node

Why this helps on physical 4WD skid-steer hardware (without adding laggy over-filtering):
  1. I2C glitch / ESP32 reboot spike rejection: rejects physically impossible velocity/acceleration
     jumps (e.g., corrupted SA8870C I2C register read or tick counter reset).
  2. 3-sample median + light EMA (alpha=0.65) + stationary deadband: removes 50 Hz quantization
     step noise (1 tick @ 1500 PPR = 0.0088 m/s) while keeping phase delay minimal (~15 ms) for EKF.
  3. 4WD skid-steer kinematic calibration: applies calibrated linear/angular scale factors from
     encoder_calib.yaml (effective_wheel_radius & effective_wheel_separation) and re-integrates
     clean RK2 odometry pose + slip-aware velocity covariance.
  4. Interactive calibration modes (--mode calibrate-straight, --mode calibrate-rotate) to measure
     real physical wheel radius and 4WD effective track width directly into encoder_calib.yaml.
"""

from __future__ import annotations

import argparse
from collections import deque
import datetime
import math
import os
import statistics
import sys
import threading
from typing import Optional

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import Imu
from tf2_ros import TransformBroadcaster
import yaml


def _wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def _yaw_to_quat(yaw: float) -> tuple[float, float, float, float]:
    half = 0.5 * yaw
    return (0.0, 0.0, math.sin(half), math.cos(half))


def build_odom_transform(odom_msg: Odometry) -> TransformStamped:
    """Build a dynamic odom -> base_footprint TF message matching an Odometry message."""
    tf_msg = TransformStamped()
    tf_msg.header.stamp = odom_msg.header.stamp
    tf_msg.header.frame_id = odom_msg.header.frame_id or 'odom'
    tf_msg.child_frame_id = odom_msg.child_frame_id or 'base_footprint'
    tf_msg.transform.translation.x = float(odom_msg.pose.pose.position.x)
    tf_msg.transform.translation.y = float(odom_msg.pose.pose.position.y)
    tf_msg.transform.translation.z = 0.0
    tf_msg.transform.rotation = odom_msg.pose.pose.orientation
    return tf_msg


class EncoderOdomFilter:
    """Pure-Python 4WD wheel odometry spike filter, calibrator, and RK2 integrator."""

    def __init__(
        self,
        linear_scale: float = 1.0,
        angular_scale: float = 1.0,
        max_linear_mps: float = 1.60,
        max_angular_radps: float = 5.00,
        max_linear_accel: float = 6.00,
        max_angular_accel: float = 15.00,
        ema_alpha: float = 0.65,
        zero_vel_deadband_mps: float = 0.006,
        zero_yaw_deadband_radps: float = 0.010,
        base_vx_cov: float = 1.5e-3,
        turn_slip_cov_gain: float = 2.0e-3,
    ) -> None:
        if not (0.5 <= linear_scale <= 1.5 and 0.5 <= angular_scale <= 1.8):
            raise ValueError('Calibration scale factors outside physical bounds.')
        if not (0.05 <= ema_alpha <= 1.0):
            raise ValueError('ema_alpha must be in [0.05, 1.0].')

        self.linear_scale = float(linear_scale)
        self.angular_scale = float(angular_scale)
        self.max_linear_mps = float(max_linear_mps)
        self.max_angular_radps = float(max_angular_radps)
        self.max_linear_accel = float(max_linear_accel)
        self.max_angular_accel = float(max_angular_accel)
        self.ema_alpha = float(ema_alpha)
        self.zero_vel_deadband_mps = float(zero_vel_deadband_mps)
        self.zero_yaw_deadband_radps = float(zero_yaw_deadband_radps)
        self.base_vx_cov = float(base_vx_cov)
        self.turn_slip_cov_gain = float(turn_slip_cov_gain)
        self.reset()

    def reset(self) -> None:
        self.vx_win: deque[float] = deque(maxlen=3)
        self.wz_win: deque[float] = deque(maxlen=3)
        self.vx_filt: float = 0.0
        self.wz_filt: float = 0.0
        self.x: float = 0.0
        self.y: float = 0.0
        self.yaw: float = 0.0
        self.rejected_spikes: int = 0
        self._initialized: bool = False
        self._pending_step: Optional[tuple[float, float]] = None
        self._zero_streak: int = 0

    def update(self, raw_vx: float, raw_wz: float, dt_s: float) -> tuple[float, float, float, float, float, float, bool]:
        """Filter raw wheel twist and integrate RK2 pose.

        Rejects isolated single-sample I2C glitch spikes while recovering cleanly
        within 2 consecutive samples after genuine hard braking / E-stop steps.

        Returns:
            (x, y, yaw, vx_filt, wz_filt, vx_cov, spike_rejected)
        """
        if not (math.isfinite(raw_vx) and math.isfinite(raw_wz)):
            self.rejected_spikes += 1
            self._pending_step = None
            return self.x, self.y, self.yaw, self.vx_filt, self.wz_filt, self.base_vx_cov * 4.0, True

        vx_scaled = raw_vx * self.linear_scale
        wz_scaled = raw_wz * self.angular_scale

        # 1. Hard physical magnitude & confirmed-step acceleration glitch guard
        hard_oob = abs(vx_scaled) > self.max_linear_mps or abs(wz_scaled) > self.max_angular_radps
        spike = False
        confirmed_step = False
        if hard_oob:
            spike = True
            self._pending_step = None
        elif self._initialized and dt_s > 1e-4:
            max_dv = max(0.25, self.max_linear_accel * dt_s)
            max_dw = max(0.80, self.max_angular_accel * dt_s)
            if abs(vx_scaled - self.vx_filt) > max_dv or abs(wz_scaled - self.wz_filt) > max_dw:
                # Reject isolated 1-sample glitch, but accept 2 consecutive agreeing samples
                # as a genuine step change (e.g., hard braking, E-stop, or sudden stop).
                if (
                    self._pending_step is not None
                    and abs(vx_scaled - self._pending_step[0]) <= max_dv
                    and abs(wz_scaled - self._pending_step[1]) <= max_dw
                ):
                    confirmed_step = True
                    self._pending_step = None
                else:
                    self._pending_step = (vx_scaled, wz_scaled)
                    spike = True
            else:
                self._pending_step = None

        if spike:
            self.rejected_spikes += 1
            # Hold previous filtered velocity for pose integration over 1 glitch sample (zero jump)
            vx_use = self.vx_filt
            wz_use = self.wz_filt
        else:
            if confirmed_step:
                self.vx_win.clear()
                self.wz_win.clear()
                self.vx_win.append(vx_scaled)
                self.wz_win.append(wz_scaled)
                self.vx_filt = vx_scaled
                self.wz_filt = wz_scaled
                self._zero_streak = 0
            else:
                self.vx_win.append(vx_scaled)
                self.wz_win.append(wz_scaled)
                vx_med = float(statistics.median(self.vx_win))
                wz_med = float(statistics.median(self.wz_win))

                if not self._initialized:
                    self.vx_filt = vx_med
                    self.wz_filt = wz_med
                    self._initialized = True
                elif (
                    abs(vx_scaled) < self.zero_vel_deadband_mps
                    and abs(wz_scaled) < self.zero_yaw_deadband_radps
                ):
                    self._zero_streak += 1
                    if self._zero_streak >= 2:
                        self.vx_filt = 0.0
                        self.wz_filt = 0.0
                    else:
                        a = self.ema_alpha
                        self.vx_filt = a * vx_med + (1.0 - a) * self.vx_filt
                        self.wz_filt = a * wz_med + (1.0 - a) * self.wz_filt
                else:
                    self._zero_streak = 0
                    a = self.ema_alpha
                    self.vx_filt = a * vx_med + (1.0 - a) * self.vx_filt
                    self.wz_filt = a * wz_med + (1.0 - a) * self.wz_filt

            if abs(self.vx_filt) < self.zero_vel_deadband_mps:
                self.vx_filt = 0.0
            if abs(self.wz_filt) < self.zero_yaw_deadband_radps:
                self.wz_filt = 0.0

            vx_use = self.vx_filt
            wz_use = self.wz_filt

        # 2. Midpoint RK2 planar integration (matches esp32_bridge_node)
        if 0.0 < dt_s < 0.5:
            ds = vx_use * dt_s
            dtheta = wz_use * dt_s
            mid_yaw = self.yaw + 0.5 * dtheta
            self.x += ds * math.cos(mid_yaw)
            self.y += ds * math.sin(mid_yaw)
            self.yaw = _wrap_angle(self.yaw + dtheta)

        # 3. Slip-aware longitudinal velocity variance (4WD skid scrub rises with |wz|)
        vx_cov = self.base_vx_cov + self.turn_slip_cov_gain * (wz_use * wz_use)
        if spike:
            vx_cov *= 3.0
        return self.x, self.y, self.yaw, vx_use, wz_use, vx_cov, spike


def _load_encoder_scales(yaml_path: str) -> tuple[float, float, dict]:
    """Derive linear & angular correction ratios from encoder_calib.yaml."""
    if not yaml_path or not os.path.isfile(yaml_path):
        return 1.0, 1.0, {}
    with open(yaml_path, 'r', encoding='utf-8') as f:
        doc = yaml.safe_load(f) or {}
    ec = doc.get('encoder_calibration', {})
    if not isinstance(ec, dict):
        return 1.0, 1.0, doc

    nom_r = float(ec.get('nominal_wheel_radius_m') or 0.0420)
    nom_b = float(ec.get('nominal_wheel_separation_m') or 0.2570)
    eff_rl = ec.get('effective_wheel_radius_left_m')
    eff_rr = ec.get('effective_wheel_radius_right_m')
    eff_b = ec.get('effective_wheel_separation_m')

    # Note: esp32_bridge_node already applies effective_wheel_radius/separation if calibrated;
    # optional residual trim ratios can be stored under filter_linear_scale / filter_angular_scale.
    lin_scale = float(ec.get('filter_linear_scale') or 1.0)
    ang_scale = float(ec.get('filter_angular_scale') or 1.0)

    # If bridge is running on nominal params and YAML has calibrated values, allow explicit opt-in via apply_geom_ratios
    if ec.get('apply_geom_ratios_in_filter', False):
        if eff_rl and eff_rr:
            lin_scale *= (0.5 * (float(eff_rl) + float(eff_rr))) / nom_r
        if eff_b:
            ang_scale *= nom_b / float(eff_b)
    return lin_scale, ang_scale, doc


class EncoderFilterNode(Node):
    """Runtime ROS 2 node filtering /wheel/odom_unfiltered -> /wheel/odom_raw."""

    def __init__(
        self,
        input_topic: str,
        output_topic: str,
        yaml_path: str,
        publish_tf_cli: bool = False,
    ) -> None:
        super().__init__('encoder_filter_node')
        if input_topic == output_topic:
            raise ValueError('input_topic and output_topic must be distinct.')

        self.declare_parameter('ema_alpha', 0.65)
        self.declare_parameter('max_linear_mps', 1.60)
        self.declare_parameter('max_angular_radps', 5.00)
        self.declare_parameter('max_linear_accel', 6.00)
        self.declare_parameter('max_angular_accel', 15.00)
        self.declare_parameter('zero_vel_deadband_mps', 0.006)
        self.declare_parameter('zero_yaw_deadband_radps', 0.010)
        self.declare_parameter('publish_tf', False)

        self.publish_tf: bool = bool(publish_tf_cli or self.get_parameter('publish_tf').value)
        self._tf_broadcaster: Optional[TransformBroadcaster] = (
            TransformBroadcaster(self) if self.publish_tf else None
        )

        lin_scale, ang_scale, _ = _load_encoder_scales(yaml_path)
        self.filter = EncoderOdomFilter(
            linear_scale=lin_scale,
            angular_scale=ang_scale,
            max_linear_mps=float(self.get_parameter('max_linear_mps').value),
            max_angular_radps=float(self.get_parameter('max_angular_radps').value),
            max_linear_accel=float(self.get_parameter('max_linear_accel').value),
            max_angular_accel=float(self.get_parameter('max_angular_accel').value),
            ema_alpha=float(self.get_parameter('ema_alpha').value),
            zero_vel_deadband_mps=float(self.get_parameter('zero_vel_deadband_mps').value),
            zero_yaw_deadband_radps=float(self.get_parameter('zero_yaw_deadband_radps').value),
        )
        self._last_stamp_s: Optional[float] = None
        self._last_spike_warn_s: float = 0.0

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self.pub = self.create_publisher(Odometry, output_topic, qos)
        self.create_subscription(Odometry, input_topic, self._odom_cb, qos)
        self.get_logger().info(
            f'encoder_filter_node active: {input_topic} -> {output_topic} '
            f'(lin_scale={lin_scale:.4f}, ang_scale={ang_scale:.4f}, '
            f'ema={self.filter.ema_alpha:.2f}, publish_tf={self.publish_tf})'
        )

    def _odom_cb(self, msg: Odometry) -> None:
        stamp_s = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        zero_stamp = stamp_s <= 0.0
        if zero_stamp:
            now_msg = self.get_clock().now().to_msg()
            stamp_s = float(now_msg.sec) + float(now_msg.nanosec) * 1e-9

        dt_s = 0.02 if self._last_stamp_s is None else (stamp_s - self._last_stamp_s)
        if dt_s <= 0.0 or dt_s > 0.5:
            dt_s = 0.02
        self._last_stamp_s = stamp_s

        x, y, yaw, vx, wz, vx_cov, spike = self.filter.update(
            float(msg.twist.twist.linear.x),
            float(msg.twist.twist.angular.z),
            dt_s,
        )
        if spike and (stamp_s - self._last_spike_warn_s) > 2.0:
            self._last_spike_warn_s = stamp_s
            self.get_logger().warning(
                f'Rejected wheel encoder glitch spike (total rejected: {self.filter.rejected_spikes})'
            )

        out = Odometry()
        out.header = msg.header
        if zero_stamp:
            out.header.stamp = now_msg
        if not out.header.frame_id:
            out.header.frame_id = 'odom'
        out.child_frame_id = msg.child_frame_id or 'base_footprint'
        out.pose.pose.position.x = x
        out.pose.pose.position.y = y
        qx, qy, qz, qw = _yaw_to_quat(yaw)
        out.pose.pose.orientation.x = qx
        out.pose.pose.orientation.y = qy
        out.pose.pose.orientation.z = qz
        out.pose.pose.orientation.w = qw
        out.pose.covariance = list(msg.pose.covariance)

        out.twist.twist.linear.x = vx
        out.twist.twist.linear.y = 0.0
        out.twist.twist.angular.z = wz
        cov = list(msg.twist.covariance)
        cov[0] = float(vx_cov)
        cov[7] = 1.0e-4
        cov[35] = 5.0e-2
        out.twist.covariance = cov
        self.pub.publish(out)

        if self._tf_broadcaster is not None:
            self._tf_broadcaster.sendTransform(build_odom_transform(out))


class _CalibCollector(Node):
    def __init__(self, odom_topic: str, imu_topic: str) -> None:
        super().__init__('encoder_calib_collector')
        self.lock = threading.Lock()
        self.recording = False
        self.odom_samples: list[tuple[float, float, float]] = []
        self.imu_samples: list[tuple[float, float]] = []
        self.create_subscription(Odometry, odom_topic, self._odom_cb, 10)
        self.create_subscription(Imu, imu_topic, self._imu_cb, 10)

    def _odom_cb(self, msg: Odometry) -> None:
        with self.lock:
            if not self.recording:
                return
            t = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
            self.odom_samples.append((t, float(msg.twist.twist.linear.x), float(msg.twist.twist.angular.z)))

    def _imu_cb(self, msg: Imu) -> None:
        with self.lock:
            if not self.recording:
                return
            t = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
            self.imu_samples.append((t, float(msg.angular_velocity.z)))


def _capture_interactive(node: _CalibCollector, prompt: str) -> tuple[list, list]:
    print(prompt)
    input('Press Enter to START recording, perform maneuver, then press Enter to STOP...')
    with node.lock:
        node.odom_samples.clear()
        node.imu_samples.clear()
        node.recording = True
    stop_evt = threading.Event()
    threading.Thread(target=lambda: (input(), stop_evt.set()), daemon=True).start()
    while rclpy.ok() and not stop_evt.is_set():
        rclpy.spin_once(node, timeout_sec=0.02)
    with node.lock:
        node.recording = False
        return list(node.odom_samples), list(node.imu_samples)


def _run_calibrate_straight(node: _CalibCollector, true_dist_m: float, yaml_path: str, dry_run: bool) -> None:
    odom_pts, _ = _capture_interactive(
        node, f'[calibrate-straight] Push or drive robot straight by exactly {true_dist_m:.3f} m.'
    )
    if len(odom_pts) < 5:
        raise RuntimeError('Too few odometry samples recorded.')
    meas_dist = 0.0
    for i in range(len(odom_pts) - 1):
        dt = odom_pts[i + 1][0] - odom_pts[i][0]
        if 0.0 < dt < 0.5:
            meas_dist += 0.5 * (odom_pts[i][1] + odom_pts[i + 1][1]) * dt
    if abs(meas_dist) < 0.05:
        raise RuntimeError(f'Measured distance too small ({meas_dist:.4f} m).')

    scale = true_dist_m / meas_dist
    doc = {}
    if yaml_path and os.path.isfile(yaml_path):
        with open(yaml_path, 'r', encoding='utf-8') as f:
            doc = yaml.safe_load(f) or {}
    ec = doc.setdefault('encoder_calibration', {})
    nom_r = float(ec.get('nominal_wheel_radius_m') or 0.0420)
    prev_rl = ec.get('effective_wheel_radius_left_m')
    prev_rr = ec.get('effective_wheel_radius_right_m')
    active_r = 0.5 * (float(prev_rl) + float(prev_rr)) if (prev_rl and prev_rr) else nom_r
    eff_r = round(active_r * scale, 6)
    print(
        f'Measured={meas_dist:.4f} m vs True={true_dist_m:.4f} m (active_r={active_r:.6f} m) -> '
        f'scale={scale:.5f}, effective_wheel_radius={eff_r:.6f} m'
    )
    if not dry_run and yaml_path:
        ec['effective_wheel_radius_left_m'] = eff_r
        ec['effective_wheel_radius_right_m'] = eff_r
        doc['status'] = 'CALIBRATED_STRAIGHT'
        doc['calibrated_at_utc'] = datetime.datetime.now(datetime.timezone.utc).isoformat()
        with open(yaml_path, 'w', encoding='utf-8') as f:
            yaml.safe_dump(doc, f, sort_keys=False)
        print(f'Saved updated effective wheel radius to {yaml_path}')


def _run_calibrate_rotate(node: _CalibCollector, target_deg: float, yaml_path: str, dry_run: bool) -> None:
    odom_pts, imu_pts = _capture_interactive(
        node, f'[calibrate-rotate] Rotate robot in place by {target_deg:+.1f} deg (+CCW / -CW).'
    )
    if len(odom_pts) < 5:
        raise RuntimeError('Too few odometry samples recorded.')
    odom_yaw = 0.0
    for i in range(len(odom_pts) - 1):
        dt = odom_pts[i + 1][0] - odom_pts[i][0]
        if 0.0 < dt < 0.5:
            odom_yaw += 0.5 * (odom_pts[i][2] + odom_pts[i + 1][2]) * dt
    imu_yaw = 0.0
    for i in range(len(imu_pts) - 1):
        dt = imu_pts[i + 1][0] - imu_pts[i][0]
        if 0.0 < dt < 0.5:
            imu_yaw += 0.5 * (imu_pts[i][1] + imu_pts[i + 1][1]) * dt
    true_rad = math.radians(target_deg)
    if abs(odom_yaw) < 0.1:
        raise RuntimeError(f'Measured encoder rotation too small ({math.degrees(odom_yaw):.2f} deg).')

    # In 4WD skid-steer, encoders overestimate rotation -> effective track width b_eff = b_active * |odom_yaw / true_rad|
    ratio = abs(odom_yaw / true_rad)
    doc = {}
    if yaml_path and os.path.isfile(yaml_path):
        with open(yaml_path, 'r', encoding='utf-8') as f:
            doc = yaml.safe_load(f) or {}
    ec = doc.setdefault('encoder_calibration', {})
    nom_b = float(ec.get('nominal_wheel_separation_m') or 0.2570)
    active_b = float(ec['effective_wheel_separation_m']) if ec.get('effective_wheel_separation_m') else nom_b
    eff_b = round(active_b * ratio, 6)
    eb = eff_b / nom_b
    print(
        f'Encoder yaw={math.degrees(odom_yaw):+.2f} deg, IMU yaw={math.degrees(imu_yaw):+.2f} deg, '
        f'Target={target_deg:+.2f} deg (active_b={active_b:.6f} m) -> '
        f'track_width_scale_Eb={eb:.5f}, effective_wheel_separation_m={eff_b:.6f} m'
    )
    if not dry_run and yaml_path:
        ec['effective_wheel_separation_m'] = eff_b
        ec['track_width_scale_Eb'] = round(eb, 6)
        doc['status'] = 'CALIBRATED'
        doc['calibrated_at_utc'] = datetime.datetime.now(datetime.timezone.utc).isoformat()
        with open(yaml_path, 'w', encoding='utf-8') as f:
            yaml.safe_dump(doc, f, sort_keys=False)
        print(f'Saved updated 4WD effective wheel separation to {yaml_path}')


def main(args=None) -> None:
    parser = argparse.ArgumentParser(description='4WD wheel encoder filter & calibration utility.')
    parser.add_argument('--mode', choices=['filter', 'calibrate-straight', 'calibrate-rotate'], default='filter')
    parser.add_argument('--input-topic', default='/wheel/odom_unfiltered')
    parser.add_argument('--output-topic', default='/wheel/odom_raw')
    parser.add_argument('--imu-topic', default='/imu/data_raw')
    parser.add_argument('--yaml', default='')
    parser.add_argument('--distance-m', type=float, default=2.0)
    parser.add_argument('--target-deg', type=float, default=360.0)
    parser.add_argument('--dry-run', action='store_true')
    parser.add_argument(
        '--publish-tf',
        action='store_true',
        help='Broadcast dynamic odom -> base_footprint TF (enable ONLY when EKF is disabled).',
    )

    cli_argv = remove_ros_args(args=sys.argv if args is None else args)[1:]
    parsed = parser.parse_args(cli_argv)

    rclpy.init(args=args)
    if parsed.mode == 'filter':
        node = EncoderFilterNode(
            parsed.input_topic,
            parsed.output_topic,
            parsed.yaml,
            publish_tf_cli=parsed.publish_tf,
        )
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException, RCLError):
            pass
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
    else:
        node = _CalibCollector(parsed.input_topic, parsed.imu_topic)
        try:
            if parsed.mode == 'calibrate-straight':
                _run_calibrate_straight(node, parsed.distance_m, parsed.yaml, parsed.dry_run)
            else:
                _run_calibrate_rotate(node, parsed.target_deg, parsed.yaml, parsed.dry_run)
        except (KeyboardInterrupt, ExternalShutdownException, RCLError):
            pass
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == '__main__':
    main()
