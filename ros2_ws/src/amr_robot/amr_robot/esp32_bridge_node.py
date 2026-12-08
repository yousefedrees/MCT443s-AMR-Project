"""ROS 2 <-> ESP32 USB Serial Bridge Node (Subteam A + D: M1 + M7).

Bridges the Raspberry Pi 4 ROS 2 Jazzy stack and the ESP32 low-level firmware
over 230400-baud USB-UART using newline-delimited CSV packets with NMEA-style
2-hex-digit XOR checksums:

    RPi 4 -> ESP32 (50 Hz):
        CMD,<v_mps>,<w_radps>,<estop_flag>*<XX>

    ESP32 -> RPi 4 (50 Hz):
        TEL,<t_ms>,<vL>,<vR>,<ticksL>,<ticksR>,<yaw>,<gz>,<ax>,<tof_mm>[,<ay>,<az>,<gx>,<gy>]*<XX>

Subscribed Topics:
    /cmd_vel  (geometry_msgs/msg/Twist)  Velocity commands from control_node
    /estop    (std_msgs/msg/Bool)        Optional software emergency stop latch

Published Topics (RELIABLE depth-10 — compatible with RELIABLE & BEST_EFFORT subs):
    /wheel/odom_raw  (nav_msgs/msg/Odometry)  Differential-drive wheel odometry (no TF; EKF owns odom->base_footprint)
    /imu/data_raw    (sensor_msgs/msg/Imu)    6-DOF IMU stream in imu_link (optional imu_calib.yaml correction)
    /tof/range       (sensor_msgs/msg/Range)  1D ToF distance in tof_link
"""

from dataclasses import dataclass
import math
import os
import threading
import time
from typing import Optional

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, Range
import serial
from std_msgs.msg import Bool
import yaml


# ---------------------------------------------------------------------------
# Pure Serial Protocol Helpers (independently unit-testable)
# ---------------------------------------------------------------------------
@dataclass
class TelemetrySample:
    t_ms: int
    v_left_mps: float
    v_right_mps: float
    ticks_left: int
    ticks_right: int
    yaw_rad: float
    gz_radps: float
    ax_mps2: float
    tof_mm: float
    ay_mps2: float = 0.0
    az_mps2: float = 9.80665
    gx_radps: float = 0.0
    gy_radps: float = 0.0


def xor_checksum(payload: str) -> int:
    """Compute 8-bit XOR checksum over an ASCII payload string."""
    chk = 0
    for b in payload.encode('ascii', errors='ignore'):
        chk ^= b
    return chk


def format_cmd_packet(v_mps: float, w_radps: float, estop: bool) -> bytes:
    """Build a checksummed CMD packet for the ESP32."""
    v = 0.0 if (estop or not math.isfinite(v_mps)) else float(v_mps)
    w = 0.0 if (estop or not math.isfinite(w_radps)) else float(w_radps)
    payload = f'CMD,{v:.4f},{w:.4f},{1 if estop else 0}'
    chk = xor_checksum(payload)
    return f'{payload}*{chk:02X}\n'.encode('ascii')


def parse_tel_packet(raw_line: str) -> Optional[TelemetrySample]:
    """Validate checksum and parse a 9-field (legacy) or 13-field TEL packet."""
    line = raw_line.strip()
    if not line or line.startswith('#'):
        return None
    if '*' not in line:
        return None

    payload, chk_str = line.rsplit('*', 1)
    if len(chk_str) < 2:
        return None
    try:
        rx_chk = int(chk_str[:2], 16)
    except ValueError:
        return None

    if rx_chk != xor_checksum(payload):
        return None

    parts = payload.split(',')
    if not parts or parts[0] != 'TEL':
        return None
    if len(parts) not in (10, 14):
        return None

    try:
        t_ms = int(parts[1])
        v_l = float(parts[2])
        v_r = float(parts[3])
        ticks_l = int(parts[4])
        ticks_r = int(parts[5])
        yaw = float(parts[6])
        gz = float(parts[7])
        ax = float(parts[8])
        tof_mm = float(parts[9])

        if len(parts) == 14:
            ay = float(parts[10])
            az = float(parts[11])
            gx = float(parts[12])
            gy = float(parts[13])
        else:
            ay, az, gx, gy = 0.0, 9.80665, 0.0, 0.0
    except ValueError:
        return None

    floats = (v_l, v_r, yaw, gz, ax, tof_mm, ay, az, gx, gy)
    if not all(math.isfinite(x) for x in floats):
        return None

    return TelemetrySample(
        t_ms=t_ms,
        v_left_mps=v_l,
        v_right_mps=v_r,
        ticks_left=ticks_l,
        ticks_right=ticks_r,
        yaw_rad=yaw,
        gz_radps=gz,
        ax_mps2=ax,
        tof_mm=tof_mm,
        ay_mps2=ay,
        az_mps2=az,
        gx_radps=gx,
        gy_radps=gy,
    )


def _yaw_to_quat(yaw: float) -> tuple[float, float, float, float]:
    half = 0.5 * yaw
    return (0.0, 0.0, math.sin(half), math.cos(half))


def _wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


# ---------------------------------------------------------------------------
# ROS 2 Node
# ---------------------------------------------------------------------------
class Esp32BridgeNode(Node):
    """Bridges /cmd_vel <-> ESP32 230400-baud Serial CSV and publishes raw telemetry."""

    def __init__(self) -> None:
        super().__init__('esp32_bridge_node')

        self._declare_parameters()
        self._load_parameters()
        self._load_calibration_files()

        # Shared command state (protected by lock)
        self._cmd_lock = threading.Lock()
        self._cmd_v: float = 0.0
        self._cmd_w: float = 0.0
        self._cmd_rx_wall_s: float = 0.0
        self._sw_estop: bool = False

        # Odometry integration state
        self._odom_x: float = 0.0
        self._odom_y: float = 0.0
        self._odom_yaw: float = 0.0
        self._prev_ticks_l: Optional[int] = None
        self._prev_ticks_r: Optional[int] = None
        self._prev_t_ms: Optional[int] = None

        # Serial transport state
        self._ser_lock = threading.Lock()
        self._ser: Optional[serial.Serial] = None
        self._stop_evt = threading.Event()
        self._rx_good_count: int = 0
        self._rx_bad_count: int = 0
        self._last_warn_wall_s: float = 0.0

        # QoS: RELIABLE depth-10 connects to both RELIABLE (control_node) and
        # BEST_EFFORT (obstacle_node, imu_calib, imu_gyro_calib) subscribers.
        pub_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.create_subscription(Twist, '/cmd_vel', self._cmd_cb, 10)
        self.create_subscription(Bool, '/estop', self._estop_cb, 10)

        self.odom_pub = self.create_publisher(Odometry, '/wheel/odom_raw', pub_qos)
        self.imu_pub = self.create_publisher(Imu, '/imu/data_raw', pub_qos)
        self.tof_pub = self.create_publisher(Range, '/tof/range', pub_qos)

        # Start background serial reader thread (handles open + auto-reconnect)
        self._rx_thread = threading.Thread(target=self._serial_rx_loop, daemon=True)
        self._rx_thread.start()

        # 50 Hz command transmitter (keeps ESP32 300 ms watchdog fed)
        self.create_timer(1.0 / self.cmd_rate_hz, self._tx_cmd_timer)

        self.get_logger().info(
            f'esp32_bridge_node started (port={self.serial_port}, baud={self.baud_rate}, '
            f'cmd_rate={self.cmd_rate_hz:.0f} Hz, apply_imu_calib={self.apply_imu_calib}, '
            f'imu_calib_active={self._imu_calib_active}).'
        )

    # ------------------------------------------------------------------
    # Parameters & Calibration YAML Loading
    # ------------------------------------------------------------------
    def _declare_parameters(self) -> None:
        self.declare_parameter('serial_port', '/dev/ttyUSB0')
        self.declare_parameter('fallback_ports', ['/dev/ttyUSB0', '/dev/ttyUSB1', '/dev/ttyACM0'])
        self.declare_parameter('baud_rate', 230400)
        self.declare_parameter('cmd_rate_hz', 50.0)
        self.declare_parameter('cmd_timeout_s', 0.30)
        self.declare_parameter('max_linear_mps', 1.20)
        self.declare_parameter('max_angular_radps', 4.00)

        self.declare_parameter('wheel_radius_m', 0.0425)
        self.declare_parameter('wheel_separation_m', 0.2400)
        self.declare_parameter('ticks_per_rev', 1500.0)

        self.declare_parameter('apply_imu_calib', True)
        self.declare_parameter('imu_calib_file', '')
        self.declare_parameter('encoder_calib_file', '')
        self.declare_parameter('tof_calib_file', '')

        self.declare_parameter('tof_min_range_m', 0.04)
        self.declare_parameter('tof_max_range_m', 2.00)
        self.declare_parameter('tof_fov_rad', 0.28)

    def _load_parameters(self) -> None:
        self.serial_port: str = str(self.get_parameter('serial_port').value)
        self.fallback_ports: list[str] = list(self.get_parameter('fallback_ports').value)
        self.baud_rate: int = int(self.get_parameter('baud_rate').value)
        self.cmd_rate_hz: float = max(10.0, float(self.get_parameter('cmd_rate_hz').value))
        self.cmd_timeout_s: float = max(0.05, float(self.get_parameter('cmd_timeout_s').value))
        self.max_linear_mps: float = abs(float(self.get_parameter('max_linear_mps').value))
        self.max_angular_radps: float = abs(float(self.get_parameter('max_angular_radps').value))

        self.r_left_m: float = float(self.get_parameter('wheel_radius_m').value)
        self.r_right_m: float = float(self.get_parameter('wheel_radius_m').value)
        self.wheel_sep_m: float = float(self.get_parameter('wheel_separation_m').value)
        self.tpr_left: float = float(self.get_parameter('ticks_per_rev').value)
        self.tpr_right: float = float(self.get_parameter('ticks_per_rev').value)

        self.apply_imu_calib: bool = bool(self.get_parameter('apply_imu_calib').value)
        self.imu_calib_file: str = str(self.get_parameter('imu_calib_file').value)
        self.encoder_calib_file: str = str(self.get_parameter('encoder_calib_file').value)
        self.tof_calib_file: str = str(self.get_parameter('tof_calib_file').value)

        self.tof_min_range_m: float = float(self.get_parameter('tof_min_range_m').value)
        self.tof_max_range_m: float = float(self.get_parameter('tof_max_range_m').value)
        self.tof_fov_rad: float = float(self.get_parameter('tof_fov_rad').value)
        self.tof_offset_mm: float = 0.0

    def _resolve_config(self, override_path: str, filename: str) -> Optional[str]:
        if override_path and os.path.isfile(override_path):
            return override_path
        try:
            pkg_share = get_package_share_directory('amr_robot')
            candidate = os.path.join(pkg_share, 'config', filename)
            if os.path.isfile(candidate):
                return candidate
        except Exception:
            pass
        return None

    def _load_calibration_files(self) -> None:
        # Defaults for IMU calibration & EKF noise covariances
        self._imu_calib_active: bool = False
        self._accel_scale = np.eye(3, dtype=np.float64)
        self._accel_bias = np.zeros(3, dtype=np.float64)
        self._gyro_bias = np.zeros(3, dtype=np.float64)
        self._gyro_z_scale: float = 1.0
        self._gyro_cov_diag = [2.5e-5, 2.5e-5, 2.5e-5]
        self._accel_cov_diag = [1.0e-2, 1.0e-2, 1.0e-2]

        # 1. imu_calib.yaml
        imu_path = self._resolve_config(self.imu_calib_file, 'imu_calib.yaml')
        if imu_path:
            try:
                with open(imu_path, 'r', encoding='utf-8') as f:
                    doc = yaml.safe_load(f) or {}
                status = str(doc.get('status', 'PENDING_PHYSICAL_HARDWARE'))
                if self.apply_imu_calib and status != 'PENDING_PHYSICAL_HARDWARE':
                    sc = doc.get('accel_scale')
                    ab = doc.get('accel_bias')
                    gb = doc.get('gyro_bias')
                    if isinstance(sc, list) and len(sc) == 9:
                        self._accel_scale = np.array(sc, dtype=np.float64).reshape(3, 3)
                    if isinstance(ab, list) and len(ab) == 3:
                        self._accel_bias = np.array(ab, dtype=np.float64)
                    if isinstance(gb, list) and len(gb) == 3:
                        self._gyro_bias = np.array(gb, dtype=np.float64)
                    if doc.get('gyro_z_scale') is not None:
                        self._gyro_z_scale = float(doc['gyro_z_scale'])
                    self._imu_calib_active = True
                    self.get_logger().info(f'Loaded calibrated IMU params from {imu_path}')

                g_cov = doc.get('angular_velocity_covariance_diag')
                if isinstance(g_cov, list) and len(g_cov) == 3 and all(v is not None for v in g_cov):
                    self._gyro_cov_diag = [max(1e-7, float(v)) for v in g_cov]
                a_cov = doc.get('linear_acceleration_covariance_diag')
                if isinstance(a_cov, list) and len(a_cov) == 3 and all(v is not None for v in a_cov):
                    self._accel_cov_diag = [max(1e-6, float(v)) for v in a_cov]
            except Exception as exc:
                self.get_logger().warn(f'Failed to parse {imu_path}: {exc}')

        # 2. encoder_calib.yaml
        enc_path = self._resolve_config(self.encoder_calib_file, 'encoder_calib.yaml')
        if enc_path:
            try:
                with open(enc_path, 'r', encoding='utf-8') as f:
                    doc = yaml.safe_load(f) or {}
                ec = doc.get('encoder_calibration', {})
                if isinstance(ec, dict):
                    if ec.get('effective_wheel_radius_left_m'):
                        self.r_left_m = float(ec['effective_wheel_radius_left_m'])
                    elif ec.get('nominal_wheel_radius_m'):
                        self.r_left_m = float(ec['nominal_wheel_radius_m'])
                    if ec.get('effective_wheel_radius_right_m'):
                        self.r_right_m = float(ec['effective_wheel_radius_right_m'])
                    elif ec.get('nominal_wheel_radius_m'):
                        self.r_right_m = float(ec['nominal_wheel_radius_m'])
                    if ec.get('effective_wheel_separation_m'):
                        self.wheel_sep_m = float(ec['effective_wheel_separation_m'])
                    elif ec.get('nominal_wheel_separation_m'):
                        self.wheel_sep_m = float(ec['nominal_wheel_separation_m'])
                    if ec.get('ticks_per_rev_left'):
                        self.tpr_left = float(ec['ticks_per_rev_left'])
                    if ec.get('ticks_per_rev_right'):
                        self.tpr_right = float(ec['ticks_per_rev_right'])
            except Exception as exc:
                self.get_logger().warn(f'Failed to parse {enc_path}: {exc}')

        # 3. tof_calib.yaml
        tof_path = self._resolve_config(self.tof_calib_file, 'tof_calib.yaml')
        if tof_path:
            try:
                with open(tof_path, 'r', encoding='utf-8') as f:
                    doc = yaml.safe_load(f) or {}
                tc = doc.get('tof_calibration', {})
                if isinstance(tc, dict):
                    if tc.get('offset_mm') is not None:
                        self.tof_offset_mm = float(tc['offset_mm'])
                    if str(tc.get('sensor_model', '')).upper() == 'VL53L1X' and self.tof_max_range_m < 4.0:
                        self.tof_max_range_m = 4.0
            except Exception as exc:
                self.get_logger().warn(f'Failed to parse {tof_path}: {exc}')

    # ------------------------------------------------------------------
    # ROS 2 Subscriptions & 50 Hz Command TX
    # ------------------------------------------------------------------
    def _cmd_cb(self, msg: Twist) -> None:
        v = float(np.clip(msg.linear.x, -self.max_linear_mps, self.max_linear_mps))
        w = float(np.clip(msg.angular.z, -self.max_angular_radps, self.max_angular_radps))
        with self._cmd_lock:
            self._cmd_v = v
            self._cmd_w = w
            self._cmd_rx_wall_s = time.monotonic()

    def _estop_cb(self, msg: Bool) -> None:
        with self._cmd_lock:
            self._sw_estop = bool(msg.data)
            if self._sw_estop:
                self._cmd_v = 0.0
                self._cmd_w = 0.0
        if msg.data:
            self.get_logger().warn('Software /estop latched TRUE — commanding hard stop.')

    def _tx_cmd_timer(self) -> None:
        now = time.monotonic()
        with self._cmd_lock:
            stale = (now - self._cmd_rx_wall_s) > self.cmd_timeout_s
            estop = self._sw_estop
            v = 0.0 if (stale or estop) else self._cmd_v
            w = 0.0 if (stale or estop) else self._cmd_w

        pkt = format_cmd_packet(v, w, estop)
        with self._ser_lock:
            ser = self._ser
            if ser is not None and ser.is_open:
                try:
                    ser.write(pkt)
                except serial.SerialException as exc:
                    self.get_logger().warn(f'Serial TX error ({exc}); will reconnect.')
                    self._close_serial_locked()

    # ------------------------------------------------------------------
    # Serial Connection Management & Background RX Loop
    # ------------------------------------------------------------------
    def _close_serial_locked(self) -> None:
        if self._ser is not None:
            try:
                self._ser.close()
            except Exception:
                pass
            self._ser = None

    def _try_open_serial(self) -> bool:
        candidates = []
        if self.serial_port and self.serial_port != 'auto':
            candidates.append(self.serial_port)
        for p in self.fallback_ports:
            if p not in candidates:
                candidates.append(p)

        for port in candidates:
            if not os.path.exists(port):
                continue
            try:
                ser = serial.Serial(
                    port=port,
                    baudrate=self.baud_rate,
                    timeout=0.05,
                    write_timeout=0.05,
                )
                ser.reset_input_buffer()
                with self._ser_lock:
                    self._ser = ser
                self.get_logger().info(f'Connected to ESP32 on {port} @ {self.baud_rate} baud.')
                return True
            except serial.SerialException:
                continue

        now = time.monotonic()
        if (now - self._last_warn_wall_s) >= 5.0:
            self._last_warn_wall_s = now
            self.get_logger().warn(
                f'Waiting for ESP32 serial port (tried: {", ".join(candidates)})...'
            )
        return False

    def _serial_rx_loop(self) -> None:
        while not self._stop_evt.is_set() and rclpy.ok():
            with self._ser_lock:
                ser = self._ser

            if ser is None or not ser.is_open:
                if not self._try_open_serial():
                    self._stop_evt.wait(2.0)
                continue

            try:
                raw = ser.readline()
            except (serial.SerialException, OSError, TypeError) as exc:
                if self._stop_evt.is_set():
                    break
                self.get_logger().warn(f'Serial RX error ({exc}); reconnecting...')
                with self._ser_lock:
                    self._close_serial_locked()
                self._stop_evt.wait(1.0)
                continue

            if not raw:
                continue

            try:
                line = raw.decode('ascii', errors='ignore').strip()
            except Exception:
                continue

            if not line:
                continue
            if line.startswith('#'):
                self.get_logger().info(f'ESP32: {line}')
                continue

            sample = parse_tel_packet(line)
            if sample is None:
                self._rx_bad_count += 1
                if self._rx_bad_count % 50 == 1:
                    self.get_logger().warn(
                        f'Dropped malformed/bad-checksum TEL line (total dropped: {self._rx_bad_count})'
                    )
                continue

            self._rx_good_count += 1
            self._publish_telemetry(sample)

    # ------------------------------------------------------------------
    # Telemetry -> ROS 2 Messages (/wheel/odom_raw, /imu/data_raw, /tof/range)
    # ------------------------------------------------------------------
    def _publish_telemetry(self, s: TelemetrySample) -> None:
        stamp = self.get_clock().now().to_msg()

        # 1. Wheel Odometry (/wheel/odom_raw)
        dt_s = 0.0
        if self._prev_t_ms is not None:
            dt_ms = s.t_ms - self._prev_t_ms
            if 0 < dt_ms < 1000:
                dt_s = dt_ms * 1e-3
        self._prev_t_ms = s.t_ms

        if self._prev_ticks_l is not None and self._prev_ticks_r is not None and dt_s > 0.0:
            d_ticks_l = s.ticks_left - self._prev_ticks_l
            d_ticks_r = s.ticks_right - self._prev_ticks_r
            ds_l = (2.0 * math.pi * self.r_left_m) * (d_ticks_l / self.tpr_left)
            ds_r = (2.0 * math.pi * self.r_right_m) * (d_ticks_r / self.tpr_right)

            # Fallback to firmware velocities if encoders didn't change due to coarse tick reporting
            if d_ticks_l == 0 and d_ticks_r == 0 and (abs(s.v_left_mps) > 1e-4 or abs(s.v_right_mps) > 1e-4):
                ds_l = s.v_left_mps * dt_s
                ds_r = s.v_right_mps * dt_s

            ds = 0.5 * (ds_l + ds_r)
            dtheta = (ds_r - ds_l) / max(1e-4, self.wheel_sep_m)
            mid_yaw = self._odom_yaw + 0.5 * dtheta
            self._odom_x += ds * math.cos(mid_yaw)
            self._odom_y += ds * math.sin(mid_yaw)
            self._odom_yaw = _wrap_angle(self._odom_yaw + dtheta)

            vx = ds / dt_s
            wz = dtheta / dt_s
        else:
            vx = 0.5 * (s.v_left_mps + s.v_right_mps)
            wz = (s.v_right_mps - s.v_left_mps) / max(1e-4, self.wheel_sep_m)

        self._prev_ticks_l = s.ticks_left
        self._prev_ticks_r = s.ticks_right

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_footprint'
        odom.pose.pose.position.x = self._odom_x
        odom.pose.pose.position.y = self._odom_y
        qx, qy, qz, qw = _yaw_to_quat(self._odom_yaw)
        odom.pose.pose.orientation.x = qx
        odom.pose.pose.orientation.y = qy
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.pose.covariance[0] = 1.0e-3
        odom.pose.covariance[7] = 1.0e-3
        odom.pose.covariance[14] = 1.0e6
        odom.pose.covariance[21] = 1.0e6
        odom.pose.covariance[28] = 1.0e6
        odom.pose.covariance[35] = 1.0e-2

        odom.twist.twist.linear.x = float(vx)
        odom.twist.twist.linear.y = 0.0  # Nonholonomic differential-drive constraint
        odom.twist.twist.angular.z = float(wz)
        odom.twist.covariance[0] = 2.0e-3
        odom.twist.covariance[7] = 1.0e-4
        odom.twist.covariance[14] = 1.0e6
        odom.twist.covariance[21] = 1.0e6
        odom.twist.covariance[28] = 1.0e6
        odom.twist.covariance[35] = 5.0e-2
        self.odom_pub.publish(odom)

        # 2. IMU (/imu/data_raw)
        raw_accel = np.array([s.ax_mps2, s.ay_mps2, s.az_mps2], dtype=np.float64)
        raw_gyro = np.array([s.gx_radps, s.gy_radps, s.gz_radps], dtype=np.float64)

        if self._imu_calib_active:
            accel = self._accel_scale @ raw_accel - self._accel_bias
            gyro = raw_gyro - self._gyro_bias
            gyro[2] *= self._gyro_z_scale
        else:
            accel = raw_accel
            gyro = raw_gyro

        imu = Imu()
        imu.header.stamp = stamp
        imu.header.frame_id = 'imu_link'
        iqx, iqy, iqz, iqw = _yaw_to_quat(s.yaw_rad)
        imu.orientation.x = iqx
        imu.orientation.y = iqy
        imu.orientation.z = iqz
        imu.orientation.w = iqw
        # Orientation is NOT fused by EKF (only vyaw); mark high orientation covariance
        imu.orientation_covariance[0] = 1.0e6
        imu.orientation_covariance[4] = 1.0e6
        imu.orientation_covariance[8] = 1.0

        imu.angular_velocity.x = float(gyro[0])
        imu.angular_velocity.y = float(gyro[1])
        imu.angular_velocity.z = float(gyro[2])
        imu.angular_velocity_covariance[0] = self._gyro_cov_diag[0]
        imu.angular_velocity_covariance[4] = self._gyro_cov_diag[1]
        imu.angular_velocity_covariance[8] = self._gyro_cov_diag[2]

        imu.linear_acceleration.x = float(accel[0])
        imu.linear_acceleration.y = float(accel[1])
        imu.linear_acceleration.z = float(accel[2])
        imu.linear_acceleration_covariance[0] = self._accel_cov_diag[0]
        imu.linear_acceleration_covariance[4] = self._accel_cov_diag[1]
        imu.linear_acceleration_covariance[8] = self._accel_cov_diag[2]
        self.imu_pub.publish(imu)

        # 3. 1D ToF LiDAR (/tof/range)
        dist_m = (s.tof_mm + self.tof_offset_mm) * 1e-3
        if dist_m > 0.0:
            rng = Range()
            rng.header.stamp = stamp
            rng.header.frame_id = 'tof_link'
            rng.radiation_type = Range.INFRARED
            rng.field_of_view = self.tof_fov_rad
            rng.min_range = self.tof_min_range_m
            rng.max_range = self.tof_max_range_m
            rng.range = float(min(max(dist_m, self.tof_min_range_m), self.tof_max_range_m))
            self.tof_pub.publish(rng)

    def destroy_node(self) -> None:
        self._stop_evt.set()
        if self._rx_thread.is_alive():
            self._rx_thread.join(timeout=1.0)
        # Send final hard-stop command before closing serial
        with self._ser_lock:
            if self._ser is not None and self._ser.is_open:
                try:
                    self._ser.write(format_cmd_packet(0.0, 0.0, True))
                    self._ser.flush()
                except Exception:
                    pass
                self._close_serial_locked()
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = Esp32BridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
