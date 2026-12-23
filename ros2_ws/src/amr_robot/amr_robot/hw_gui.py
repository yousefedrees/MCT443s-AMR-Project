#!/usr/bin/env python3
"""MCT443s AMR — Remote Hardware Calibration & Control Studio (PyQt5 + ROS 2 Jazzy).

Designed to run on your local laptop over Wi-Fi controlling a headless Raspberry Pi 4
(with optional Local USB mode for direct bench debugging).

Launch via:
    ./launch_hw_gui.sh
or:
    ros2 run amr_robot hw_gui

Key Features:
  - Persistent RED E-STOP button (Spacebar shortcut -> latches /estop = true)
  - Zero /cmd_vel conflict guarantee: teleop publisher is ONLY created while Bench Teleop is armed
  - Remote SSH launcher for Pi 4 (Start Bridge Only, Launch real.launch.py, Stop Remote Nodes, SCP Config Sync)
  - Tab 1: Bench Motor & Sensor Test (wheels-lifted hold-to-move teleop + live health monitor)
  - Tab 2: 4-Sensor Calibration Wizards (IMU stationary & 360 deg Z-scale, ToF accuracy check,
           4WD encoder straight radius & 360 deg skid track width — saves directly to YAML + syncs to Pi)
  - Tab 3: 30-Second Hall Lighting & Camera BEV Tuner (uses Wi-Fi-friendly /perception/debug_image/compressed)
  - Tab 4: Real Track Autonomy Control (real.launch.py presets, live FSM banner, timer, 3-run scorecard)
"""

from __future__ import annotations

from collections import deque
import datetime
import math
import os
import shlex
import signal
import socket
import statistics
import subprocess
import sys
import threading
import time
from typing import Optional

import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import numpy as np
from PyQt5.QtCore import Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QFont, QImage, QKeySequence, QPixmap
from PyQt5.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QFormLayout,
    QFrame,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QLineEdit,
    QMainWindow,
    QPlainTextEdit,
    QProgressBar,
    QPushButton,
    QShortcut,
    QSpinBox,
    QSplitter,
    QTableWidget,
    QTableWidgetItem,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)
import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image, Imu, JointState, Range
from std_msgs.msg import Bool, Int8, String
import yaml

from amr_interfaces.msg import LaneState, ObstacleState


# Confirmed final hardware motor channel mapping (front = camera-facing direction):
#   M1 = Rear Left (RL)  | M2 = Rear Right (RR)
#   M3 = Front Left (FL) | M4 = Front Right (FR)
#   LEFT = M1 & M3 | RIGHT = M2 & M4 | FRONT = M3 & M4 | REAR = M1 & M2
MOTOR_CHANNEL_LABELS = (
    (1, 'rear_left_wheel_joint', 'M1 · RL (Rear-Left)'),
    (2, 'rear_right_wheel_joint', 'M2 · RR (Rear-Right)'),
    (3, 'front_left_wheel_joint', 'M3 · FL (Front-Left)'),
    (4, 'front_right_wheel_joint', 'M4 · FR (Front-Right)'),
)


def _quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _find_repo_root() -> str:
    for p in (os.path.expanduser('~/MCT443s-AMR-Project'), os.getcwd()):
        if os.path.isdir(os.path.join(p, 'ros2_ws', 'src', 'amr_robot')):
            return p
    return os.path.expanduser('~/MCT443s-AMR-Project')


def _detect_local_ip(remote_host: str = '') -> str:
    """Best-effort local IPv4 address used to reach the Raspberry Pi (no packets sent)."""
    host = remote_host.split('@')[-1].strip() if '@' in remote_host else remote_host.strip()
    targets = [host, '172.20.10.1', '8.8.8.8']
    for tgt in targets:
        if not tgt:
            continue
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
                s.connect((tgt, 80))
                ip = s.getsockname()[0]
                if ip and not ip.startswith('127.'):
                    return ip
        except Exception:
            continue
    return ''


def _build_remote_dds_exports(remote_host: str = '') -> str:
    """Forward laptop ROS 2 DDS env (ROS_DOMAIN_ID + ROS_STATIC_PEERS) to Pi SSH shells."""
    domain_id = os.environ.get('ROS_DOMAIN_ID', '0').strip() or '0'
    disc_range = os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE', 'SUBNET').strip() or 'SUBNET'
    local_ip = _detect_local_ip(remote_host)

    peers: list[str] = []
    for p in os.environ.get('ROS_STATIC_PEERS', '').split(';'):
        p = p.strip()
        if p and p not in peers:
            peers.append(p)
    if local_ip and local_ip not in peers:
        peers.insert(0, local_ip)

    parts = [
        f'export ROS_DOMAIN_ID={shlex.quote(domain_id)}',
        f'export ROS_AUTOMATIC_DISCOVERY_RANGE={shlex.quote(disc_range)}',
    ]
    if peers:
        parts.append(f'export ROS_STATIC_PEERS={shlex.quote(";".join(peers))}')
    rmw = os.environ.get('RMW_IMPLEMENTATION', '').strip()
    if rmw:
        parts.append(f'export RMW_IMPLEMENTATION={shlex.quote(rmw)}')
    return ' && '.join(parts)


def _load_yaml(path: str) -> dict:
    if not os.path.isfile(path):
        return {}
    with open(path, 'r', encoding='utf-8') as f:
        data = yaml.safe_load(f)
    return data if isinstance(data, dict) else {}


def _save_yaml(path: str, data: dict) -> None:
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, 'w', encoding='utf-8') as f:
        yaml.safe_dump(data, f, sort_keys=False)


# ---------------------------------------------------------------------------
# Thread-Safe ROS 2 Hardware Telemetry, Calibration & Safe Teleop Node
# ---------------------------------------------------------------------------
class HwRosNode(Node):
    """Monitors hardware topics over Wi-Fi, runs calibration captures, and manages gated teleop."""

    def __init__(self) -> None:
        super().__init__('amr_hw_gui_studio')
        self.lock = threading.Lock()
        self.bridge = CvBridge()

        # On-demand /cmd_vel publisher (created ONLY when bench teleop is armed so control_node
        # never triggers competing-/cmd_vel EMERGENCY_STOP during autonomous runs!)
        self._teleop_pub = None
        self._teleop_v: float = 0.0
        self._teleop_w: float = 0.0
        self._estop_latched: bool = False

        # On-demand debug image subscription (prefers JPEG compressed over Wi-Fi)
        self._dbg_comp_sub = None
        self._dbg_raw_sub = None
        self._last_comp_wall: float = 0.0

        # Calibration capture buffers
        self.imu_cap_active: bool = False
        self.imu_cap_target: int = 0  # >0 for fixed-count stationary, 0 for manual stop
        self.imu_cap_samples: list[tuple[float, float, float, float, float, float, float]] = []

        self.enc_cap_active: bool = False
        self.enc_cap_odom: list[tuple[float, float, float]] = []
        self.enc_cap_imu: list[tuple[float, float]] = []

        self.reset_run_stats()

        qos_be = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=2,
        )
        self.estop_pub = self.create_publisher(Bool, '/estop', 10)
        self.motor_test_pub = self.create_publisher(String, '/motor_test', 10)

        self.create_subscription(Odometry, '/wheel/odom_raw', self._raw_odom_cb, 10)
        self.create_subscription(Odometry, '/wheel/odom_unfiltered', self._unfilt_odom_cb, 10)
        self.create_subscription(Odometry, '/odometry/filtered', self._ekf_cb, 10)
        self.create_subscription(JointState, '/joint_states', self._joint_state_cb, 10)
        self.create_subscription(Imu, '/imu/data_raw', self._imu_cb, qos_be)
        self.create_subscription(Range, '/tof/range_raw', self._tof_raw_cb, qos_be)
        self.create_subscription(Range, '/tof/range', self._tof_cal_cb, qos_be)
        self.create_subscription(LaneState, '/perception/lane_state', self._lane_cb, 10)
        self.create_subscription(ObstacleState, '/perception/obstacle_state', self._obs_cb, 10)
        self.create_subscription(String, '/control/state', self._state_cb, 10)
        self.create_subscription(Int8, '/task/active_lane', self._lane_id_cb, 10)

        self.set_video_enabled(True)
        # 20 Hz teleop keep-alive timer (active only when armed)
        self.create_timer(0.05, self._teleop_timer)

    def reset_run_stats(self) -> None:
        with self.lock:
            self.state: str = 'IDLE'
            self.active_lane: int = 1
            self.move_start_wall: Optional[float] = None
            self.finish_wall: Optional[float] = None
            self.run_recorded: bool = False
            self.max_abs_ey_follow: float = 0.0

            self.odom_v: float = 0.0
            self.odom_w: float = 0.0
            self.odom_x: float = 0.0
            self.odom_y: float = 0.0
            self.unfilt_v: float = 0.0
            self.unfilt_w: float = 0.0
            self.wheel_pos_rad: dict[str, float] = {j: 0.0 for _, j, _ in MOTOR_CHANNEL_LABELS}
            self.wheel_vel_radps: dict[str, float] = {j: 0.0 for _, j, _ in MOTOR_CHANNEL_LABELS}

            self.ekf_x: float = 0.0
            self.ekf_y: float = 0.0
            self.ekf_yaw: float = 0.0
            self.ekf_v: float = 0.0
            self.ekf_w: float = 0.0

            self.imu_gz: float = 0.0
            self.imu_ax: float = 0.0
            self.imu_ay: float = 0.0
            self.imu_az: float = 0.0

            self.tof_raw_m: float = float('nan')
            self.tof_cal_m: float = float('nan')
            self.obs_detected: bool = False
            self.obs_dist_m: float = float('nan')

            self.e_y: float = 0.0
            self.e_psi: float = 0.0
            self.conf: float = 0.0
            self.latest_rgb: Optional[np.ndarray] = None

            self.hz_stamps: dict[str, deque[float]] = {
                k: deque(maxlen=60) for k in ('odom', 'imu', 'tof', 'lane', 'ekf', 'obs')
            }

    def set_video_enabled(self, enabled: bool) -> None:
        qos_be = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        if enabled:
            if self._dbg_comp_sub is None:
                self._dbg_comp_sub = self.create_subscription(
                    CompressedImage, '/perception/debug_image/compressed', self._dbg_comp_cb, qos_be
                )
            if self._dbg_raw_sub is None:
                self._dbg_raw_sub = self.create_subscription(
                    Image, '/perception/debug_image', self._dbg_raw_cb, qos_be
                )
        else:
            if self._dbg_comp_sub is not None:
                self.destroy_subscription(self._dbg_comp_sub)
                self._dbg_comp_sub = None
            if self._dbg_raw_sub is not None:
                self.destroy_subscription(self._dbg_raw_sub)
                self._dbg_raw_sub = None
            with self.lock:
                self.latest_rgb = None

    def set_teleop_armed(self, armed: bool) -> None:
        with self.lock:
            self._teleop_v = 0.0
            self._teleop_w = 0.0
        if armed and self._teleop_pub is None:
            self._teleop_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        elif not armed and self._teleop_pub is not None:
            try:
                self._teleop_pub.publish(Twist())
            except Exception:
                pass
            self.destroy_publisher(self._teleop_pub)
            self._teleop_pub = None

    def set_teleop_cmd(self, v: float, w: float) -> None:
        with self.lock:
            eff_v = 0.0 if self._estop_latched else float(v)
            eff_w = 0.0 if self._estop_latched else float(w)
            self._teleop_v = eff_v
            self._teleop_w = eff_w
        if self._teleop_pub is not None:
            msg = Twist()
            msg.linear.x = eff_v
            msg.angular.z = eff_w
            self._teleop_pub.publish(msg)

    def publish_estop(self, active: bool) -> None:
        with self.lock:
            self._estop_latched = bool(active)
            if active:
                self._teleop_v = 0.0
                self._teleop_w = 0.0
        msg = Bool()
        msg.data = bool(active)
        self.estop_pub.publish(msg)
        if active:
            stop_m = String()
            stop_m.data = 'STOP'
            self.motor_test_pub.publish(stop_m)
        if active and self._teleop_pub is not None:
            self._teleop_pub.publish(Twist())

    def send_motor_test_pulse(self, channel: int, cmd: int, duration_ms: int = 600, apply_sign: bool = True) -> None:
        with self.lock:
            if self._estop_latched:
                return
        msg = String()
        msg.data = f'{int(channel)},{int(cmd)},{int(duration_ms)},{1 if apply_sign else 0}'
        self.motor_test_pub.publish(msg)

    def _teleop_timer(self) -> None:
        if self._teleop_pub is None:
            return
        with self.lock:
            v = 0.0 if self._estop_latched else self._teleop_v
            w = 0.0 if self._estop_latched else self._teleop_w
        msg = Twist()
        msg.linear.x = v
        msg.angular.z = w
        self._teleop_pub.publish(msg)

    # ---- Calibration capture controls ----
    def start_imu_capture(self, fixed_samples: int = 0) -> None:
        with self.lock:
            self.imu_cap_samples.clear()
            self.imu_cap_target = int(fixed_samples)
            self.imu_cap_active = True

    def stop_imu_capture(self) -> list[tuple[float, float, float, float, float, float, float]]:
        with self.lock:
            self.imu_cap_active = False
            return list(self.imu_cap_samples)

    def start_enc_capture(self) -> None:
        with self.lock:
            self.enc_cap_odom.clear()
            self.enc_cap_imu.clear()
            self.enc_cap_active = True

    def stop_enc_capture(self) -> tuple[list, list]:
        with self.lock:
            self.enc_cap_active = False
            return list(self.enc_cap_odom), list(self.enc_cap_imu)

    # ---- Subscribers ----
    def _mark(self, key: str) -> None:
        self.hz_stamps[key].append(time.monotonic())

    def _raw_odom_cb(self, msg: Odometry) -> None:
        t = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        if t <= 0.0:
            t = time.monotonic()
        vx = float(msg.twist.twist.linear.x)
        wz = float(msg.twist.twist.angular.z)
        with self.lock:
            self.odom_v = vx
            self.odom_w = wz
            self.odom_x = float(msg.pose.pose.position.x)
            self.odom_y = float(msg.pose.pose.position.y)
            self._mark('odom')
            if self.enc_cap_active:
                self.enc_cap_odom.append((t, vx, wz))

    def _unfilt_odom_cb(self, msg: Odometry) -> None:
        with self.lock:
            self.unfilt_v = float(msg.twist.twist.linear.x)
            self.unfilt_w = float(msg.twist.twist.angular.z)

    def _joint_state_cb(self, msg: JointState) -> None:
        with self.lock:
            for idx, name in enumerate(msg.name):
                if name in self.wheel_pos_rad:
                    if idx < len(msg.position):
                        self.wheel_pos_rad[name] = float(msg.position[idx])
                    if idx < len(msg.velocity):
                        self.wheel_vel_radps[name] = float(msg.velocity[idx])

    def _ekf_cb(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        tw = msg.twist.twist
        with self.lock:
            self.ekf_x = float(p.x)
            self.ekf_y = float(p.y)
            self.ekf_yaw = _quat_to_yaw(q.x, q.y, q.z, q.w)
            self.ekf_v = float(tw.linear.x)
            self.ekf_w = float(tw.angular.z)
            if self.move_start_wall is None and abs(self.ekf_v) > 0.02 and self.state == 'LANE_FOLLOW':
                self.move_start_wall = time.monotonic()
            self._mark('ekf')

    def _imu_cb(self, msg: Imu) -> None:
        t = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        if t <= 0.0:
            t = time.monotonic()
        gx = float(msg.angular_velocity.x)
        gy = float(msg.angular_velocity.y)
        gz = float(msg.angular_velocity.z)
        ax = float(msg.linear_acceleration.x)
        ay = float(msg.linear_acceleration.y)
        az = float(msg.linear_acceleration.z)
        with self.lock:
            self.imu_gz = gz
            self.imu_ax, self.imu_ay, self.imu_az = ax, ay, az
            self._mark('imu')
            if self.imu_cap_active:
                self.imu_cap_samples.append((t, gx, gy, gz, ax, ay, az))
                if self.imu_cap_target > 0 and len(self.imu_cap_samples) >= self.imu_cap_target:
                    self.imu_cap_active = False
            if self.enc_cap_active:
                self.enc_cap_imu.append((t, gz))

    def _tof_raw_cb(self, msg: Range) -> None:
        with self.lock:
            self.tof_raw_m = float(msg.range)
            self._mark('tof')

    def _tof_cal_cb(self, msg: Range) -> None:
        with self.lock:
            self.tof_cal_m = float(msg.range)
            self._mark('tof')

    def _lane_cb(self, msg: LaneState) -> None:
        with self.lock:
            self.e_y = float(msg.e_y)
            self.e_psi = float(msg.e_psi)
            self.conf = float(msg.confidence)
            if self.state == 'LANE_FOLLOW' and self.conf >= 0.30:
                self.max_abs_ey_follow = max(self.max_abs_ey_follow, abs(self.e_y))
            self._mark('lane')

    def _obs_cb(self, msg: ObstacleState) -> None:
        with self.lock:
            self.obs_detected = bool(msg.detected)
            self.obs_dist_m = float(msg.dist_m)
            self._mark('obs')

    def _state_cb(self, msg: String) -> None:
        with self.lock:
            self.state = msg.data
            if msg.data == 'FINISHED' and self.finish_wall is None and self.move_start_wall is not None:
                self.finish_wall = time.monotonic()

    def _lane_id_cb(self, msg: Int8) -> None:
        with self.lock:
            self.active_lane = 1 if int(msg.data) >= 0 else -1

    def _dbg_comp_cb(self, msg: CompressedImage) -> None:
        try:
            arr = np.frombuffer(msg.data, dtype=np.uint8)
            bgr = cv2.imdecode(arr, cv2.IMREAD_COLOR)
            if bgr is not None:
                rgb = np.ascontiguousarray(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB))
                with self.lock:
                    self.latest_rgb = rgb
                    self._last_comp_wall = time.monotonic()
        except Exception:
            pass

    def _dbg_raw_cb(self, msg: Image) -> None:
        if (time.monotonic() - self._last_comp_wall) < 1.0:
            return  # Prefer compressed stream over Wi-Fi when available
        try:
            rgb = np.ascontiguousarray(self.bridge.imgmsg_to_cv2(msg, desired_encoding='rgb8'))
            with self.lock:
                self.latest_rgb = rgb
        except Exception:
            pass

    def snapshot(self) -> dict:
        now = time.monotonic()
        with self.lock:
            rates = {}
            for k, dq in self.hz_stamps.items():
                recent = [ts for ts in dq if (now - ts) <= 1.2]
                if len(recent) >= 2 and (recent[-1] - recent[0]) > 1e-3:
                    rates[k] = (len(recent) - 1) / (recent[-1] - recent[0])
                else:
                    rates[k] = 0.0

            run_time = 0.0
            if self.move_start_wall is not None:
                end_t = self.finish_wall if self.finish_wall is not None else now
                run_time = max(0.0, end_t - self.move_start_wall)

            teleop_subs = self._teleop_pub.get_subscription_count() if self._teleop_pub is not None else 0
            return {
                'estop': self._estop_latched,
                'teleop_armed': self._teleop_pub is not None,
                'teleop_subs': teleop_subs,
                'teleop_v': self._teleop_v,
                'teleop_w': self._teleop_w,
                'state': self.state,
                'active_lane': self.active_lane,
                'run_time': run_time,
                'finished': self.finish_wall is not None,
                'run_recorded': self.run_recorded,
                'max_abs_ey_follow': self.max_abs_ey_follow,
                'odom_v': self.odom_v, 'odom_w': self.odom_w,
                'odom_x': self.odom_x, 'odom_y': self.odom_y,
                'unfilt_v': self.unfilt_v, 'unfilt_w': self.unfilt_w,
                'wheel_pos_rad': dict(self.wheel_pos_rad),
                'wheel_vel_radps': dict(self.wheel_vel_radps),
                'ekf_x': self.ekf_x, 'ekf_y': self.ekf_y, 'ekf_yaw': self.ekf_yaw,
                'ekf_v': self.ekf_v, 'ekf_w': self.ekf_w,
                'imu_gz': self.imu_gz, 'imu_ax': self.imu_ax, 'imu_ay': self.imu_ay, 'imu_az': self.imu_az,
                'tof_raw_m': self.tof_raw_m, 'tof_cal_m': self.tof_cal_m,
                'obs_detected': self.obs_detected, 'obs_dist_m': self.obs_dist_m,
                'e_y': self.e_y, 'e_psi': self.e_psi, 'conf': self.conf,
                'rgb': self.latest_rgb,
                'rates': rates,
                'imu_cap_active': self.imu_cap_active,
                'imu_cap_count': len(self.imu_cap_samples),
                'imu_cap_target': self.imu_cap_target,
                'enc_cap_active': self.enc_cap_active,
                'enc_cap_count': len(self.enc_cap_odom),
            }


# ---------------------------------------------------------------------------
# Styling
# ---------------------------------------------------------------------------
HW_DARK_QSS = """
QMainWindow, QWidget {
    background-color: #0b1220;
    color: #e2e8f0;
    font-family: "DejaVu Sans", "Noto Sans Arabic", sans-serif;
    font-size: 9.5pt;
}
QTabWidget::pane {
    border: 1px solid #243247;
    border-radius: 6px;
    background-color: #0f172a;
}
QTabBar::tab {
    background: #172135;
    color: #94a3b8;
    padding: 8px 14px;
    min-width: 195px;
    margin-right: 4px;
    border-top-left-radius: 6px;
    border-top-right-radius: 6px;
}
QTabBar::tab:selected {
    background: #1e3a5f;
    color: #ffffff;
    border-bottom: 2px solid #38bdf8;
}
QGroupBox {
    border: 1px solid #243247;
    border-radius: 8px;
    margin-top: 10px;
    padding: 8px;
    background-color: #111b2e;
    font-weight: bold;
    color: #7dd3fc;
}
QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 6px; }
QPushButton {
    background-color: #1e293b;
    color: #f1f5f9;
    border: 1px solid #334155;
    border-radius: 6px;
    padding: 6px 10px;
    font-weight: 600;
}
QPushButton:hover { background-color: #29384f; border-color: #38bdf8; }
QPushButton:pressed { background-color: #0f172a; }
QPushButton:disabled { color: #64748b; background-color: #141d2e; border-color: #1e293b; }
QPushButton#btnEstop {
    background-color: #dc2626;
    border: 2px solid #fca5a5;
    color: #ffffff;
    font-size: 11.5pt;
    font-weight: bold;
    padding: 8px 18px;
    border-radius: 8px;
}
QPushButton#btnEstop:hover { background-color: #ef4444; }
QPushButton#btnGreen { background-color: #0f766e; border-color: #14b8a6; color: #fff; }
QPushButton#btnGreen:hover { background-color: #0d9488; }
QPushButton#btnWarn { background-color: #b45309; border-color: #f59e0b; color: #fff; }
QPushButton#btnWarn:hover { background-color: #d97706; }
QPushButton#btnDanger { background-color: #991b1b; border-color: #ef4444; color: #fff; }
QPushButton#btnDanger:hover { background-color: #b91c1c; }
QPushButton#btnTeleop { background-color: #1d4ed8; border-color: #60a5fa; color: #fff; font-size: 10.5pt; padding: 12px; }
QPushButton#btnTeleop:hover { background-color: #2563eb; }
QLineEdit, QComboBox, QDoubleSpinBox, QSpinBox {
    background-color: #070d19;
    border: 1px solid #334155;
    border-radius: 5px;
    padding: 4px 6px;
    color: #f8fafc;
}
QPlainTextEdit {
    background-color: #070d19;
    border: 1px solid #1e293b;
    border-radius: 6px;
    color: #cbd5e1;
    font-family: "DejaVu Sans Mono", monospace;
    font-size: 8.3pt;
}
QTableWidget {
    background-color: #070d19;
    border: 1px solid #1e293b;
    gridline-color: #1e293b;
}
QHeaderView::section {
    background-color: #1e293b;
    color: #93c5fd;
    padding: 4px;
    border: 1px solid #0f172a;
    font-weight: bold;
}
QProgressBar {
    border: 1px solid #334155;
    border-radius: 5px;
    background-color: #070d19;
    text-align: center;
    color: #f8fafc;
    font-weight: bold;
}
QProgressBar::chunk { background-color: #10b981; border-radius: 4px; }
"""


# ---------------------------------------------------------------------------
# Main Hardware Studio Window
# ---------------------------------------------------------------------------
class HardwareStudioWindow(QMainWindow):
    log_signal = pyqtSignal(str)
    proc_done_signal = pyqtSignal(int)

    def __init__(self, ros_node: HwRosNode) -> None:
        super().__init__()
        self.ros_node = ros_node
        self.repo_root = _find_repo_root()
        self.cfg_dir = os.path.join(self.repo_root, 'ros2_ws', 'src', 'amr_robot', 'config')
        self.active_proc: Optional[subprocess.Popen] = None
        self._imu_stat_pending: bool = False

        self.setWindowTitle('MCT443s AMR — Remote Hardware Calibration & Control Studio (Pi 4 + ESP32)')
        self.resize(1380, 860)
        self.setStyleSheet(HW_DARK_QSS)

        self._build_ui()
        self.log_signal.connect(self._append_log)
        self.proc_done_signal.connect(self._on_proc_done)

        # Global Spacebar Emergency Stop shortcut
        QShortcut(QKeySequence(Qt.Key_Space), self, activated=self.trigger_estop)

        self.ui_timer = QTimer(self)
        self.ui_timer.timeout.connect(self._refresh_ui)
        self.ui_timer.start(50)

        # Show active laptop DDS config so domain/hotspot mismatches are obvious immediately
        local_ip = _detect_local_ip()
        dom = os.environ.get('ROS_DOMAIN_ID', '0')
        peers = os.environ.get('ROS_STATIC_PEERS', '')
        self._append_log(
            f'[DDS] Laptop IP={local_ip or "unknown"} | ROS_DOMAIN_ID={dom} | '
            f'ROS_STATIC_PEERS={peers or "(multicast)"}'
        )

    def _build_ui(self) -> None:
        root = QWidget()
        self.setCentralWidget(root)
        main_l = QVBoxLayout(root)
        main_l.setContentsMargins(8, 8, 8, 8)
        main_l.setSpacing(6)

        # ===== PERSISTENT TOP SAFETY + PI CONNECTION BAR =====
        top_bar = QFrame()
        top_bar.setStyleSheet('background:#111b2e; border:1px solid #243247; border-radius:8px; padding:5px 8px;')
        tb_l = QHBoxLayout(top_bar)

        self.cmb_exec = QComboBox()
        self.cmb_exec.addItems(['Remote Pi 4 (SSH)', 'Local USB'])
        self.txt_pi_host = QLineEdit('amr@172.20.10.3')
        self.txt_pi_host.setFixedWidth(185)
        self.txt_pi_host.setPlaceholderText('user@pi-ip')
        self.txt_pi_ws = QLineEdit('~/MCT443s-AMR-Project/ros2_ws')
        self.txt_pi_ws.setFixedWidth(255)

        btn_ping = QPushButton('Test SSH')
        btn_ping.clicked.connect(self.test_ssh_connection)
        btn_sync = QPushButton('Sync YAMLs → Pi')
        btn_sync.setObjectName('btnWarn')
        btn_sync.clicked.connect(self.sync_configs_to_pi)

        self.btn_estop = QPushButton('🛑  E-STOP  (SPACE)')
        self.btn_estop.setObjectName('btnEstop')
        self.btn_estop.clicked.connect(self.trigger_estop)

        self.btn_release = QPushButton('Release E-Stop')
        self.btn_release.clicked.connect(self.release_estop)

        tb_l.addWidget(QLabel('Target:'))
        tb_l.addWidget(self.cmb_exec)
        tb_l.addWidget(QLabel('Pi SSH:'))
        tb_l.addWidget(self.txt_pi_host)
        tb_l.addWidget(QLabel('Pi WS:'))
        tb_l.addWidget(self.txt_pi_ws)
        tb_l.addWidget(btn_ping)
        tb_l.addWidget(btn_sync)
        tb_l.addStretch()
        tb_l.addWidget(self.btn_release)
        tb_l.addWidget(self.btn_estop)
        main_l.addWidget(top_bar)

        # ===== LIVE SENSOR HEALTH STRIP =====
        health_bar = QFrame()
        health_bar.setStyleSheet('background:#0f172a; border:1px solid #1e293b; border-radius:6px; padding:3px 8px;')
        hb_l = QHBoxLayout(health_bar)
        self.health_badges: dict[str, QLabel] = {}
        for key, label in [
            ('odom', 'Encoders/Odom'), ('imu', 'IMU'), ('tof', 'ToF'),
            ('lane', 'Camera/Lane'), ('ekf', 'EKF'), ('obs', 'Obstacle'),
        ]:
            lbl = QLabel(f'● {label}: -- Hz')
            lbl.setStyleSheet('color:#64748b; font-weight:bold; font-size:8.6pt; border:none;')
            hb_l.addWidget(lbl)
            self.health_badges[key] = lbl
        hb_l.addStretch()
        self.lbl_estop_state = QLabel('E-STOP: CLEAR')
        self.lbl_estop_state.setStyleSheet('color:#34d399; font-weight:bold; border:none;')
        hb_l.addWidget(self.lbl_estop_state)
        main_l.addWidget(health_bar)

        # ===== MAIN VERTICAL SPLITTER: TABS + LIVE CONSOLE =====
        vsplit = QSplitter(Qt.Vertical)
        self.tabs = QTabWidget()
        self.tabs.tabBar().setFont(QFont('DejaVu Sans', 9, QFont.Bold))
        self.tabs.setElideMode(Qt.ElideNone)
        self.tabs.tabBar().setExpanding(False)
        self.tabs.addTab(self._build_tab_bench(), '1. Bench Test + Teleop')
        self.tabs.addTab(self._build_tab_calib(), '2. 4-Sensor Calibration')
        self.tabs.addTab(self._build_tab_vision(), '3. Hall Lighting + BEV')
        self.tabs.addTab(self._build_tab_autonomy(), '4. Real Track Run')
        vsplit.addWidget(self.tabs)

        # Bottom Console
        gb_log = QGroupBox('Remote Pi 4 / Hardware Console Output')
        log_l = QVBoxLayout(gb_log)
        self.txt_log = QPlainTextEdit()
        self.txt_log.setReadOnly(True)
        self.txt_log.setMaximumBlockCount(600)
        log_l.addWidget(self.txt_log)
        vsplit.addWidget(gb_log)
        vsplit.setSizes([600, 175])
        main_l.addWidget(vsplit, stretch=1)

    # ------------------------------------------------------------------
    # TAB 1: Bench Test & Safe Teleop
    # ------------------------------------------------------------------
    def _build_tab_bench(self) -> QWidget:
        w = QWidget()
        lay = QHBoxLayout(w)

        # Left: Bridge launcher + Teleop pad
        left = QVBoxLayout()
        gb_br = QGroupBox('Hardware Driver Bringup (Bench / Calibration Mode)')
        br_f = QFormLayout(gb_br)
        self.txt_serial = QLineEdit('/dev/ttyUSB0')
        self.chk_apply_imu_bench = QCheckBox('Apply imu_calib.yaml (uncheck during raw IMU calibration)')
        self.chk_apply_imu_bench.setChecked(True)
        self.chk_filter_enc_bench = QCheckBox('Run encoder_filter_node alongside bridge')
        self.chk_filter_enc_bench.setChecked(True)
        self.chk_tof_cal_bench = QCheckBox('Run tof_calib_node (--mode apply) alongside bridge')
        self.chk_tof_cal_bench.setChecked(True)
        row_b = QHBoxLayout()
        btn_start_br = QPushButton('▶ Start ESP32 Bridge')
        btn_start_br.setObjectName('btnGreen')
        btn_start_br.clicked.connect(self.start_bridge_only)
        btn_stop_hw = QPushButton('■ Stop Remote/Local Nodes')
        btn_stop_hw.setObjectName('btnDanger')
        btn_stop_hw.clicked.connect(self.stop_active_process)
        row_b.addWidget(btn_start_br)
        row_b.addWidget(btn_stop_hw)
        br_f.addRow('Serial Port:', self.txt_serial)
        br_f.addRow(self.chk_apply_imu_bench)
        br_f.addRow(self.chk_filter_enc_bench)
        br_f.addRow(self.chk_tof_cal_bench)
        br_f.addRow(row_b)
        left.addWidget(gb_br)

        gb_tel = QGroupBox('Wheels-Lifted Bench Teleop (Hold Button to Move)')
        tel_l = QVBoxLayout(gb_tel)
        self.chk_arm_teleop = QCheckBox('ARM Bench Teleop (creates /cmd_vel publisher — disable before autonomous runs!)')
        self.chk_arm_teleop.setStyleSheet('color:#fbbf24; font-weight:bold;')
        self.chk_arm_teleop.toggled.connect(self._on_teleop_arm_toggled)
        tel_l.addWidget(self.chk_arm_teleop)

        self.chk_latch_teleop = QCheckBox('Latch mode (click to keep moving until ■ STOP or SPACE; unchecked = hold button)')
        self.chk_latch_teleop.setChecked(False)
        tel_l.addWidget(self.chk_latch_teleop)

        spd_row = QHBoxLayout()
        self.spn_tel_v = QDoubleSpinBox()
        self.spn_tel_v.setRange(0.05, 0.50)
        self.spn_tel_v.setSingleStep(0.05)
        self.spn_tel_v.setValue(0.20)
        self.spn_tel_v.setSuffix(' m/s')
        self.spn_tel_w = QDoubleSpinBox()
        self.spn_tel_w.setRange(0.20, 2.00)
        self.spn_tel_w.setSingleStep(0.10)
        self.spn_tel_w.setValue(0.80)
        self.spn_tel_w.setSuffix(' rad/s')
        spd_row.addWidget(QLabel('Linear v:'))
        spd_row.addWidget(self.spn_tel_v)
        spd_row.addWidget(QLabel('Angular ω:'))
        spd_row.addWidget(self.spn_tel_w)
        tel_l.addLayout(spd_row)

        pad = QGridLayout()
        self.teleop_btns: list[QPushButton] = []
        specs = [
            (0, 1, '▲  FORWARD', lambda: self.ros_node.set_teleop_cmd(self.spn_tel_v.value(), 0.0)),
            (1, 0, '↺  LEFT (CCW)', lambda: self.ros_node.set_teleop_cmd(0.0, self.spn_tel_w.value())),
            (1, 1, '■  STOP', lambda: self.ros_node.set_teleop_cmd(0.0, 0.0)),
            (1, 2, '↻  RIGHT (CW)', lambda: self.ros_node.set_teleop_cmd(0.0, -self.spn_tel_w.value())),
            (2, 1, '▼  REVERSE', lambda: self.ros_node.set_teleop_cmd(-self.spn_tel_v.value(), 0.0)),
        ]
        for r, c, lbl, fn in specs:
            b = QPushButton(lbl)
            b.setObjectName('btnDanger' if 'STOP' in lbl else 'btnTeleop')
            b.setEnabled(False)
            b.pressed.connect(fn)
            if 'STOP' not in lbl:
                b.released.connect(lambda: None if self.chk_latch_teleop.isChecked() else self.ros_node.set_teleop_cmd(0.0, 0.0))
            pad.addWidget(b, r, c)
            self.teleop_btns.append(b)
        tel_l.addLayout(pad)

        self.lbl_teleop_status = QLabel('Teleop: DISARMED')
        self.lbl_teleop_status.setStyleSheet('color:#94a3b8; font-weight:bold; font-size:8.6pt; padding-top:4px;')
        tel_l.addWidget(self.lbl_teleop_status)
        left.addWidget(gb_tel)

        # Individual Motor Channel Diagnostics (M1=RL, M2=RR, M3=FL, M4=FR)
        gb_mtest = QGroupBox('Individual Motor Bench Diagnostics (Front = Camera: FL=M3, FR=M4 | Rear: RL=M1, RR=M2)')
        mt_l = QVBoxLayout(gb_mtest)
        lbl_map = QLabel('LEFT = M1 (RL) + M3 (FL)  |  RIGHT = M2 (RR) + M4 (FR)  ·  Safe 600 ms low-speed pulse (wheels lifted!)')
        lbl_map.setStyleSheet('color:#93c5fd; font-size:8.2pt;')
        mt_l.addWidget(lbl_map)
        mt_grid = QGridLayout()
        self.mtest_btns: list[QPushButton] = []
        # Visual 2x2 physical chassis layout (Top=Front/Camera: M3 FL, M4 FR; Bottom=Rear: M1 RL, M2 RR)
        layout_slots = [
            (0, 0, 3, 'M3 · FL (Front-Left)'),
            (0, 1, 4, 'M4 · FR (Front-Right)'),
            (1, 0, 1, 'M1 · RL (Rear-Left)'),
            (1, 1, 2, 'M2 · RR (Rear-Right)'),
        ]
        for r, c, ch, title in layout_slots:
            cell = QHBoxLayout()
            lbl = QLabel(title)
            lbl.setStyleSheet('font-weight:bold; font-size:8.4pt;')
            b_fwd = QPushButton('+Fwd')
            b_rev = QPushButton('-Rev')
            b_fwd.setEnabled(False)
            b_rev.setEnabled(False)
            b_fwd.clicked.connect(lambda _checked=False, ch_num=ch: self._trigger_motor_pulse(ch_num, +16))
            b_rev.clicked.connect(lambda _checked=False, ch_num=ch: self._trigger_motor_pulse(ch_num, -16))
            self.mtest_btns.extend([b_fwd, b_rev])
            cell.addWidget(lbl, 1)
            cell.addWidget(b_fwd)
            cell.addWidget(b_rev)
            mt_grid.addLayout(cell, r, c)
        mt_l.addLayout(mt_grid)
        left.addWidget(gb_mtest)
        left.addStretch()
        lay.addLayout(left, 1)

        # Right: Live Raw Sensor Readouts
        gb_mon = QGroupBox('Live Hardware Sensor Readouts (Verify Polarity + Noise)')
        mg = QGridLayout(gb_mon)
        self.bench_cards: dict[str, QLabel] = {}
        for idx, (k, title) in enumerate([
            ('odom_v', 'Wheel Filtered vx'), ('odom_w', 'Wheel Filtered ωz'),
            ('unfilt_v', 'Unfiltered vx'), ('odom_xy', 'Wheel Odom (x, y)'),
            ('m3_fl', 'M3 · FL (Front-Left) Joint'), ('m4_fr', 'M4 · FR (Front-Right) Joint'),
            ('m1_rl', 'M1 · RL (Rear-Left) Joint'), ('m2_rr', 'M2 · RR (Rear-Right) Joint'),
            ('imu_gz', 'IMU Gyro gz (+CCW)'), ('imu_acc', 'IMU Accel (ax, ay, az)'),
            ('tof_raw', 'ToF Raw (/tof/range_raw)'), ('tof_cal', 'ToF Calibrated (/tof/range)'),
            ('ekf_pose', 'EKF Pose (x, y, ψ)'), ('lane_live', 'Camera Lane (e_y, conf)'),
        ]):
            box = QFrame()
            box.setStyleSheet('background:#070d19; border:1px solid #1e293b; border-radius:6px; padding:6px;')
            bl = QVBoxLayout(box)
            bl.setContentsMargins(6, 4, 6, 4)
            t = QLabel(title)
            t.setStyleSheet('font-size:8pt; color:#94a3b8; border:none;')
            v = QLabel('--')
            v.setStyleSheet('font-size:10.5pt; font-weight:bold; color:#f8fafc; border:none;')
            bl.addWidget(t)
            bl.addWidget(v)
            mg.addWidget(box, idx // 2, idx % 2)
            self.bench_cards[k] = v
        lay.addWidget(gb_mon, 1)
        return w

    # ------------------------------------------------------------------
    # TAB 2: 4-Sensor Calibration Wizards
    # ------------------------------------------------------------------
    def _build_tab_calib(self) -> QWidget:
        w = QWidget()
        grid = QGridLayout(w)

        # 1. IMU Calibration
        gb_imu = QGroupBox('1. MPU6050 IMU Calibration (imu_calib.yaml)')
        il = QVBoxLayout(gb_imu)
        il.addWidget(QLabel('Step A: Keep robot completely still. Step B: Rotate 360° CCW smoothly.'))
        row_i1 = QHBoxLayout()
        self.spn_imu_n = QSpinBox()
        self.spn_imu_n.setRange(100, 2000)
        self.spn_imu_n.setValue(500)
        btn_imu_stat = QPushButton('▶ Capture Stationary Bias')
        btn_imu_stat.setObjectName('btnGreen')
        btn_imu_stat.clicked.connect(self.start_imu_stationary)
        row_i1.addWidget(QLabel('Samples:'))
        row_i1.addWidget(self.spn_imu_n)
        row_i1.addWidget(btn_imu_stat, 1)
        il.addLayout(row_i1)

        self.prog_imu = QProgressBar()
        self.prog_imu.setValue(0)
        il.addWidget(self.prog_imu)

        row_i2 = QHBoxLayout()
        self.spn_imu_deg = QDoubleSpinBox()
        self.spn_imu_deg.setRange(-720.0, 720.0)
        self.spn_imu_deg.setValue(360.0)
        self.spn_imu_deg.setSuffix(' °')
        self.btn_imu_z_start = QPushButton('▶ Start 360° Z-Scale')
        self.btn_imu_z_start.clicked.connect(self.start_imu_zscale)
        self.btn_imu_z_stop = QPushButton('■ Stop + Save Z-Scale')
        self.btn_imu_z_stop.setEnabled(False)
        self.btn_imu_z_stop.clicked.connect(self.finish_imu_zscale)
        row_i2.addWidget(self.spn_imu_deg)
        row_i2.addWidget(self.btn_imu_z_start)
        row_i2.addWidget(self.btn_imu_z_stop)
        il.addLayout(row_i2)
        self.lbl_imu_res = QLabel('Status: Ready (apply_imu_calib:=false recommended during raw capture)')
        self.lbl_imu_res.setWordWrap(True)
        self.lbl_imu_res.setStyleSheet('color:#93c5fd; font-size:8.6pt;')
        il.addWidget(self.lbl_imu_res)
        grid.addWidget(gb_imu, 0, 0)

        # 2. 4WD Wheel Encoder Calibration
        gb_enc = QGroupBox('2. 4WD Wheel Encoders Calibration (encoder_calib.yaml)')
        el = QVBoxLayout(gb_enc)
        el.addWidget(QLabel('Step A: Push/drive exact straight distance (r_eff). Step B: Rotate 360° in place (4WD b_eff).'))
        row_e1 = QHBoxLayout()
        self.spn_enc_dist = QDoubleSpinBox()
        self.spn_enc_dist.setRange(0.5, 10.0)
        self.spn_enc_dist.setValue(2.0)
        self.spn_enc_dist.setSuffix(' m')
        self.btn_enc_str_start = QPushButton('▶ Start Straight')
        self.btn_enc_str_start.setObjectName('btnGreen')
        self.btn_enc_str_start.clicked.connect(self.start_enc_straight)
        self.btn_enc_str_stop = QPushButton('■ Stop + Save r_eff')
        self.btn_enc_str_stop.setEnabled(False)
        self.btn_enc_str_stop.clicked.connect(self.finish_enc_straight)
        row_e1.addWidget(self.spn_enc_dist)
        row_e1.addWidget(self.btn_enc_str_start)
        row_e1.addWidget(self.btn_enc_str_stop)
        el.addLayout(row_e1)

        row_e2 = QHBoxLayout()
        self.spn_enc_deg = QDoubleSpinBox()
        self.spn_enc_deg.setRange(-720.0, 720.0)
        self.spn_enc_deg.setValue(360.0)
        self.spn_enc_deg.setSuffix(' °')
        self.btn_enc_rot_start = QPushButton('▶ Start 360° Skid Turn')
        self.btn_enc_rot_start.clicked.connect(self.start_enc_rotate)
        self.btn_enc_rot_stop = QPushButton('■ Stop + Save b_eff')
        self.btn_enc_rot_stop.setEnabled(False)
        self.btn_enc_rot_stop.clicked.connect(self.finish_enc_rotate)
        row_e2.addWidget(self.spn_enc_deg)
        row_e2.addWidget(self.btn_enc_rot_start)
        row_e2.addWidget(self.btn_enc_rot_stop)
        el.addLayout(row_e2)

        self.lbl_enc_res = QLabel('Status: Waiting for physical floor calibration')
        self.lbl_enc_res.setWordWrap(True)
        self.lbl_enc_res.setStyleSheet('color:#93c5fd; font-size:8.6pt;')
        el.addWidget(self.lbl_enc_res)
        grid.addWidget(gb_enc, 0, 1)

        # 3. ToF VL53L0X Quick Verification & Full Calibration
        gb_tof = QGroupBox('3. VL53L0X ToF Verification + Multi-Point Calibration (tof_calib.yaml)')
        tl = QVBoxLayout(gb_tof)
        tl.addWidget(QLabel('Current tof_calib.yaml: CALIBRATED (offset = -26.6 mm, 47.9% RMSE drop). Quick spot-check:'))
        row_t1 = QHBoxLayout()
        self.spn_tof_ref = QDoubleSpinBox()
        self.spn_tof_ref.setRange(0.05, 1.50)
        self.spn_tof_ref.setSingleStep(0.05)
        self.spn_tof_ref.setValue(0.50)
        self.spn_tof_ref.setSuffix(' m')
        btn_tof_check = QPushButton('Measure Live Error vs Ref')
        btn_tof_check.clicked.connect(self.check_tof_spot)
        row_t1.addWidget(QLabel('True Target Dist:'))
        row_t1.addWidget(self.spn_tof_ref)
        row_t1.addWidget(btn_tof_check)
        tl.addLayout(row_t1)

        self.lbl_tof_spot = QLabel('Live Raw: -- m  |  Calibrated: -- m  |  Error: -- mm')
        self.lbl_tof_spot.setStyleSheet('color:#34d399; font-weight:bold;')
        tl.addWidget(self.lbl_tof_spot)

        row_t2 = QHBoxLayout()
        btn_tof_term_cal = QPushButton('Open Interactive Multi-Point Calib Terminal')
        btn_tof_term_cal.clicked.connect(lambda: self.open_tof_terminal('calibrate'))
        btn_tof_term_val = QPushButton('Open Independent Validation Terminal')
        btn_tof_term_val.clicked.connect(lambda: self.open_tof_terminal('validate'))
        row_t2.addWidget(btn_tof_term_cal)
        row_t2.addWidget(btn_tof_term_val)
        tl.addLayout(row_t2)
        grid.addWidget(gb_tof, 1, 0)

        # 4. Sync & Config Summary
        gb_sync = QGroupBox('4. Calibration Config Sync (Laptop ↔ Raspberry Pi 4)')
        sl = QVBoxLayout(gb_sync)
        lbl_sync_desc = QLabel(
            'After calibrating IMU, Encoders, ToF, or Hall Camera Lighting, click below to copy '
            'updated YAML configs straight to the Raspberry Pi 4 (no rebuild needed with --symlink-install):'
        )
        lbl_sync_desc.setWordWrap(True)
        sl.addWidget(lbl_sync_desc)
        btn_sync_big = QPushButton('📤  Sync All Config YAMLs to Raspberry Pi 4 (scp)')
        btn_sync_big.setObjectName('btnWarn')
        btn_sync_big.clicked.connect(self.sync_configs_to_pi)
        btn_pull_big = QPushButton('📥  Pull Config YAMLs from Raspberry Pi 4 (scp)')
        btn_pull_big.clicked.connect(self.pull_configs_from_pi)
        sl.addWidget(btn_sync_big)
        sl.addWidget(btn_pull_big)
        grid.addWidget(gb_sync, 1, 1)

        return w

    # ------------------------------------------------------------------
    # TAB 3: Hall Lighting & Camera BEV Tuner
    # ------------------------------------------------------------------
    def _build_tab_vision(self) -> QWidget:
        w = QWidget()
        lay = QHBoxLayout(w)

        # Left: Live compressed BEV video feed
        gb_vid = QGroupBox('Live Wi-Fi Compressed BEV Stream (/perception/debug_image/compressed)')
        vl = QVBoxLayout(gb_vid)
        self.lbl_video = QLabel('Waiting for /perception/debug_image/compressed from Raspberry Pi 4...')
        self.lbl_video.setAlignment(Qt.AlignCenter)
        self.lbl_video.setMinimumSize(560, 320)
        self.lbl_video.setStyleSheet('background:#070d19; border:1px solid #1e293b; border-radius:6px; color:#64748b;')
        vl.addWidget(self.lbl_video, 1)
        self.chk_vid = QCheckBox('Enable Live Video Stream (uncheck during competition race for zero Wi-Fi load)')
        self.chk_vid.setChecked(True)
        self.chk_vid.toggled.connect(self.ros_node.set_video_enabled)
        vl.addWidget(self.chk_vid)
        lay.addWidget(gb_vid, 3)

        # Right: 30-second lighting sliders + Save YAML
        gb_tun = QGroupBox('30-Second Competition-Day Lighting Tuner (lane_vision.yaml)')
        tf = QFormLayout(gb_tun)
        vis_cfg = _load_yaml(os.path.join(self.cfg_dir, 'lane_vision.yaml')).get('lane_node', {}).get('ros__parameters', {})

        self.spn_v_gray = QSpinBox()
        self.spn_v_gray.setRange(30, 190)
        self.spn_v_gray.setValue(int(vis_cfg.get('max_tape_gray', 95)))

        self.spn_v_c = QDoubleSpinBox()
        self.spn_v_c.setRange(4.0, 40.0)
        self.spn_v_c.setValue(float(vis_cfg.get('adaptive_c', 18.0)))

        self.spn_v_chroma = QSpinBox()
        self.spn_v_chroma.setRange(10, 90)
        self.spn_v_chroma.setValue(int(vis_cfg.get('max_tape_chroma', 35)))

        self.spn_v_tilt = QDoubleSpinBox()
        self.spn_v_tilt.setRange(0.0, 60.0)
        self.spn_v_tilt.setValue(float(vis_cfg.get('camera_tilt_deg', 30.0)))
        self.spn_v_tilt.setSuffix(' °')

        self.spn_v_xmin = QDoubleSpinBox()
        self.spn_v_xmin.setRange(0.15, 0.80)
        self.spn_v_xmin.setSingleStep(0.02)
        self.spn_v_xmin.setValue(float(vis_cfg.get('bev_x_min_m', 0.27)))

        self.spn_v_xmax = QDoubleSpinBox()
        self.spn_v_xmax.setRange(0.80, 2.50)
        self.spn_v_xmax.setSingleStep(0.05)
        self.spn_v_xmax.setValue(float(vis_cfg.get('bev_x_max_m', 1.47)))

        btn_apply_live = QPushButton('⚡ Apply Live to /lane_node (No Restart)')
        btn_apply_live.setObjectName('btnGreen')
        btn_apply_live.clicked.connect(self.apply_vision_live)

        btn_save_yaml = QPushButton('💾 Save to lane_vision.yaml + Sync to Pi')
        btn_save_yaml.setObjectName('btnWarn')
        btn_save_yaml.clicked.connect(self.save_vision_yaml)

        self.lbl_vis_metrics = QLabel('e_y: -- cm  |  e_psi: --°  |  conf: --%')
        self.lbl_vis_metrics.setStyleSheet('font-weight:bold; color:#38bdf8; padding:6px 0;')

        tf.addRow('max_tape_gray:', self.spn_v_gray)
        tf.addRow('adaptive_c:', self.spn_v_c)
        tf.addRow('max_tape_chroma:', self.spn_v_chroma)
        tf.addRow('camera_tilt_deg:', self.spn_v_tilt)
        tf.addRow('bev_x_min_m:', self.spn_v_xmin)
        tf.addRow('bev_x_max_m:', self.spn_v_xmax)
        tf.addRow(self.lbl_vis_metrics)
        tf.addRow(btn_apply_live)
        tf.addRow(btn_save_yaml)
        lay.addWidget(gb_tun, 2)
        return w

    # ------------------------------------------------------------------
    # TAB 4: Real Track Autonomy Control (real.launch.py)
    # ------------------------------------------------------------------
    def _build_tab_autonomy(self) -> QWidget:
        w = QWidget()
        lay = QHBoxLayout(w)

        # Left: Launch Settings
        gb_run = QGroupBox('Real Robot Autonomy Launch (real.launch.py)')
        rf = QFormLayout(gb_run)
        self.cmb_hw_task = QComboBox()
        self.cmb_hw_task.addItems(['Task 1 (Single Lane — E-Stop on Obs)', 'Task 2 (Two-Lane Obstacle Switching)'])
        self.cmb_hw_task.currentIndexChanged.connect(self._on_hw_task_changed)
        self.cmb_hw_mode = QComboBox()
        self.cmb_hw_mode.addItems(['safe', 'fast'])
        self.spn_hw_det = QDoubleSpinBox()
        self.spn_hw_det.setRange(0.30, 1.30)
        self.spn_hw_det.setSingleStep(0.05)
        self.spn_hw_det.setValue(0.60)
        self.spn_hw_det.setSuffix(' m')
        self.spn_hw_clr = QDoubleSpinBox()
        self.spn_hw_clr.setRange(0.40, 1.50)
        self.spn_hw_clr.setSingleStep(0.05)
        self.spn_hw_clr.setValue(0.80)
        self.spn_hw_clr.setSuffix(' m')

        self.chk_hw_ekf = QCheckBox('Enable EKF')
        self.chk_hw_ekf.setChecked(True)
        self.chk_hw_cam = QCheckBox('Enable OV5647 CSI Camera')
        self.chk_hw_cam.setChecked(True)
        self.chk_hw_tof_cal = QCheckBox('Enable tof_calib_node (--mode apply)')
        self.chk_hw_tof_cal.setChecked(True)
        self.chk_hw_enc_flt = QCheckBox('Enable encoder_filter_node (spike guard)')
        self.chk_hw_enc_flt.setChecked(True)

        row_go = QHBoxLayout()
        btn_go = QPushButton('▶ LAUNCH REAL TRACK RUN')
        btn_go.setObjectName('btnGreen')
        btn_go.clicked.connect(self.launch_real_autonomy)
        btn_halt = QPushButton('■ Stop Run')
        btn_halt.setObjectName('btnDanger')
        btn_halt.clicked.connect(self.stop_active_process)
        row_go.addWidget(btn_go, 2)
        row_go.addWidget(btn_halt, 1)

        rf.addRow('Task:', self.cmb_hw_task)
        rf.addRow('Speed Mode:', self.cmb_hw_mode)
        rf.addRow('ToF Detect Dist:', self.spn_hw_det)
        rf.addRow('ToF Clear Dist:', self.spn_hw_clr)
        rf.addRow(self.chk_hw_ekf)
        rf.addRow(self.chk_hw_cam)
        rf.addRow(self.chk_hw_tof_cal)
        rf.addRow(self.chk_hw_enc_flt)
        rf.addRow(row_go)
        lay.addWidget(gb_run, 1)

        # Right: Live FSM + Timer + 3-Run Hardware Scorecard
        right = QVBoxLayout()
        self.lbl_fsm = QLabel('FSM STATE: IDLE')
        self.lbl_fsm.setAlignment(Qt.AlignCenter)
        self.lbl_fsm.setMinimumHeight(46)
        self.lbl_fsm.setStyleSheet(
            'background:#1e293b; color:#e2e8f0; border:2px solid #475569; '
            'border-radius:8px; font-size:13pt; font-weight:bold;'
        )
        right.addWidget(self.lbl_fsm)

        self.prog_hw = QProgressBar()
        self.prog_hw.setRange(0, 1000)
        self.prog_hw.setFormat('Track Progress: 0.00 m / 10.00 m')
        right.addWidget(self.prog_hw)

        self.lbl_hw_summary = QLabel('Run Time: 0.00 s  |  Active Lane: RIGHT (+1)  |  EKF v: 0.00 m/s  |  ToF: -- m')
        self.lbl_hw_summary.setStyleSheet('font-size:10pt; font-weight:bold; color:#38bdf8; padding:4px;')
        right.addWidget(self.lbl_hw_summary)

        gb_sc = QGroupBox('Real Track 3-Run Competition Scorecard (Sec. 7.3)')
        scl = QVBoxLayout(gb_sc)
        self.tbl_hw_runs = QTableWidget(0, 5)
        self.tbl_hw_runs.setHorizontalHeaderLabels(['Task', 'Mode', 'Time [s]', 'End X', 'Max |ey|'])
        self.tbl_hw_runs.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.tbl_hw_runs.verticalHeader().setVisible(False)
        scl.addWidget(self.tbl_hw_runs)
        btn_clr = QPushButton('Clear Scorecard')
        btn_clr.clicked.connect(lambda: self.tbl_hw_runs.setRowCount(0))
        scl.addWidget(btn_clr)
        right.addWidget(gb_sc, 1)

        lay.addLayout(right, 1)
        return w

    # ------------------------------------------------------------------
    # Safety, SSH & Process Execution Helpers
    # ------------------------------------------------------------------
    def _on_teleop_arm_toggled(self, armed: bool) -> None:
        self.ros_node.set_teleop_armed(armed)
        for b in self.teleop_btns:
            b.setEnabled(armed)
        for b in self.mtest_btns:
            b.setEnabled(armed)
        self._append_log('[Teleop] ' + ('ARMED (/cmd_vel + bench motor test active — lift wheels!)' if armed else 'DISARMED (/cmd_vel released)'))

    def _trigger_motor_pulse(self, channel: int, cmd: int) -> None:
        if not self.chk_arm_teleop.isChecked():
            return
        self.ros_node.send_motor_test_pulse(channel, cmd, duration_ms=600, apply_sign=True)
        self._append_log(f'[Motor Test] M{channel} pulse cmd={cmd:+d} for 600 ms (signed)')

    def trigger_estop(self) -> None:
        self.ros_node.publish_estop(True)
        self._append_log('[E-STOP] LATCHED TRUE -> /estop=true sent (all 4 motors hard-braked!)')

    def release_estop(self) -> None:
        self.ros_node.publish_estop(False)
        self._append_log('[E-STOP] Released (/estop=false).')

    def _on_hw_task_changed(self, idx: int) -> None:
        if idx == 1:  # Task 2
            self.spn_hw_det.setValue(0.85)
            self.spn_hw_clr.setValue(1.00)
        else:
            self.spn_hw_det.setValue(0.60)
            self.spn_hw_clr.setValue(0.80)

    def _run_shell_cmd(self, ros_cmd: str) -> None:
        if self.active_proc is not None and self.active_proc.poll() is None:
            self._append_log('[HW] Stop the running process before starting a new one.')
            return

        is_remote = self.cmb_exec.currentIndex() == 0
        if is_remote:
            host = self.txt_pi_host.text().strip()
            ws = self.txt_pi_ws.text().strip()
            dds_env = _build_remote_dds_exports(host)
            remote_sh = f'{dds_env} && source /opt/ros/jazzy/setup.bash && source {ws}/install/setup.bash && {ros_cmd}'
            cmd = ['ssh', '-tt', '-o', 'ConnectTimeout=5', '-o', 'StrictHostKeyChecking=accept-new',
                   host, f'bash -lc {shlex.quote(remote_sh)}']
        else:
            local_sh = (
                f'source /opt/ros/jazzy/setup.bash && '
                f'source "{self.repo_root}/ros2_ws/install/setup.bash" && {ros_cmd}'
            )
            cmd = ['bash', '-lc', local_sh]

        self._append_log('>>> ' + ('[Pi SSH] ' if is_remote else '[Local] ') + ros_cmd)
        try:
            self.active_proc = subprocess.Popen(
                cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                text=True, bufsize=1, preexec_fn=os.setsid,
            )
        except Exception as exc:
            self._append_log(f'[ERROR] Launch failed: {exc}')
            self.active_proc = None
            return

        threading.Thread(target=self._stream_proc, args=(self.active_proc,), daemon=True).start()

    def _stream_proc(self, proc: subprocess.Popen) -> None:
        if proc.stdout is not None:
            for line in proc.stdout:
                self.log_signal.emit(line.rstrip('\n'))
        rc = proc.wait()
        self.proc_done_signal.emit(rc)

    def _on_proc_done(self, rc: int) -> None:
        self.active_proc = None
        self._append_log(f'[HW] Process exited (code={rc}).')

    def stop_active_process(self) -> None:
        self.ros_node.publish_estop(True)
        proc = self.active_proc
        if proc is not None and proc.poll() is None:
            self._append_log('[HW] Stopping active launch process (SIGINT)...')
            def _kill():
                try:
                    os.killpg(os.getpgid(proc.pid), signal.SIGINT)
                    proc.wait(timeout=3.0)
                except Exception:
                    try:
                        os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
                    except Exception:
                        pass
            threading.Thread(target=_kill, daemon=True).start()

    def start_bridge_only(self) -> None:
        self.ros_node.publish_estop(False)
        port = self.txt_serial.text().strip()
        apply_imu = 'true' if self.chk_apply_imu_bench.isChecked() else 'false'
        use_enc = self.chk_filter_enc_bench.isChecked()
        use_tof = self.chk_tof_cal_bench.isChecked()

        odom_arg = ' -p odom_topic:=/wheel/odom_unfiltered' if use_enc else ''
        bridge_cmd = f'ros2 run amr_robot esp32_bridge_node --ros-args -p serial_port:={port} -p apply_imu_calib:={apply_imu}{odom_arg}'

        is_remote = self.cmb_exec.currentIndex() == 0
        ws_path = self.txt_pi_ws.text().strip() if is_remote else os.path.join(self.repo_root, 'ros2_ws')
        tof_yaml = f'{ws_path}/src/amr_robot/config/tof_calib.yaml'

        bg_cmds: list[str] = []
        if use_enc:
            bg_cmds.append(
                'ros2 run amr_robot encoder_filter_node --mode filter '
                '--input-topic /wheel/odom_unfiltered --output-topic /wheel/odom_raw'
            )
        if use_tof:
            bg_cmds.append(f'ros2 run amr_robot tof_calib_node --mode apply --yaml {tof_yaml}')

        if bg_cmds:
            joined = ' & '.join(bg_cmds)
            cmd = f"trap 'kill 0' INT TERM EXIT; {joined} & {bridge_cmd}"
        else:
            cmd = bridge_cmd
        self._run_shell_cmd(cmd)

    def launch_real_autonomy(self) -> None:
        # Safety: automatically disarm bench teleop so control_node sees strictly 1 /cmd_vel publisher!
        if self.chk_arm_teleop.isChecked():
            self.chk_arm_teleop.setChecked(False)
        self.ros_node.publish_estop(False)
        self.ros_node.reset_run_stats()

        enable_sw = 'true' if self.cmb_hw_task.currentIndex() == 1 else 'false'
        cmd = (
            f'ros2 launch amr_robot real.launch.py '
            f'mode:={self.cmb_hw_mode.currentText()} '
            f'enable_lane_switch:={enable_sw} '
            f'enable_ekf:={"true" if self.chk_hw_ekf.isChecked() else "false"} '
            f'enable_camera:={"true" if self.chk_hw_cam.isChecked() else "false"} '
            f'enable_tof_calib:={"true" if self.chk_hw_tof_cal.isChecked() else "false"} '
            f'enable_encoder_filter:={"true" if self.chk_hw_enc_flt.isChecked() else "false"} '
            f'obstacle_detect_dist_m:={self.spn_hw_det.value():.2f} '
            f'obstacle_clear_dist_m:={self.spn_hw_clr.value():.2f} '
            f'serial_port:={self.txt_serial.text().strip()} '
            f'camera_tilt_deg:={self.spn_v_tilt.value():.1f}'
        )
        self._run_shell_cmd(cmd)

    def test_ssh_connection(self) -> None:
        host = self.txt_pi_host.text().strip()
        self._append_log(f'[SSH] Testing connection to {host}...')
        def _t():
            r = subprocess.run(
                ['ssh', '-o', 'ConnectTimeout=4', '-o', 'BatchMode=yes',
                 '-o', 'StrictHostKeyChecking=accept-new', host, 'hostname && uname -m'],
                capture_output=True, text=True,
            )
            if r.returncode == 0:
                self.log_signal.emit(f'[SSH] Connected OK: {r.stdout.strip().replace(chr(10), " / ")}')
            else:
                err = r.stderr.strip()
                self.log_signal.emit(f'[SSH] Failed ({r.returncode}): {err}')
                if 'agent refused operation' in err or 'Permission denied (publickey' in err:
                    self.log_signal.emit(
                        '[SSH] Hint: Your SSH key is locked by a passphrase. In a terminal run '
                        '`ssh-add ~/.ssh/id_ed25519` (unlock for this session) or '
                        '`ssh-keygen -p -f ~/.ssh/id_ed25519` (set empty passphrase for permanent passwordless SSH).'
                    )
        threading.Thread(target=_t, daemon=True).start()

    def sync_configs_to_pi(self) -> None:
        host = self.txt_pi_host.text().strip()
        ws = self.txt_pi_ws.text().strip()
        dest = f'{host}:{ws}/src/amr_robot/config/'
        files = [
            os.path.join(self.cfg_dir, f)
            for f in ('imu_calib.yaml', 'tof_calib.yaml', 'encoder_calib.yaml', 'lane_vision.yaml', 'safe_mode.yaml', 'fast_mode.yaml')
            if os.path.isfile(os.path.join(self.cfg_dir, f))
        ]
        self._append_log(f'[Sync] Pushing {len(files)} YAML configs -> {dest}')
        def _s():
            r = subprocess.run(['scp', '-o', 'ConnectTimeout=5', '-o', 'StrictHostKeyChecking=accept-new', *files, dest], capture_output=True, text=True)
            if r.returncode == 0:
                self.log_signal.emit('[Sync] All YAML configs synced to Raspberry Pi 4!')
            else:
                self.log_signal.emit(f'[Sync] Error: {r.stderr.strip()}')
        threading.Thread(target=_s, daemon=True).start()

    def pull_configs_from_pi(self) -> None:
        host = self.txt_pi_host.text().strip()
        ws = self.txt_pi_ws.text().strip()
        src = f'{host}:{ws}/src/amr_robot/config/*.yaml'
        self._append_log(f'[Sync] Pulling YAML configs from {src} -> {self.cfg_dir}')
        def _p():
            r = subprocess.run(['scp', '-o', 'ConnectTimeout=5', '-o', 'StrictHostKeyChecking=accept-new', src, self.cfg_dir + '/'], capture_output=True, text=True)
            if r.returncode == 0:
                self.log_signal.emit('[Sync] Pulled YAML configs from Raspberry Pi 4!')
            else:
                self.log_signal.emit(f'[Sync] Error: {r.stderr.strip()}')
        threading.Thread(target=_p, daemon=True).start()

    # ------------------------------------------------------------------
    # Calibration Wizards Logic
    # ------------------------------------------------------------------
    def start_imu_stationary(self) -> None:
        n = self.spn_imu_n.value()
        self.prog_imu.setMaximum(n)
        self.prog_imu.setValue(0)
        self._imu_stat_pending = True
        self.ros_node.start_imu_capture(fixed_samples=n)
        self.lbl_imu_res.setText(f'Collecting {n} stationary IMU samples... Keep robot completely still!')
        self._append_log(f'[IMU Calib] Started stationary capture ({n} samples)...')

    def _finish_imu_stationary(self) -> None:
        self._imu_stat_pending = False
        data = self.ros_node.stop_imu_capture()
        if len(data) < 20:
            self.lbl_imu_res.setText('Failed: too few IMU samples.')
            return
        gxs, gys, gzs = [s[1] for s in data], [s[2] for s in data], [s[3] for s in data]
        axs, ays, azs = [s[4] for s in data], [s[5] for s in data], [s[6] for s in data]
        gb = [round(statistics.mean(v), 8) for v in (gxs, gys, gzs)]
        gv = [round(statistics.variance(v), 10) for v in (gxs, gys, gzs)]
        av = [round(statistics.variance(v), 10) for v in (axs, ays, azs)]

        yaml_path = os.path.join(self.cfg_dir, 'imu_calib.yaml')
        doc = _load_yaml(yaml_path)
        doc['status'] = 'CALIBRATED_GYRO_STATIONARY'
        doc['gyro_bias'] = gb
        doc['angular_velocity_covariance_diag'] = gv
        doc['linear_acceleration_covariance_diag'] = av
        doc['calibrated_at_utc'] = datetime.datetime.now(datetime.timezone.utc).isoformat()
        _save_yaml(yaml_path, doc)

        msg = f'Saved gyro_bias={gb} | std_z={math.sqrt(gv[2]):.5f} rad/s -> imu_calib.yaml'
        self.lbl_imu_res.setText(msg)
        self._append_log('[IMU Calib] ' + msg)

    def start_imu_zscale(self) -> None:
        self.ros_node.start_imu_capture(fixed_samples=0)
        self.btn_imu_z_start.setEnabled(False)
        self.btn_imu_z_stop.setEnabled(True)
        self.lbl_imu_res.setText(f'Recording IMU gz... Rotate robot smoothly by {self.spn_imu_deg.value():+.1f}°, then click Stop.')

    def finish_imu_zscale(self) -> None:
        self.btn_imu_z_start.setEnabled(True)
        self.btn_imu_z_stop.setEnabled(False)
        data = self.ros_node.stop_imu_capture()
        if len(data) < 5:
            self.lbl_imu_res.setText('Error: too few IMU samples during rotation.')
            return
        yaml_path = os.path.join(self.cfg_dir, 'imu_calib.yaml')
        doc = _load_yaml(yaml_path)
        gb = doc.get('gyro_bias', [0.0, 0.0, 0.0])
        bias_z = float(gb[2]) if isinstance(gb, list) and len(gb) == 3 else 0.0
        integ = 0.0
        for i in range(len(data) - 1):
            dt = data[i + 1][0] - data[i][0]
            if 0.0 < dt < 0.5:
                integ += 0.5 * ((data[i][3] - bias_z) + (data[i + 1][3] - bias_z)) * dt
        if abs(integ) < 0.05:
            self.lbl_imu_res.setText('Error: integrated rotation near zero.')
            return
        target_rad = math.radians(self.spn_imu_deg.value())
        scale = round(target_rad / integ, 6)
        doc['gyro_z_scale'] = scale
        _save_yaml(yaml_path, doc)
        msg = f'Measured {math.degrees(integ):+.2f}° vs {self.spn_imu_deg.value():+.1f}° -> Saved gyro_z_scale={scale}'
        self.lbl_imu_res.setText(msg)
        self._append_log('[IMU Calib] ' + msg)

    def start_enc_straight(self) -> None:
        self.ros_node.start_enc_capture()
        self.btn_enc_str_start.setEnabled(False)
        self.btn_enc_str_stop.setEnabled(True)
        self.lbl_enc_res.setText(f'Recording encoders... Move robot straight by {self.spn_enc_dist.value():.2f} m, then click Stop.')

    def finish_enc_straight(self) -> None:
        self.btn_enc_str_start.setEnabled(True)
        self.btn_enc_str_stop.setEnabled(False)
        odom_pts, _ = self.ros_node.stop_enc_capture()
        if len(odom_pts) < 5:
            self.lbl_enc_res.setText('Error: too few wheel odometry samples.')
            return
        meas = 0.0
        for i in range(len(odom_pts) - 1):
            dt = odom_pts[i + 1][0] - odom_pts[i][0]
            if 0.0 < dt < 0.5:
                meas += 0.5 * (odom_pts[i][1] + odom_pts[i + 1][1]) * dt
        if abs(meas) < 0.05:
            self.lbl_enc_res.setText(f'Error: measured distance too small ({meas:.3f} m).')
            return
        true_d = self.spn_enc_dist.value()
        yaml_path = os.path.join(self.cfg_dir, 'encoder_calib.yaml')
        doc = _load_yaml(yaml_path)
        ec = doc.setdefault('encoder_calibration', {})
        nom_r = float(ec.get('nominal_wheel_radius_m') or 0.0420)
        prev_rl = ec.get('effective_wheel_radius_left_m')
        prev_rr = ec.get('effective_wheel_radius_right_m')
        active_r = 0.5 * (float(prev_rl) + float(prev_rr)) if (prev_rl and prev_rr) else nom_r
        eff_r = round(active_r * (true_d / meas), 6)
        ec['effective_wheel_radius_left_m'] = eff_r
        ec['effective_wheel_radius_right_m'] = eff_r
        doc['status'] = 'CALIBRATED_STRAIGHT'
        _save_yaml(yaml_path, doc)
        msg = f'Measured {meas:.4f} m vs {true_d:.3f} m (active_r={active_r:.5f}) -> Saved effective_wheel_radius={eff_r:.6f} m'
        self.lbl_enc_res.setText(msg)
        self._append_log('[Encoder Calib] ' + msg)

    def start_enc_rotate(self) -> None:
        self.ros_node.start_enc_capture()
        self.btn_enc_rot_start.setEnabled(False)
        self.btn_enc_rot_stop.setEnabled(True)
        self.lbl_enc_res.setText(f'Recording encoders + IMU... Rotate robot in place by {self.spn_enc_deg.value():+.1f}°, then Stop.')

    def finish_enc_rotate(self) -> None:
        self.btn_enc_rot_start.setEnabled(True)
        self.btn_enc_rot_stop.setEnabled(False)
        odom_pts, imu_pts = self.ros_node.stop_enc_capture()
        if len(odom_pts) < 5:
            self.lbl_enc_res.setText('Error: too few wheel odometry samples.')
            return
        odom_yaw = sum(
            0.5 * (odom_pts[i][2] + odom_pts[i + 1][2]) * (odom_pts[i + 1][0] - odom_pts[i][0])
            for i in range(len(odom_pts) - 1) if 0.0 < (odom_pts[i + 1][0] - odom_pts[i][0]) < 0.5
        )
        imu_yaw = sum(
            0.5 * (imu_pts[i][1] + imu_pts[i + 1][1]) * (imu_pts[i + 1][0] - imu_pts[i][0])
            for i in range(len(imu_pts) - 1) if 0.0 < (imu_pts[i + 1][0] - imu_pts[i][0]) < 0.5
        )
        if abs(odom_yaw) < 0.1:
            self.lbl_enc_res.setText('Error: measured encoder rotation near zero.')
            return
        true_rad = math.radians(self.spn_enc_deg.value())
        ratio = abs(odom_yaw / true_rad)
        yaml_path = os.path.join(self.cfg_dir, 'encoder_calib.yaml')
        doc = _load_yaml(yaml_path)
        ec = doc.setdefault('encoder_calibration', {})
        nom_b = float(ec.get('nominal_wheel_separation_m') or 0.2570)
        active_b = float(ec['effective_wheel_separation_m']) if ec.get('effective_wheel_separation_m') else nom_b
        eff_b = round(active_b * ratio, 6)
        eb = eff_b / nom_b
        ec['effective_wheel_separation_m'] = eff_b
        ec['track_width_scale_Eb'] = round(eb, 6)
        doc['status'] = 'CALIBRATED'
        _save_yaml(yaml_path, doc)
        msg = (
            f'Odom={math.degrees(odom_yaw):+.1f}°, IMU={math.degrees(imu_yaw):+.1f}° (active_b={active_b:.5f}) -> '
            f'Saved b_eff={eff_b:.5f} m (Eb={eb:.4f})'
        )
        self.lbl_enc_res.setText(msg)
        self._append_log('[Encoder Calib] ' + msg)

    def check_tof_spot(self) -> None:
        s = self.ros_node.snapshot()
        ref = self.spn_tof_ref.value()
        raw, cal = s['tof_raw_m'], s['tof_cal_m']
        err_mm = (cal - ref) * 1000.0 if math.isfinite(cal) else float('nan')
        txt = f'Ref={ref:.2f} m | Raw={raw:.3f} m | Calibrated={cal:.3f} m | Error={err_mm:+.1f} mm'
        self.lbl_tof_spot.setText(txt)
        self._append_log('[ToF Check] ' + txt)

    def open_tof_terminal(self, mode: str) -> None:
        yaml_path = os.path.join(self.cfg_dir, 'tof_calib.yaml')
        cmd = (
            f'source /opt/ros/jazzy/setup.bash && source "{self.repo_root}/ros2_ws/install/setup.bash" && '
            f'ros2 run amr_robot tof_calib_node --mode {mode} --yaml "{yaml_path}"; exec bash'
        )
        self._append_log(f'[ToF] Launching interactive terminal for --mode {mode}')
        subprocess.Popen(['x-terminal-emulator', '-e', 'bash', '-lc', cmd])

    # ------------------------------------------------------------------
    # Vision Hot-Tuner
    # ------------------------------------------------------------------
    def apply_vision_live(self) -> None:
        params = [
            ('max_tape_gray', str(self.spn_v_gray.value())),
            ('adaptive_c', f'{self.spn_v_c.value():.2f}'),
            ('max_tape_chroma', str(self.spn_v_chroma.value())),
            ('camera_tilt_deg', f'{self.spn_v_tilt.value():.2f}'),
            ('bev_x_min_m', f'{self.spn_v_xmin.value():.3f}'),
            ('bev_x_max_m', f'{self.spn_v_xmax.value():.3f}'),
        ]
        self._append_log('[Vision] Pushing live parameter updates to /lane_node...')
        def _go():
            for k, v in params:
                r = subprocess.run(['ros2', 'param', 'set', '/lane_node', k, v], capture_output=True, text=True)
                self.log_signal.emit(f'[Vision] {k}={v}: {(r.stdout or r.stderr).strip()}')
        threading.Thread(target=_go, daemon=True).start()

    def save_vision_yaml(self) -> None:
        yaml_path = os.path.join(self.cfg_dir, 'lane_vision.yaml')
        doc = _load_yaml(yaml_path)
        p = doc.setdefault('lane_node', {}).setdefault('ros__parameters', {})
        p['max_tape_gray'] = int(self.spn_v_gray.value())
        p['adaptive_c'] = round(float(self.spn_v_c.value()), 2)
        p['max_tape_chroma'] = int(self.spn_v_chroma.value())
        p['camera_tilt_deg'] = round(float(self.spn_v_tilt.value()), 2)
        p['bev_x_min_m'] = round(float(self.spn_v_xmin.value()), 3)
        p['bev_x_max_m'] = round(float(self.spn_v_xmax.value()), 3)
        _save_yaml(yaml_path, doc)
        self._append_log(f'[Vision] Saved tuned parameters to {yaml_path}')
        if self.cmb_exec.currentIndex() == 0:
            self.sync_configs_to_pi()

    # ------------------------------------------------------------------
    # 20 Hz UI Refresh
    # ------------------------------------------------------------------
    def _append_log(self, txt: str) -> None:
        self.txt_log.appendPlainText(txt)

    def _refresh_ui(self) -> None:
        s = self.ros_node.snapshot()

        # E-STOP indicator
        if s['estop']:
            self.lbl_estop_state.setText('🛑 E-STOP: ACTIVE (BRAKED)')
            self.lbl_estop_state.setStyleSheet('color:#f87171; font-weight:bold; border:none;')
        else:
            self.lbl_estop_state.setText('E-STOP: CLEAR')
            self.lbl_estop_state.setStyleSheet('color:#34d399; font-weight:bold; border:none;')

        # Sensor health strip
        labels = {'odom': 'Encoders/Odom', 'imu': 'IMU', 'tof': 'ToF', 'lane': 'Camera/Lane', 'ekf': 'EKF', 'obs': 'Obstacle'}
        for k, nm in labels.items():
            hz = s['rates'].get(k, 0.0)
            ok = hz > 2.0
            self.health_badges[k].setText(f'● {nm}: {hz:.0f} Hz' if ok else f'● {nm}: --')
            self.health_badges[k].setStyleSheet(
                f"color:{'#34d399' if ok else '#64748b'}; font-weight:bold; font-size:8.6pt; border:none;"
            )

        # Tab 1 teleop live status
        if not s['teleop_armed']:
            self.lbl_teleop_status.setText('Teleop: DISARMED (check ARM Bench Teleop to enable)')
            self.lbl_teleop_status.setStyleSheet('color:#94a3b8; font-weight:bold; font-size:8.6pt; padding-top:4px;')
        elif s['estop']:
            self.lbl_teleop_status.setText('Teleop: BLOCKED BY E-STOP — click Release E-Stop!')
            self.lbl_teleop_status.setStyleSheet('color:#f87171; font-weight:bold; font-size:8.6pt; padding-top:4px;')
        else:
            subs = s['teleop_subs']
            c = '#34d399' if subs >= 1 else '#fbbf24'
            sub_txt = f'{subs} sub (CONNECTED)' if subs >= 1 else '0 subs (waiting for bridge...)'
            self.lbl_teleop_status.setText(
                f"Teleop: ARMED [{sub_txt}]  |  CMD v={s['teleop_v']:+.2f} m/s, ω={s['teleop_w']:+.2f} rad/s"
            )
            self.lbl_teleop_status.setStyleSheet(f'color:{c}; font-weight:bold; font-size:8.6pt; padding-top:4px;')

        # Tab 1 bench cards
        self.bench_cards['odom_v'].setText(f"{s['odom_v']:+.3f} m/s")
        self.bench_cards['odom_w'].setText(f"{s['odom_w']:+.3f} rad/s")
        self.bench_cards['unfilt_v'].setText(f"{s['unfilt_v']:+.3f} m/s")
        self.bench_cards['odom_xy'].setText(f"({s['odom_x']:.2f}, {s['odom_y']:+.2f}) m")
        wp = s['wheel_pos_rad']
        wv = s['wheel_vel_radps']
        for card_k, jname in [
            ('m1_rl', 'rear_left_wheel_joint'),
            ('m2_rr', 'rear_right_wheel_joint'),
            ('m3_fl', 'front_left_wheel_joint'),
            ('m4_fr', 'front_right_wheel_joint'),
        ]:
            v_rad = wv.get(jname, 0.0)
            rev = wp.get(jname, 0.0) / (2.0 * math.pi)
            self.bench_cards[card_k].setText(f"{v_rad * 0.042:+.3f} m/s ({rev:+.2f} rev)")
        self.bench_cards['imu_gz'].setText(f"{s['imu_gz']:+.4f} rad/s")
        self.bench_cards['imu_acc'].setText(f"{s['imu_ax']:+.2f}, {s['imu_ay']:+.2f}, {s['imu_az']:+.2f}")
        def _fmt_tof(val: float) -> str:
            if math.isfinite(val):
                return f'{val:.3f} m'
            if math.isinf(val):
                return 'Clear (> 1.2 m)'
            return '-- m'

        self.bench_cards['tof_raw'].setText(_fmt_tof(s['tof_raw_m']))
        self.bench_cards['tof_cal'].setText(_fmt_tof(s['tof_cal_m']))
        self.bench_cards['ekf_pose'].setText(f"({s['ekf_x']:.2f}, {s['ekf_y']:+.2f}) m | {math.degrees(s['ekf_yaw']):+.1f}°")
        self.bench_cards['lane_live'].setText(f"e_y={s['e_y']*100:+.1f} cm | {s['conf']*100:.0f}%")

        # Tab 2 IMU stationary auto-finish check
        if self._imu_stat_pending:
            self.prog_imu.setValue(s['imu_cap_count'])
            if not s['imu_cap_active']:
                self._finish_imu_stationary()

        # Tab 3 Vision stream & metrics
        self.lbl_vis_metrics.setText(
            f"e_y: {s['e_y']*100:+.2f} cm  |  e_psi: {math.degrees(s['e_psi']):+.1f}°  |  conf: {s['conf']*100:.0f}%"
        )
        rgb = s['rgb']
        if rgb is not None and self.chk_vid.isChecked():
            h, w, ch = rgb.shape
            qimg = QImage(rgb.data, w, h, ch * w, QImage.Format_RGB888)
            pix = QPixmap.fromImage(qimg).scaled(self.lbl_video.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation)
            self.lbl_video.setPixmap(pix)

        # Tab 4 Autonomy FSM, Progress & Scorecard
        st = s['state']
        fsm_styles = {
            'LANE_FOLLOW': ('#065f46', '#10b981', '#ecfdf5'),
            'SWITCH_INITIATE': ('#78350f', '#f59e0b', '#fffbeb'),
            'SWITCH_TRANSITION': ('#9a3412', '#f97316', '#fff7ed'),
            'LANE_SETTLE': ('#075985', '#38bdf8', '#f0f9ff'),
            'FINISH_COAST': ('#312e81', '#818cf8', '#eef2ff'),
            'FINISHED': ('#14532d', '#22c55e', '#dcfce7'),
            'SAFE_STOP': ('#7f1d1d', '#f87171', '#fef2f2'),
            'EMERGENCY_STOP': ('#991b1b', '#ef4444', '#ffffff'),
        }
        bg, bd, fg = fsm_styles.get(st, ('#1e293b', '#475569', '#e2e8f0'))
        self.lbl_fsm.setText(f'FSM STATE: {st}')
        self.lbl_fsm.setStyleSheet(
            f'background:{bg}; color:{fg}; border:2px solid {bd}; '
            'border-radius:8px; font-size:13pt; font-weight:bold;'
        )
        cm = max(0, min(1000, int(round(s['ekf_x'] * 100.0))))
        self.prog_hw.setValue(cm)
        self.prog_hw.setFormat(f"Track Progress: {s['ekf_x']:.2f} m / 10.00 m ({cm/10.0:.1f}%)")
        lane_txt = 'RIGHT (+1)' if s['active_lane'] >= 0 else 'LEFT (-1)'
        tof_txt = f"{s['obs_dist_m']:.2f} m" if math.isfinite(s['obs_dist_m']) else ('Clear' if math.isinf(s['obs_dist_m']) else '-- m')
        self.lbl_hw_summary.setText(
            f"Run Time: {s['run_time']:.2f} s  |  Lane: {lane_txt}  |  EKF v: {s['ekf_v']:.2f} m/s  |  ToF: {tof_txt}"
        )

        if s['finished'] and not s['run_recorded']:
            with self.ros_node.lock:
                self.ros_node.run_recorded = True
            row = self.tbl_hw_runs.rowCount()
            self.tbl_hw_runs.insertRow(row)
            t_lbl = 'Task 2' if self.cmb_hw_task.currentIndex() == 1 else 'Task 1'
            for ci, txt in enumerate([
                t_lbl, self.cmb_hw_mode.currentText(), f"{s['run_time']:.2f}",
                f"{s['ekf_x']:.2f} m", f"{s['max_abs_ey_follow']*100:.2f} cm"
            ]):
                it = QTableWidgetItem(txt)
                it.setTextAlignment(Qt.AlignCenter)
                self.tbl_hw_runs.setItem(row, ci, it)

    def closeEvent(self, event) -> None:
        self.ros_node.set_teleop_armed(False)
        self.stop_active_process()
        super().closeEvent(event)


def main(args=None) -> None:
    rclpy.init(args=args)
    ros_node = HwRosNode()

    stop_evt = threading.Event()
    def _spin():
        try:
            while rclpy.ok() and not stop_evt.is_set():
                rclpy.spin_once(ros_node, timeout_sec=0.02)
        except (KeyboardInterrupt, ExternalShutdownException, RCLError):
            pass

    t = threading.Thread(target=_spin, daemon=True)
    t.start()

    app = QApplication(sys.argv)
    win = HardwareStudioWindow(ros_node)
    win.show()

    rc = 0
    try:
        rc = app.exec_()
    finally:
        stop_evt.set()
        t.join(timeout=1.0)
        ros_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(rc)


if __name__ == '__main__':
    main()
