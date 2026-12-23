#!/usr/bin/env python3
"""MCT443s AMR — Independent Competition Run & Monitor GUI (PyQt5 + ROS 2 Jazzy).

Streamlined, zero-calibration race operator dashboard designed to run on a laptop over
Wi-Fi / hotspot controlling a headless Raspberry Pi 4 without introducing DDS backpressure.

Key Safety & Performance Guarantees:
  - Manual /cmd_vel publisher exists only while armed and is removed before a race
  - 100% BEST_EFFORT (depth=1) telemetry subscriptions -> zero FastDDS ACK blocking on Pi 4
  - Subscribes ONLY to lightweight summary topics (no 50 Hz raw IMU/encoder/joint_states spam)
  - Live BEV video (/perception/debug_image/compressed) is OFF by default and auto-pauses
    on race launch so Pi 4 keeps full ~25-30 FPS OpenCV throughput down the entire 10 m track
  - Persistent RED E-STOP button (Spacebar shortcut -> latches /estop = true)
  - Sources /opt/ros/jazzy, ~/camera_ws, and ~/MCT443s-AMR-Project/ros2_ws on the Pi
  - Built-in 2D live track trajectory plot, auto-lane lock display, CSV logger & scorecard

Launch via:
    ./launch_run_gui.sh
or:
    ros2 run amr_robot run_gui
"""

from __future__ import annotations

from collections import deque
import csv
import datetime
import json
import math
import os
import re
import shlex
import signal
import socket
import subprocess
import sys
import threading
import time
from typing import Optional
from uuid import uuid4

import cv2
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import numpy as np
from PyQt5.QtCore import QEvent, QPointF, QRectF, Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QBrush, QColor, QFont, QImage, QPalette, QPainter, QPainterPath, QPen, QPixmap, QPolygonF
from PyQt5.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QFrame,
    QGridLayout,
    QSizePolicy,
    QTabWidget,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QLineEdit,
    QMainWindow,
    QPlainTextEdit,
    QProgressBar,
    QPushButton,
    QScrollArea,
    QSplitter,
    QStackedWidget,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)
import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Range
from std_msgs.msg import Bool, Int8, String

from amr_interfaces.msg import LaneState, ObstacleState
from amr_robot.goto_pose_node import (
    MAX_TURN_RADPS,
    MIN_GOTO_TURN_RADPS,
    MIN_TURN_RADPS,
    clamp_goto_turn_rate,
    clamp_turn_rate,
)


_REMOTE_KILL_PATTERN = (
    'ros2 launch|ros2 run|camera_node|esp32_bridge|control_node|lane_node|'
    'obstacle_node|tof_calib|encoder_filter|ekf_node|goto_pose_node|'
    'static_transform_publisher|robot_state_publisher|/task/active_lane'
)
_REMOTE_PREVIEW_KILL_PATTERN = 'camera_node|lane_node|/task/active_lane'


def _make_safe_kill_cmd(pattern: str, wait_s: float = 0.6) -> str:
    """Kill matching ROS 2 node PIDs while NEVER killing bash/sh/sshd or the calling shell."""
    loop = (
        f'for _p in $(pgrep -f "{pattern}" 2>/dev/null); do '
        '[ "$_p" = "$$" ] || [ "$_p" = "$PPID" ] && continue; '
        '_c=$(ps -p "$_p" -o comm= 2>/dev/null | tr -d " "); '
        'case "$_c" in bash|sh|sshd|ssh) continue ;; esac; '
        'kill -{sig} "$_p" 2>/dev/null || true; done'
    )
    return f'{loop.format(sig="INT")}; sleep {wait_s:.1f}; {loop.format(sig="9")}'


_REMOTE_KILL_CMD = _make_safe_kill_cmd(_REMOTE_KILL_PATTERN, 0.6)
_REMOTE_PREVIEW_KILL_CMD = _make_safe_kill_cmd(_REMOTE_PREVIEW_KILL_PATTERN, 0.5)


_GUI_PREFS_PATH = os.path.expanduser('~/.config/mct443s_amr_run_gui.json')
_DEFAULT_PI_HOST = 'amr@192.168.8.238'


def _load_saved_pi_host() -> str:
    try:
        with open(_GUI_PREFS_PATH, 'r', encoding='utf-8') as f:
            h = str(json.load(f).get('pi_host', '')).strip()
            if h:
                return h
    except Exception:
        pass
    return _DEFAULT_PI_HOST


def _save_pi_host(host: str) -> None:
    try:
        os.makedirs(os.path.dirname(_GUI_PREFS_PATH), exist_ok=True)
        with open(_GUI_PREFS_PATH, 'w', encoding='utf-8') as f:
            json.dump({'pi_host': host.strip()}, f)
    except Exception:
        pass


def _ensure_local_static_peers(pi_host: str) -> None:
    """Inject the target Pi IP (and known fallback IPs) into ROS_STATIC_PEERS before rclpy.init().

    Routers / hotspots that filter UDP multicast require both sides to list each other in
    ROS_STATIC_PEERS so DDS unicast discovery works automatically across network switches.
    """
    pi_ip = pi_host.split('@')[-1].strip() if '@' in pi_host else pi_host.strip()
    existing = [p.strip() for p in os.environ.get('ROS_STATIC_PEERS', '').split(';') if p.strip()]
    for ip in (pi_ip, '192.168.8.238', '172.20.10.3'):
        if ip and ip not in existing:
            existing.insert(0, ip)
    os.environ['ROS_STATIC_PEERS'] = ';'.join(existing)
    if not os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE'):
        os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'SUBNET'


def _quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


# Calibrated VL53L0X ToF zero plane is the front edge of the chassis (+0.1925 m ahead of base_link).
_TOF_FRONT_OFFSET_M: float = 0.1925
_TOF_MAP_MIN_M: float = 0.05
_TOF_MAP_MAX_M: float = 1.18


class ManualWallMap:
    """O(1)/O(N) spatially hashed 2D trajectory & ToF wall-hit accumulator in the manual-origin frame."""

    def __init__(
        self,
        merge_dist_m: float = 0.05,
        connect_dist_m: float = 0.28,
        single_half_len_m: float = 0.075,
        max_points: int = 800,
    ) -> None:
        self.merge_dist_m = float(merge_dist_m)
        self.connect_dist_m = float(connect_dist_m)
        self.single_half_len_m = float(single_half_len_m)
        self.max_points = int(max_points)
        self._cell_m = max(0.04, self.merge_dist_m)

        self.trail: deque[tuple[float, float]] = deque(maxlen=1500)
        # Insertion-ordered spatial hash: (ix, iy) -> [wx, wy, tangent_rad, confidence_hits]
        self._grid: dict[tuple[int, int], list[float]] = {}
        self.version: int = 0
        self._cached_version: int = -1
        self._cached_segments: list[tuple[float, float, float, float, bool]] = []
        self._cached_points_xy: list[tuple[float, float]] = []

    @property
    def points(self) -> list[list[float]]:
        return list(self._grid.values())

    def points_xy(self) -> list[tuple[float, float]]:
        if self._cached_version != self.version:
            self._cached_points_xy = [(pt[0], pt[1]) for pt in self._grid.values()]
        return self._cached_points_xy

    def _cell_key(self, x: float, y: float) -> tuple[int, int]:
        inv = 1.0 / self._cell_m
        return (int(math.floor(x * inv)), int(math.floor(y * inv)))

    def clear(self) -> None:
        self.trail.clear()
        self._grid.clear()
        self.version += 1

    def clear_walls(self) -> None:
        self._grid.clear()
        self.version += 1

    def record_pose(self, mx: float, my: float) -> None:
        if not (math.isfinite(mx) and math.isfinite(my)):
            return
        if not self.trail or math.hypot(mx - self.trail[-1][0], my - self.trail[-1][1]) >= 0.025:
            self.trail.append((float(mx), float(my)))

    def update_tof(self, mx: float, my: float, myaw: float, dist_m: float) -> None:
        """Project a filtered ToF range measurement into a 2D wall hit & clear stale ghosts along the beam."""
        if math.isnan(dist_m) or not (math.isfinite(mx) and math.isfinite(my) and math.isfinite(myaw)):
            return

        ux = math.cos(myaw)
        uy = math.sin(myaw)
        sx = mx + _TOF_FRONT_OFFSET_M * ux
        sy = my + _TOF_FRONT_OFFSET_M * uy

        has_hit = math.isfinite(dist_m) and (_TOF_MAP_MIN_M < dist_m < _TOF_MAP_MAX_M)
        clear_limit = (dist_m - 0.15) if has_hit else 1.05

        # O(1) conservative ray-clearing: walk only grid cells along the narrow central core
        # of the current clear beam (keeps walls scanned at other angles intact).
        if clear_limit > 0.10 and self._grid:
            tan_cone = math.tan(math.radians(5.5))
            checked: set[tuple[int, int]] = set()
            to_delete: list[tuple[int, int]] = []
            step_m = self._cell_m
            r_walk = 0.08
            while r_walk < clear_limit:
                bx, by = self._cell_key(sx + r_walk * ux, sy + r_walk * uy)
                for ox in (-1, 0, 1):
                    for oy in (-1, 0, 1):
                        ck = (bx + ox, by + oy)
                        if ck in checked:
                            continue
                        checked.add(ck)
                        pt = self._grid.get(ck)
                        if pt is None:
                            continue
                        dx = pt[0] - sx
                        dy = pt[1] - sy
                        along = dx * ux + dy * uy
                        if 0.08 < along < clear_limit:
                            perp = abs(-dx * uy + dy * ux)
                            if perp < 0.055 and perp < along * tan_cone:
                                pt[3] -= 1.0
                                if pt[3] <= 0.0:
                                    to_delete.append(ck)
                r_walk += step_m
            if to_delete:
                for ck in to_delete:
                    self._grid.pop(ck, None)
                self.version += 1

        if not has_hit:
            return

        wx = sx + dist_m * ux
        wy = sy + dist_m * uy
        tangent = _wrap_angle(myaw + math.pi * 0.5)
        ck0 = self._cell_key(wx, wy)

        # O(1) neighbor merge check across the 3x3 cell neighborhood
        best_key: Optional[tuple[int, int]] = None
        best_d2 = self.merge_dist_m * self.merge_dist_m
        for ox in (-1, 0, 1):
            for oy in (-1, 0, 1):
                ck = (ck0[0] + ox, ck0[1] + oy)
                pt = self._grid.get(ck)
                if pt is not None:
                    dd2 = (wx - pt[0]) ** 2 + (wy - pt[1]) ** 2
                    if dd2 < best_d2:
                        best_d2 = dd2
                        best_key = ck

        if best_key is not None:
            pt = self._grid[best_key]
            old_x, old_y = pt[0], pt[1]
            pt[0] += 0.20 * (wx - pt[0])
            pt[1] += 0.20 * (wy - pt[1])
            pt[3] = min(15.0, pt[3] + 1.0)
            # Only trigger segment rebuild if merged point drifted >= 1.5 cm (ignores VL53L0X jitter)
            if (pt[0] - old_x) ** 2 + (pt[1] - old_y) ** 2 > 0.000225:
                self.version += 1
        else:
            self._grid[ck0] = [wx, wy, tangent, 3.0]
            if len(self._grid) > self.max_points:
                oldest = next(iter(self._grid))
                self._grid.pop(oldest, None)
            self.version += 1

    def build_wall_segments(self) -> list[tuple[float, float, float, float, bool]]:
        """O(N) spatially-bucketed wall polyline builder (connected chains + isolated slabs)."""
        if self._cached_version == self.version:
            return self._cached_segments

        pts = list(self._grid.values())
        n = len(pts)
        self._cached_points_xy = [(pt[0], pt[1]) for pt in pts]
        if n == 0:
            self._cached_segments = []
            self._cached_version = self.version
            return self._cached_segments

        # Coarse spatial bucket of size connect_dist_m -> only check 3x3 neighbor buckets per point
        inv_b = 1.0 / max(0.05, self.connect_dist_m)
        buckets: dict[tuple[int, int], list[int]] = {}
        pt_buckets: list[tuple[int, int]] = []
        for idx, pt in enumerate(pts):
            bk = (int(math.floor(pt[0] * inv_b)), int(math.floor(pt[1] * inv_b)))
            pt_buckets.append(bk)
            buckets.setdefault(bk, []).append(idx)

        c_dist2 = self.connect_dist_m * self.connect_dist_m
        edges: set[tuple[int, int]] = set()
        degree = [0] * n

        for i in range(n):
            xi, yi = pts[i][0], pts[i][1]
            bi, bj = pt_buckets[i]
            cands: list[tuple[float, int, float, float]] = []
            for ox in (-1, 0, 1):
                for oy in (-1, 0, 1):
                    grp = buckets.get((bi + ox, bj + oy))
                    if not grp:
                        continue
                    for j in grp:
                        if j == i:
                            continue
                        dx = pts[j][0] - xi
                        dy = pts[j][1] - yi
                        d2 = dx * dx + dy * dy
                        if 1e-9 < d2 <= c_dist2:
                            cands.append((d2, j, dx, dy))
            if not cands:
                continue
            cands.sort(key=lambda item: item[0])

            # Connect to nearest neighbor, then optionally a second neighbor in an opposing direction (>= 65 deg)
            d2_1, j1, dx1, dy1 = cands[0]
            len1 = math.sqrt(d2_1)
            ux1, uy1 = dx1 / len1, dy1 / len1
            edges.add((min(i, j1), max(i, j1)))

            for d2_2, j2, dx2, dy2 in cands[1:]:
                len2 = math.sqrt(d2_2)
                dot = (dx2 * ux1 + dy2 * uy1) / len2
                if dot <= 0.42:  # >= ~65 deg separation -> clean wall chains & sharp corners
                    edges.add((min(i, j2), max(i, j2)))
                    break

        segs: list[tuple[float, float, float, float, bool]] = []
        for a, b in edges:
            degree[a] += 1
            degree[b] += 1
            segs.append((pts[a][0], pts[a][1], pts[b][0], pts[b][1], True))

        hl = self.single_half_len_m
        for i in range(n):
            if degree[i] == 0:
                wx, wy, tang = pts[i][0], pts[i][1], pts[i][2]
                ct, st = math.cos(tang) * hl, math.sin(tang) * hl
                segs.append((wx - ct, wy - st, wx + ct, wy + st, False))

        self._cached_segments = segs
        self._cached_version = self.version
        return segs


def _find_repo_root() -> str:
    for p in (os.path.expanduser('~/MCT443s-AMR-Project'), os.getcwd()):
        if os.path.isdir(os.path.join(p, 'ros2_ws', 'src', 'amr_robot')):
            return p
    return os.path.expanduser('~/MCT443s-AMR-Project')


def _detect_local_ip(remote_host: str = '') -> str:
    """Best-effort local IPv4 address used to reach the Raspberry Pi (no packets sent)."""
    host = remote_host.split('@')[-1].strip() if '@' in remote_host else remote_host.strip()
    for tgt in (host, '172.20.10.1', '8.8.8.8'):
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


# ---------------------------------------------------------------------------
# Zero-Backpressure ROS 2 Telemetry & E-STOP Node (BEST_EFFORT depth=1)
# ---------------------------------------------------------------------------
class RunMonitorNode(Node):
    """Lightweight race telemetry subscriber with zero Pi-side FastDDS blocking."""

    def __init__(self) -> None:
        super().__init__('amr_run_monitor_gui')
        self.lock = threading.Lock()
        self._video_sub = None
        self._video_enabled = False
        self._teleop_pub = None
        self._teleop_v: float = 0.0
        self._teleop_w: float = 0.0
        self._estop_latched: bool = False
        self._goto_active: bool = False
        self._goto_phase: str = 'IDLE'
        self._goto_goal_x: float = 0.0
        self._goto_goal_y: float = 0.0
        self._goto_goal_yaw: float = 0.0
        self._goto_match_theta: bool = True
        self._goto_vmax: float = 0.30
        self._goto_wmax: float = 0.80
        self._remote_goal_id: Optional[str] = None
        self._remote_turn_limit: Optional[float] = None
        self._goto_start_wall: float = 0.0
        self._goto_status: str = 'Idle'
        self._goto_plot_goal: Optional[tuple[float, float, float]] = None
        self._tof_guard_enabled: bool = True
        self._tof_guard_dist_m: float = 0.35
        self._tof_guard_tripped: bool = False
        self._tof_recent: deque[float] = deque(maxlen=7)
        self._last_obs_wall: float = 0.0
        self._last_goto_node_wall: float = 0.0
        self._goto_remote_active: bool = False
        self._goto_remote_sent_wall: float = 0.0
        self._goto_remote_seen_active: bool = False
        self._origin_x: float = 0.0
        self._origin_y: float = 0.0
        self._origin_yaw: float = 0.0
        self._last_odom_wall: float = 0.0
        self._two_lanes: bool = True
        self._manual_mode: bool = False
        self.manual_map = ManualWallMap()
        self._csv_logging = False
        self._csv_path: Optional[str] = None
        self._csv_rows: list[tuple] = []

        self.reset_run_stats()

        # BEST_EFFORT depth=1 matches RELIABLE and BEST_EFFORT publishers alike without
        # ever making Pi 4 publishers wait for Wi-Fi ACKs or retransmit dropped packets.
        qos_mon = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # /estop + /manual/goto_cmd publishers (and on-demand /cmd_vel ONLY while manual teleop is armed!)
        self.estop_pub = self.create_publisher(Bool, '/estop', 10)
        self.goto_cmd_pub = self.create_publisher(String, '/manual/goto_cmd', 10)

        self.create_subscription(String, '/control/state', self._state_cb, qos_mon)
        self.create_subscription(String, '/manual/goto_status', self._goto_status_cb, qos_mon)
        self.create_subscription(Int8, '/task/active_lane', self._lane_id_cb, qos_mon)
        self.create_subscription(Int8, '/perception/detected_lane', self._det_lane_cb, qos_mon)
        self.create_subscription(Odometry, '/odometry/filtered', self._ekf_cb, qos_mon)
        self.create_subscription(Odometry, '/wheel/odom_raw', self._wheel_odom_cb, qos_mon)
        self.create_subscription(LaneState, '/perception/lane_state', self._lane_cb, qos_mon)
        self.create_subscription(ObstacleState, '/perception/obstacle_state', self._obs_cb, qos_mon)
        self.create_subscription(Range, '/tof/range', self._tof_cb, qos_mon)

        # 20 Hz telemetry CSV sampler + gated manual teleop publisher
        self.create_timer(0.05, self._periodic_20hz_tick)

    def set_two_lanes(self, two_lanes: bool) -> None:
        with self.lock:
            self._two_lanes = bool(two_lanes)

    def set_manual_mode(self, enabled: bool) -> None:
        with self.lock:
            self._manual_mode = bool(enabled)

    def clear_manual_walls(self) -> None:
        with self.lock:
            self.manual_map.clear_walls()

    def _lane_center_y(self, lane: int) -> float:
        if not self._two_lanes:
            return 0.0
        if lane == 1:
            return -0.20
        if lane == -1:
            return +0.20
        return 0.0

    def reset_run_stats(self) -> None:
        with self.lock:
            self.state: str = 'IDLE'
            self.active_lane: int = 0
            self.detected_lane: int = 0
            self.start_lane: Optional[int] = None
            self.move_start_wall: Optional[float] = None
            self.finish_wall: Optional[float] = None
            self.run_recorded: bool = False
            self.switch_count: int = 0
            self.min_tof_switch: float = float('inf')

            self.ey_sq_sum: float = 0.0
            self.ey_count: int = 0
            self.max_abs_ey_follow: float = 0.0

            self.ekf_x: float = 0.0
            self.ekf_y: float = 0.0
            self.ekf_yaw: float = 0.0
            self.ekf_v: float = 0.0
            self.ekf_w: float = 0.0
            self._last_ekf_wall: float = 0.0
            self._last_odom_wall: float = 0.0
            self._last_obs_wall: float = 0.0
            self._goto_remote_active = False
            self._origin_x: float = 0.0
            self._origin_y: float = 0.0
            self._origin_yaw: float = 0.0
            self._tof_recent.clear()
            self._tof_guard_tripped = False
            self._prev_ekf_xy: Optional[tuple[float, float]] = None
            self._corridor_yaw: Optional[float] = None

            # Track-frame anchored pose (eliminates EKF dead-reckoning yaw drift on the 2D plot!)
            self.plot_x: float = 0.0
            self.plot_y: float = -0.20 if self._two_lanes else 0.0
            self.plot_yaw: float = 0.0
            self.reported_s_m: Optional[float] = None
            self._plot_lane_initialized: bool = False

            self.e_y: float = 0.0
            self.e_psi: float = 0.0
            self.conf: float = 0.0

            self.tof_m: float = float('nan')
            self.obs_detected: bool = False
            self.obs_dist_m: float = float('nan')

            self.trail: deque[tuple[float, float, str]] = deque(maxlen=1200)
            self.obs_markers: list[tuple[float, float]] = []
            self.manual_map.clear()
            self.latest_rgb: Optional[np.ndarray] = None
            self.last_rx_wall: float = 0.0
            self.run_t0_wall: float = time.monotonic()
            self._csv_rows.clear()

    def set_csv_recording(self, enabled: bool, path: Optional[str] = None) -> None:
        with self.lock:
            self._csv_logging = enabled
            self._csv_path = path
            if enabled:
                self._csv_rows.clear()
                self.run_t0_wall = time.monotonic()

    def flush_csv(self) -> Optional[str]:
        with self.lock:
            if not self._csv_path or not self._csv_rows:
                return None
            path = self._csv_path
            rows = list(self._csv_rows)
            self._csv_logging = False
        try:
            os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
            with open(path, 'w', newline='', encoding='utf-8') as f:
                w = csv.writer(f)
                w.writerow([
                    't_s', 'state', 'active_lane', 'detected_lane',
                    'x', 'y', 'yaw', 'v', 'w',
                    'e_y', 'e_psi', 'conf', 'tof_m', 'obs_det', 'obs_dist',
                ])
                w.writerows(rows)
            return path
        except Exception:
            return None

    def set_video_enabled(self, enabled: bool) -> None:
        with self.lock:
            if enabled == self._video_enabled:
                return
            self._video_enabled = enabled
            if not enabled:
                if self._video_sub is not None:
                    self.destroy_subscription(self._video_sub)
                    self._video_sub = None
                self.latest_rgb = None
                return
        qos_img = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        sub = self.create_subscription(
            CompressedImage, '/perception/debug_image/compressed', self._video_cb, qos_img
        )
        with self.lock:
            self._video_sub = sub

    def _send_goto_cmd(self, payload: dict) -> None:
        try:
            msg = String()
            msg.data = json.dumps(payload, separators=(',', ':'))
            self.goto_cmd_pub.publish(msg)
        except Exception:
            pass

    def _has_remote_goto_node_locked(self) -> bool:
        now = time.monotonic()
        if self._last_goto_node_wall > 0.0 and (now - self._last_goto_node_wall) < 1.5:
            return True
        try:
            return self.goto_cmd_pub.get_subscription_count() >= 1
        except Exception:
            return False

    def publish_estop(self, active: bool) -> None:
        cancel_remote = False
        with self.lock:
            self._estop_latched = bool(active)
            if active:
                self._teleop_v = 0.0
                self._teleop_w = 0.0
                if self._goto_active or self._goto_remote_active:
                    cancel_remote = self._goto_remote_active
                    self._goto_active = False
                    self._goto_remote_active = False
                    self._goto_phase = 'IDLE'
                    self._goto_status = 'E-STOP'
                    self._goto_plot_goal = None
            pub = self._teleop_pub
        if cancel_remote:
            self._send_goto_cmd({'cmd': 'cancel', 'reason': 'E-STOP'})
        if active and pub is not None:
            pub.publish(Twist())
        msg = Bool()
        msg.data = bool(active)
        for _ in range(3 if active else 1):
            self.estop_pub.publish(msg)

    def set_teleop_armed(self, armed: bool) -> None:
        cancel_remote = False
        with self.lock:
            self._teleop_v = 0.0
            self._teleop_w = 0.0
            if not armed and (self._goto_active or self._goto_remote_active):
                cancel_remote = self._goto_remote_active
                self._goto_active = False
                self._goto_remote_active = False
                self._goto_phase = 'IDLE'
                self._goto_status = 'Disarmed'
                self._goto_plot_goal = None
            if armed:
                if self._teleop_pub is None:
                    self._teleop_pub = self.create_publisher(Twist, '/cmd_vel', 10)
            else:
                if self._teleop_pub is not None:
                    try:
                        self._teleop_pub.publish(Twist())
                    except Exception:
                        pass
                    self.destroy_publisher(self._teleop_pub)
                    self._teleop_pub = None
        if cancel_remote:
            self._send_goto_cmd({'cmd': 'cancel', 'reason': 'Disarmed'})

    def set_teleop_cmd(self, v_mps: float, w_radps: float) -> None:
        cancel_remote = False
        with self.lock:
            if self._goto_active or self._goto_remote_active:
                cancel_remote = self._goto_remote_active
                self._goto_active = False
                self._goto_remote_active = False
                self._goto_phase = 'IDLE'
                self._goto_status = 'Manual override'
                self._goto_plot_goal = None
            if self._estop_latched or self._teleop_pub is None:
                self._teleop_v = 0.0
                self._teleop_w = 0.0
            else:
                self._teleop_v = float(v_mps)
                self._teleop_w = float(w_radps)
        if cancel_remote:
            self._send_goto_cmd({'cmd': 'cancel', 'reason': 'Manual override'})

    def update_turn_rate(self, rate: float) -> None:
        """Adjust an active turn without starting motion or cancelling a pose goal."""
        manual_rate = clamp_turn_rate(rate)
        goto_rate = clamp_goto_turn_rate(rate)
        with self.lock:
            if self._estop_latched or self._teleop_pub is None:
                return
            if self._goto_remote_active:
                goal_id = self._remote_goal_id
            elif self._goto_active:
                self._goto_wmax = goto_rate
                return
            else:
                if self._teleop_w != 0.0:
                    self._teleop_w = math.copysign(manual_rate, self._teleop_w)
                return
        if goal_id:
            self._send_goto_cmd({'cmd': 'set_turn_limit', 'goal_id': goal_id, 'w_max': goto_rate})

    def set_tof_guard(self, enabled: bool, dist_m: float = 0.35) -> None:
        with self.lock:
            self._tof_guard_enabled = bool(enabled)
            self._tof_guard_dist_m = max(0.10, min(1.20, float(dist_m)))
            if not enabled:
                self._tof_guard_tripped = False
            send_remote = self._has_remote_goto_node_locked()
            dist_clamped = self._tof_guard_dist_m
        if send_remote:
            self._send_goto_cmd({'cmd': 'set_tof_guard', 'enabled': bool(enabled), 'dist_m': dist_clamped})

    def zero_manual_pose(self) -> None:
        """Set the current robot pose as the local manual origin (0, 0, 0 deg)."""
        with self.lock:
            self._origin_x = self.ekf_x
            self._origin_y = self.ekf_y
            self._origin_yaw = self.ekf_yaw
            self.plot_x = 0.0
            self.plot_y = 0.0
            self.plot_yaw = 0.0
            self._corridor_yaw = self.ekf_yaw
            self.trail.clear()
            self.obs_markers.clear()
            self.manual_map.clear()
            send_remote = self._has_remote_goto_node_locked()
        if send_remote:
            self._send_goto_cmd({'cmd': 'zero_origin'})

    def _manual_pose_locked(self) -> tuple[float, float, float]:
        """Current pose expressed in the user's zeroed manual origin frame."""
        dx = self.ekf_x - self._origin_x
        dy = self.ekf_y - self._origin_y
        c, s = math.cos(-self._origin_yaw), math.sin(-self._origin_yaw)
        mx = dx * c - dy * s
        my = dx * s + dy * c
        myaw = _wrap_angle(self.ekf_yaw - self._origin_yaw)
        return mx, my, myaw

    def _tof_blocked_locked(self) -> tuple[bool, float]:
        """Glitch-filtered ToF proximity check (trusts obstacle_node when alive; 5-of-7 fallback)."""
        if not self._tof_guard_enabled:
            return False, float('inf')
        thresh = self._tof_guard_dist_m
        now = time.monotonic()
        if self._last_obs_wall > 0.0 and (now - self._last_obs_wall) < 0.5:
            if math.isfinite(self.obs_dist_m) and 0.05 < self.obs_dist_m <= thresh:
                return True, self.obs_dist_m
            return False, float('inf')
        if len(self._tof_recent) >= 5:
            hits = [d for d in self._tof_recent if math.isfinite(d) and 0.05 < d <= thresh]
            if len(hits) >= 5:
                hits.sort()
                return True, hits[len(hits) // 2]
        return False, float('inf')

    def start_goto_pose(
        self,
        x_m: float,
        y_m: float,
        theta_deg: float,
        match_theta: bool,
        relative: bool,
        v_max: float,
        w_max: float,
    ) -> tuple[bool, str]:
        """Start closed-loop 3-phase Go-To-(x, y, theta) (delegates to on-Pi goto_pose_node when online)."""
        remote_payload = None
        with self.lock:
            if self._teleop_pub is None:
                return False, 'ARM Manual Drive first!'
            if self._estop_latched:
                return False, 'Release E-STOP first!'
            theta_rad = math.radians(float(theta_deg))
            mx, my, myaw = self._manual_pose_locked()
            if relative:
                c, s = math.cos(self.ekf_yaw), math.sin(self.ekf_yaw)
                gx = self.ekf_x + x_m * c - y_m * s
                gy = self.ekf_y + x_m * s + y_m * c
                gyaw = _wrap_angle(self.ekf_yaw + theta_rad)
                cm, sm = math.cos(myaw), math.sin(myaw)
                pgx = mx + x_m * cm - y_m * sm
                pgy = my + x_m * sm + y_m * cm
                pgyaw = _wrap_angle(myaw + theta_rad)
            else:
                co, so = math.cos(self._origin_yaw), math.sin(self._origin_yaw)
                gx = self._origin_x + x_m * co - y_m * so
                gy = self._origin_y + x_m * so + y_m * co
                gyaw = _wrap_angle(self._origin_yaw + theta_rad)
                pgx, pgy, pgyaw = float(x_m), float(y_m), _wrap_angle(theta_rad)

            # A previous latched turn must not resume when the goal ends.
            self._teleop_v = self._teleop_w = 0.0
            self._goto_wmax = clamp_goto_turn_rate(w_max)
            if self._has_remote_goto_node_locked():
                self._remote_goal_id = uuid4().hex
                self._remote_turn_limit = None
                self._goto_active = True
                self._goto_remote_active = True
                self._goto_remote_sent_wall = time.monotonic()
                self._goto_remote_seen_active = False
                self._goto_phase = 'DRIVE'
                self._goto_plot_goal = (pgx, pgy, pgyaw)
                self._goto_status = 'On-Pi Go-To starting...'
                remote_payload = {
                    'cmd': 'go',
                    'goal_id': self._remote_goal_id,
                    'x': float(x_m),
                    'y': float(y_m),
                    'theta_deg': float(theta_deg),
                    'match_theta': bool(match_theta),
                    'relative': bool(relative),
                    'v_max': max(0.12, min(0.74, float(v_max))),
                    'w_max': self._goto_wmax,
                    'tof_guard': bool(self._tof_guard_enabled),
                    'tof_dist_m': float(self._tof_guard_dist_m),
                }
            else:
                dist = math.hypot(gx - self.ekf_x, gy - self.ekf_y)
                self._goto_goal_x = gx
                self._goto_goal_y = gy
                self._goto_goal_yaw = gyaw
                self._goto_match_theta = bool(match_theta)
                self._goto_vmax = max(0.12, min(0.74, float(v_max)))
                self._goto_start_wall = time.monotonic()
                self._goto_plot_goal = (pgx, pgy, pgyaw)
                self._goto_remote_active = False
                if dist <= 0.04:
                    if match_theta:
                        self._goto_phase = 'FINAL_YAW'
                    else:
                        self._goto_active = False
                        self._goto_phase = 'IDLE'
                        self._goto_status = 'Already at goal'
                        return True, 'Already within 4 cm of goal.'
                else:
                    alpha = _wrap_angle(math.atan2(gy - self.ekf_y, gx - self.ekf_x) - self.ekf_yaw)
                    self._goto_phase = 'ALIGN' if abs(alpha) > math.radians(22.0) else 'DRIVE'
                self._goto_active = True
                self._goto_status = f'{self._goto_phase} (d={dist:.2f}m)'
        if remote_payload is not None:
            self._send_goto_cmd(remote_payload)
            return True, f'On-Pi Goal sent: ({x_m:.2f}, {y_m:+.2f}) m, θ={theta_deg:+.0f}° [{"rel" if relative else "origin"}, match_θ={match_theta}]'
        return True, f'Goal set: ({x_m:.2f}, {y_m:+.2f}) m, θ={theta_deg:+.0f}° [{"rel" if relative else "origin"}, match_θ={match_theta}]'

    def cancel_goto_pose(self, reason: str = 'Cancelled') -> None:
        send_remote = False
        with self.lock:
            send_remote = self._goto_remote_active or self._has_remote_goto_node_locked()
            self._goto_active = False
            self._goto_remote_active = False
            self._goto_phase = 'IDLE'
            self._goto_status = reason
            self._goto_plot_goal = None
            self._teleop_v = 0.0
            self._teleop_w = 0.0
        if send_remote:
            self._send_goto_cmd({'cmd': 'cancel', 'reason': str(reason)})

    def _step_goto_locked(self) -> tuple[float, float]:
        """Compute (v, w) for 3-phase ALIGN -> DRIVE -> FINAL_YAW controller (caller holds self.lock)."""
        now = time.monotonic()
        if (now - self._goto_start_wall) > 25.0:
            self._goto_active = False
            self._goto_phase = 'IDLE'
            self._goto_status = 'Timeout (25s)'
            self._goto_plot_goal = None
            return 0.0, 0.0

        # Odom freshness watchdog: never drive blind if EKF/wheel odom stops arriving
        if self._last_odom_wall > 0.0 and (now - self._last_odom_wall) > 1.00:
            self._goto_active = False
            self._goto_phase = 'IDLE'
            self._goto_status = 'Odom stale — stopped!'
            self._goto_plot_goal = None
            return 0.0, 0.0

        dx = self._goto_goal_x - self.ekf_x
        dy = self._goto_goal_y - self.ekf_y
        dist = math.hypot(dx, dy)
        v_max = self._goto_vmax
        w_max = self._goto_wmax

        def _turn_cmd(err_rad: float, min_breakaway: float = 0.42) -> float:
            w = max(-w_max, min(w_max, 1.8 * err_rad))
            if abs(err_rad) > math.radians(5.0) and abs(w) < min_breakaway:
                w = math.copysign(min(w_max, min_breakaway), err_rad)
            return w

        if self._goto_phase in ('ALIGN', 'DRIVE'):
            if dist <= 0.04:
                if self._goto_match_theta:
                    self._goto_phase = 'FINAL_YAW'
                else:
                    self._goto_active = False
                    self._goto_phase = 'IDLE'
                    self._goto_status = 'Reached (x, y)!'
                    self._goto_plot_goal = None
                    return 0.0, 0.0
            else:
                alpha = _wrap_angle(math.atan2(dy, dx) - self.ekf_yaw)
                if self._goto_phase == 'ALIGN':
                    if abs(alpha) <= math.radians(10.0):
                        self._goto_phase = 'DRIVE'
                    else:
                        self._goto_status = f'ALIGN ({math.degrees(alpha):+.0f}° | d={dist:.2f}m)'
                        return 0.0, _turn_cmd(alpha)

                if self._goto_phase == 'DRIVE':
                    blocked, b_dist = self._tof_blocked_locked()
                    if blocked:
                        self._goto_active = False
                        self._goto_phase = 'IDLE'
                        self._goto_status = f'ToF STOP ({b_dist:.2f}m)'
                        self._goto_plot_goal = None
                        self._tof_guard_tripped = True
                        return 0.0, 0.0
                    if abs(alpha) > math.radians(55.0) and dist > 0.12:
                        self._goto_phase = 'ALIGN'
                        self._goto_status = f'ALIGN ({math.degrees(alpha):+.0f}° | d={dist:.2f}m)'
                        return 0.0, _turn_cmd(alpha)
                    v_cmd = max(0.14, min(v_max, 0.95 * dist)) * max(0.25, math.cos(alpha))
                    w_cmd = max(-w_max, min(w_max, 2.0 * alpha))
                    self._goto_status = f'DRIVE (d={dist:.2f}m | {math.degrees(alpha):+.0f}°)'
                    return v_cmd, w_cmd

        if self._goto_phase == 'FINAL_YAW':
            yaw_err = _wrap_angle(self._goto_goal_yaw - self.ekf_yaw)
            if abs(yaw_err) <= math.radians(4.0):
                self._goto_active = False
                self._goto_phase = 'IDLE'
                self._goto_status = 'Reached (x, y, θ)!'
                self._goto_plot_goal = None
                return 0.0, 0.0
            self._goto_status = f'ROTATE θ ({math.degrees(yaw_err):+.0f}°)'
            return 0.0, _turn_cmd(yaw_err, min_breakaway=0.40)

        return 0.0, 0.0

    def teleop_sub_count(self) -> int:
        with self.lock:
            pub = self._teleop_pub
        if pub is None:
            return 0
        try:
            return int(pub.get_subscription_count())
        except Exception:
            return 0

    def _add_obs_marker_locked(self, ox: float, oy: float) -> None:
        """Record an obstacle box on the 2D track plot (deduplicated within 0.45 m)."""
        for px, py in self.obs_markers:
            if math.hypot(ox - px, oy - py) < 0.45:
                return
        self.obs_markers.append((ox, oy))

    # --- Callbacks ---
    def _state_cb(self, msg: String) -> None:
        s = msg.data
        now = time.monotonic()
        with self.lock:
            prev = self.state
            self.state = s
            self.last_rx_wall = now
            if self.move_start_wall is None and s == 'LANE_FOLLOW':
                self.move_start_wall = now
                if self.start_lane is None and self.active_lane in (-1, 1):
                    self.start_lane = self.active_lane
            # SWITCH_INITIATE only lasts 1 tick (20 ms) so BEST_EFFORT often jumps straight to SWITCH_TRANSITION!
            if s in ('SWITCH_INITIATE', 'SWITCH_TRANSITION') and prev not in ('SWITCH_INITIATE', 'SWITCH_TRANSITION'):
                self.switch_count += 1
                dist_ahead = self.obs_dist_m if (math.isfinite(self.obs_dist_m) and 0.10 < self.obs_dist_m < 1.8) else (
                    self.tof_m if (math.isfinite(self.tof_m) and 0.10 < self.tof_m < 1.8) else 1.05
                )
                self._add_obs_marker_locked(self.plot_x + dist_ahead, self.plot_y)
            elif s == 'EMERGENCY_STOP' and prev != 'EMERGENCY_STOP':
                if self.obs_detected or (math.isfinite(self.obs_dist_m) and 0.05 < self.obs_dist_m < 1.5):
                    d_obs = self.obs_dist_m if math.isfinite(self.obs_dist_m) else 0.50
                    self._add_obs_marker_locked(self.plot_x + d_obs, self.plot_y)
            if s in ('FINISHED', 'EMERGENCY_STOP') and self.finish_wall is None:
                if self.move_start_wall is not None:
                    self.finish_wall = now

    def _lane_id_cb(self, msg: Int8) -> None:
        val = int(msg.data)
        with self.lock:
            self.active_lane = val
            if self.start_lane is None and val in (-1, 1):
                self.start_lane = val
            if not self._plot_lane_initialized and val in (-1, 1) and self.plot_x < 0.20:
                self.plot_y = self._lane_center_y(val)
                self._plot_lane_initialized = True
            self.last_rx_wall = time.monotonic()

    def _det_lane_cb(self, msg: Int8) -> None:
        with self.lock:
            self.detected_lane = int(msg.data)
            self.last_rx_wall = time.monotonic()

    def _update_track_pose_locked(self, x: float, y: float, yaw: float, v: float, w: float) -> None:
        """Project incremental odometry into corridor-anchored track coordinates (plot_x, plot_y, plot_yaw)."""
        if self._prev_ekf_xy is None:
            self._prev_ekf_xy = (x, y)
            if self._corridor_yaw is None:
                self._corridor_yaw = yaw
            return

        dx = x - self._prev_ekf_xy[0]
        dy = y - self._prev_ekf_xy[1]
        self._prev_ekf_xy = (x, y)
        ds = math.hypot(dx, dy)
        if ds > 0.60:
            return
        # Signed forward step (allows reverse in manual drive)
        step_dir = 1.0 if (dx * math.cos(yaw) + dy * math.sin(yaw)) >= 0.0 else -1.0
        ds_signed = ds * step_dir

        if self._corridor_yaw is None:
            self._corridor_yaw = yaw

        st = self.state
        if st in ('LANE_FOLLOW', 'LANE_SETTLE'):
            if self.conf >= 0.40:
                # Camera gives true lane heading relative to robot -> continuously remove EKF yaw drift
                meas_corridor_yaw = _wrap_angle(yaw + self.e_psi)
                err = _wrap_angle(meas_corridor_yaw - self._corridor_yaw)
                self._corridor_yaw = _wrap_angle(self._corridor_yaw + 0.25 * err)
                self.plot_yaw = -self.e_psi
            else:
                # Even without camera topic, straight-driving yaw tracks corridor direction
                if abs(w) < 0.18 and abs(v) > 0.20:
                    err = _wrap_angle(yaw - self._corridor_yaw)
                    self._corridor_yaw = _wrap_angle(self._corridor_yaw + 0.12 * err)
                self.plot_yaw = _wrap_angle(yaw - self._corridor_yaw)

            self.plot_x = max(0.0, self.plot_x + ds_signed * math.cos(self.plot_yaw))
            if self.active_lane in (-1, 1) or not self._two_lanes:
                target_y = self._lane_center_y(self.active_lane) - (self.e_y if self.conf >= 0.40 else 0.0)
                if self.conf >= 0.40:
                    self.plot_y += 0.45 * (target_y - self.plot_y)
                else:
                    self.plot_y += ds_signed * math.sin(self.plot_yaw)
                    self.plot_y += 0.14 * (target_y - self.plot_y)
            else:
                self.plot_y += ds_signed * math.sin(self.plot_yaw)
        else:
            # SWITCH_INITIATE, SWITCH_TRANSITION, FINISH_COAST, or manual drive:
            # keep corridor_yaw frozen so the S-curve plots cleanly between R (-0.20) and L (+0.20).
            self.plot_yaw = _wrap_angle(yaw - self._corridor_yaw)
            self.plot_x = max(-0.3, self.plot_x + ds_signed * math.cos(self.plot_yaw))
            self.plot_y += ds_signed * math.sin(self.plot_yaw)

        self.plot_y = max(-0.55, min(0.55, self.plot_y))
        if not self.trail or math.hypot(self.plot_x - self.trail[-1][0], self.plot_y - self.trail[-1][1]) >= 0.03:
            self.trail.append((self.plot_x, self.plot_y, st))

    def _ekf_cb(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        tw = msg.twist.twist
        yaw = _quat_to_yaw(q.x, q.y, q.z, q.w)
        now = time.monotonic()
        with self.lock:
            self.ekf_x = float(p.x)
            self.ekf_y = float(p.y)
            self.ekf_yaw = yaw
            self.ekf_v = float(tw.linear.x)
            self.ekf_w = float(tw.angular.z)
            self._last_ekf_wall = now
            self._last_odom_wall = now
            self.last_rx_wall = now
            mx, my, _ = self._manual_pose_locked()
            self.manual_map.record_pose(mx, my)
            self._update_track_pose_locked(self.ekf_x, self.ekf_y, self.ekf_yaw, self.ekf_v, self.ekf_w)

    def _wheel_odom_cb(self, msg: Odometry) -> None:
        """Fallback odometry during Manual Test Drive if EKF is not yet active."""
        now = time.monotonic()
        with self.lock:
            if (now - self._last_ekf_wall) < 0.5:
                return
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            tw = msg.twist.twist
            yaw = _quat_to_yaw(q.x, q.y, q.z, q.w)
            self.ekf_x = float(p.x)
            self.ekf_y = float(p.y)
            self.ekf_yaw = yaw
            self.ekf_v = float(tw.linear.x)
            self.ekf_w = float(tw.angular.z)
            self._last_odom_wall = now
            self.last_rx_wall = now
            mx, my, _ = self._manual_pose_locked()
            self.manual_map.record_pose(mx, my)
            self._update_track_pose_locked(self.ekf_x, self.ekf_y, self.ekf_yaw, self.ekf_v, self.ekf_w)

    def _lane_cb(self, msg: LaneState) -> None:
        with self.lock:
            self.e_y = float(msg.e_y)
            self.e_psi = float(msg.e_psi)
            self.conf = float(msg.confidence)
            self.last_rx_wall = time.monotonic()
            if self.state == 'LANE_FOLLOW' and self.ekf_x > 0.25:
                ae = abs(self.e_y)
                self.ey_sq_sum += self.e_y * self.e_y
                self.ey_count += 1
                if ae > self.max_abs_ey_follow:
                    self.max_abs_ey_follow = ae

    def _obs_cb(self, msg: ObstacleState) -> None:
        now = time.monotonic()
        with self.lock:
            self.obs_detected = bool(msg.detected)
            self.obs_dist_m = float(msg.dist_m)
            self._last_obs_wall = now
            self.last_rx_wall = now
            if self._manual_mode:
                mx, my, myaw = self._manual_pose_locked()
                self.manual_map.update_tof(mx, my, myaw, self.obs_dist_m)

    def _tof_cb(self, msg: Range) -> None:
        r = float(msg.range)
        now = time.monotonic()
        with self.lock:
            self.tof_m = r
            self._tof_recent.append(r if (math.isfinite(r) and r > 0.05) else float('inf'))
            self.last_rx_wall = now
            if self.state in ('SWITCH_INITIATE', 'SWITCH_TRANSITION') and math.isfinite(r) and 0.05 < r < self.min_tof_switch:
                self.min_tof_switch = r
            obs_fresh = self._last_obs_wall > 0.0 and (now - self._last_obs_wall) < 0.5
            if self._manual_mode and not obs_fresh and len(self._tof_recent) >= 3:
                tof_med = sorted(self._tof_recent)[len(self._tof_recent) // 2]
                mx, my, myaw = self._manual_pose_locked()
                self.manual_map.update_tof(mx, my, myaw, tof_med)

    def _video_cb(self, msg: CompressedImage) -> None:
        if not self._video_enabled:
            return
        try:
            arr = np.frombuffer(bytes(msg.data), dtype=np.uint8)
            bgr = cv2.imdecode(arr, cv2.IMREAD_COLOR)
            if bgr is not None:
                rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
                with self.lock:
                    self.latest_rgb = rgb
        except Exception:
            pass

    def _goto_status_cb(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        now = time.monotonic()
        with self.lock:
            self._last_goto_node_wall = now
            self.last_rx_wall = now
            active = bool(data.get('active', False))
            if active:
                self._goto_remote_seen_active = True
            elif (
                self._goto_remote_active
                and not self._goto_remote_seen_active
                and (now - self._goto_remote_sent_wall) < 0.8
            ):
                # Ignore stale active=False status packet sent before Pi processed the new 'go' cmd
                return
            if self._goto_remote_active or active:
                self._goto_active = active
                self._goto_remote_active = active
                self._remote_turn_limit = data.get('w_max')
                if not active:
                    self._remote_goal_id = None
                    self._goto_remote_seen_active = False
                self._goto_phase = str(data.get('phase', 'IDLE'))
                st = str(data.get('status', 'Idle'))
                self._goto_status = f'[Pi] {st}' if not st.startswith('[Pi]') else st
                self._tof_guard_tripped = bool(data.get('tof_tripped', False))
                g = data.get('goal')
                if isinstance(g, list) and len(g) == 3:
                    self._goto_plot_goal = (float(g[0]), float(g[1]), float(g[2]))
                elif not active:
                    self._goto_plot_goal = None

    def _periodic_20hz_tick(self) -> None:
        # 1. Gated manual teleop / Go-To-Pose publisher (ONLY publishes when armed;
        #    yields /cmd_vel exclusively to on-Pi goto_pose_node while a remote Go-To is active)
        skip_publish = False
        with self.lock:
            pub = self._teleop_pub
            if self._goto_remote_active:
                skip_publish = True
                v_cmd, w_cmd = 0.0, 0.0
            elif pub is not None and not self._estop_latched and self._goto_active:
                v_cmd, w_cmd = self._step_goto_locked()
            else:
                v_cmd = 0.0 if self._estop_latched else self._teleop_v
                w_cmd = 0.0 if self._estop_latched else self._teleop_w
                # Smart directional ToF E-Stop Guard during manual W/A/S/D driving:
                # blocks forward motion (v > 0) when obstacle <= threshold, still allows reverse/turning!
                if pub is not None and v_cmd > 0.0:
                    blocked, _ = self._tof_blocked_locked()
                    if blocked:
                        v_cmd = 0.0
                        self._tof_guard_tripped = True
                    else:
                        self._tof_guard_tripped = False
                elif v_cmd <= 0.0:
                    blocked, _ = self._tof_blocked_locked()
                    if not blocked:
                        self._tof_guard_tripped = False
        if pub is not None and not skip_publish:
            tw = Twist()
            tw.linear.x = v_cmd
            tw.angular.z = w_cmd
            pub.publish(tw)

        # 2. Optional local telemetry CSV recording
        with self.lock:
            if not self._csv_logging or self.state == 'IDLE':
                return
            t_s = time.monotonic() - self.run_t0_wall
            self._csv_rows.append((
                round(t_s, 3), self.state, self.active_lane, self.detected_lane,
                round(self.ekf_x, 4), round(self.ekf_y, 4), round(self.ekf_yaw, 4),
                round(self.ekf_v, 4), round(self.ekf_w, 4),
                round(self.e_y, 4), round(self.e_psi, 4), round(self.conf, 3),
                round(self.tof_m, 4) if math.isfinite(self.tof_m) else '',
                int(self.obs_detected),
                round(self.obs_dist_m, 4) if math.isfinite(self.obs_dist_m) else '',
            ))

    def apply_console_event(self, line: str) -> None:
        """Fallback live FSM/lane/timer parser from SSH stdout when Pi runs in Localhost-Only Race Mode."""
        now = time.monotonic()
        m_st = re.search(r'State\s*->\s*([A-Z_]+)', line)
        m_auto = re.search(r'Auto-detected starting lane:\s*(RIGHT|LEFT)\s*\(([+-]?1)\)', line)
        m_init = re.search(r'Initial active lane set to\s*(RIGHT|LEFT)\s*\(([+-]?1)\)', line)
        m_sw = re.search(r'Active lane switched to\s*(RIGHT|LEFT)\s*\(([+-]?1)\)', line)
        m_sw_i = re.search(r'SWITCH_INITIATE.*lane\s*([+-]?1)->([+-]?1).*obs=([0-9.]+)\s*m', line)
        m_obs_e = re.search(r'obstacle (?:detected at|distance)\s*([0-9.]+)\s*m', line)
        m_ey = re.search(r'e_y=([+-]?[0-9.]+)\s*m', line)
        m_epsi = re.search(r'e_psi=([+-]?[0-9.]+)\s*deg', line)
        m_fin = re.search(r'(?:FINISHED|FINISH_COAST).*s=([0-9.]+)\s*m', line)
        if not any((m_st, m_auto, m_init, m_sw, m_sw_i, m_obs_e, m_ey, m_epsi, m_fin)):
            return
        with self.lock:
            self.last_rx_wall = now
            if m_auto:
                val = int(m_auto.group(2))
                self.active_lane = val
                self.detected_lane = val
                if self.start_lane is None:
                    self.start_lane = val
            elif m_init:
                val = int(m_init.group(2))
                self.active_lane = val
                if self.start_lane is None:
                    self.start_lane = val
            elif m_sw:
                self.active_lane = int(m_sw.group(2))
            if m_ey:
                self.e_y = float(m_ey.group(1))
            if m_epsi:
                self.e_psi = math.radians(float(m_epsi.group(1)))
            if m_st:
                st = m_st.group(1)
                prev = self.state
                self.state = st
                if self.move_start_wall is None and st == 'LANE_FOLLOW':
                    self.move_start_wall = now
                if st in ('SWITCH_INITIATE', 'SWITCH_TRANSITION') and prev not in ('SWITCH_INITIATE', 'SWITCH_TRANSITION'):
                    self.switch_count += 1
                    d = float(m_sw_i.group(3)) if m_sw_i else 1.05
                    if d < self.min_tof_switch:
                        self.min_tof_switch = d
                    obs_lane = int(m_sw_i.group(1)) if m_sw_i else self.active_lane
                    obs_y = self._lane_center_y(obs_lane) if obs_lane in (-1, 1) else self.plot_y
                    est_x = self.plot_x if self.plot_x > 0.05 else (
                        max(0.0, (now - self.move_start_wall) * 0.65) if self.move_start_wall else 0.0
                    )
                    self._add_obs_marker_locked(est_x + d, obs_y)
                elif st == 'EMERGENCY_STOP' and m_obs_e:
                    d = float(m_obs_e.group(1))
                    est_x = self.plot_x if self.plot_x > 0.05 else (
                        max(0.0, (now - self.move_start_wall) * 0.65) if self.move_start_wall else 0.0
                    )
                    self._add_obs_marker_locked(est_x + d, self.plot_y)
                if st in ('FINISHED', 'EMERGENCY_STOP') and self.finish_wall is None:
                    if self.move_start_wall is not None:
                        self.finish_wall = now
            if m_fin:
                fin_s = float(m_fin.group(1))
                self.reported_s_m = fin_s
                self.plot_x = max(self.plot_x, fin_s)

    def snapshot(self) -> dict:
        now = time.monotonic()
        with self.lock:
            if self.move_start_wall is not None:
                end_t = self.finish_wall if self.finish_wall is not None else now
                run_time = max(0.0, end_t - self.move_start_wall)
            else:
                run_time = 0.0
            ey_rmse = math.sqrt(self.ey_sq_sum / self.ey_count) if self.ey_count > 0 else 0.0
            mx, my, myaw = self._manual_pose_locked()
            ekf_active = (now - self._last_ekf_wall) < 0.6 and self._last_ekf_wall > 0.0
            obs_active = (now - self._last_obs_wall) < 0.6 and self._last_obs_wall > 0.0
            tof_med = sorted(self._tof_recent)[len(self._tof_recent) // 2] if self._tof_recent else self.tof_m
            return {
                'estop_latched': self._estop_latched,
                'connected': (now - self.last_rx_wall) < 1.5 and self.last_rx_wall > 0.0,
                'ekf_active': ekf_active,
                'odom_fresh': self._last_odom_wall > 0.0 and now - self._last_odom_wall < 0.6,
                'teleop_w': self._teleop_w,
                'goto_wmax': self._remote_turn_limit if self._goto_remote_active else self._goto_wmax,
                'obs_active': obs_active,
                'tof_med_m': tof_med,
                'man_x': mx,
                'man_y': my,
                'man_yaw': myaw,
                'tof_guard_tripped': self._tof_guard_tripped,
                'state': self.state,
                'active_lane': self.active_lane,
                'detected_lane': self.detected_lane,
                'start_lane': self.start_lane,
                'run_time': run_time,
                'finished': self.state in ('FINISHED', 'EMERGENCY_STOP') and self.move_start_wall is not None,
                'run_recorded': self.run_recorded,
                'switch_count': self.switch_count,
                'min_tof_switch': self.min_tof_switch,
                'ey_rmse': ey_rmse,
                'max_abs_ey': self.max_abs_ey_follow,
                'ekf_x': self.ekf_x,
                'ekf_y': self.ekf_y,
                'ekf_yaw': self.ekf_yaw,
                'plot_x': self.plot_x,
                'plot_y': self.plot_y,
                'plot_yaw': self.plot_yaw,
                'reported_s_m': self.reported_s_m,
                'ekf_v': self.ekf_v,
                'ekf_w': self.ekf_w,
                'e_y': self.e_y,
                'e_psi': self.e_psi,
                'conf': self.conf,
                'tof_m': self.tof_m,
                'obs_detected': self.obs_detected,
                'obs_dist_m': self.obs_dist_m,
                'trail': list(self.trail),
                'obs_markers': list(self.obs_markers),
                'manual_trail': list(self.manual_map.trail) if self._manual_mode else [],
                'manual_wall_segments': list(self.manual_map.build_wall_segments()) if self._manual_mode else [],
                'manual_wall_points': list(self.manual_map.points_xy()) if self._manual_mode else [],
                'goto_active': self._goto_active,
                'goto_status': self._goto_status,
                'goto_plot_goal': self._goto_plot_goal,
                'rgb': self.latest_rgb,
            }


# ---------------------------------------------------------------------------
# Lightweight 2D Top-Down Track & Trajectory Canvas (QPainter, ~15 Hz)
# ---------------------------------------------------------------------------
class TrackCanvas(QWidget):
    """Draws the 1- or 2-lane track, live EKF trajectory, detected obstacles, and robot pose."""

    def __init__(self, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self.setMinimumHeight(166)
        self.track_length_m: float = 10.02
        self.two_lanes: bool = True
        self.start_lane: int = 1
        self.ekf_x: float = 0.0
        self.ekf_y: float = 0.0
        self.ekf_yaw: float = 0.0
        self.trail: list[tuple[float, float, str]] = []
        self.obs_markers: list[tuple[float, float]] = []
        self.live_obs: Optional[tuple[float, float]] = None
        self.goto_goal: Optional[tuple[float, float, float]] = None

    def update_state(
        self,
        track_length_m: float,
        two_lanes: bool,
        start_lane: int,
        x: float,
        y: float,
        yaw: float,
        trail: list[tuple[float, float, str]],
        obs_markers: list[tuple[float, float]],
        live_obs: Optional[tuple[float, float]] = None,
        goto_goal: Optional[tuple[float, float, float]] = None,
    ) -> None:
        self.track_length_m = max(1.0, track_length_m)
        self.two_lanes = two_lanes
        self.start_lane = start_lane if start_lane in (-1, 1) else 1
        self.ekf_x = x
        self.ekf_y = y
        self.ekf_yaw = yaw
        self.trail = trail
        self.obs_markers = obs_markers
        self.live_obs = live_obs
        self.goto_goal = goto_goal
        self.update()

    def paintEvent(self, event) -> None:
        _ = event
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        w, h = self.width(), self.height()
        p.fillRect(0, 0, w, h, QColor('#070d19'))

        pad_l, pad_r, pad_t, pad_b = 42, 22, 24, 28
        plot_w = max(50, w - pad_l - pad_r)
        plot_h = max(50, h - pad_t - pad_b)

        # World coordinates: X in [-0.4, track_length_m + 0.5], Y in [-0.65, +0.65] (centered on track)
        # Trail, robot pose, and obstacles are ALREADY in corridor-anchored track coordinates
        # (Right lane center = -0.20 m, Left lane center = +0.20 m, Center tape = 0.0 m).
        x_min, x_max = -0.4, self.track_length_m + 0.5
        y_half = 0.65

        def to_px(wx: float, wy_track: float) -> QPointF:
            sx = pad_l + ((wx - x_min) / (x_max - x_min)) * plot_w
            sy = pad_t + ((y_half - wy_track) / (2.0 * y_half)) * plot_h
            return QPointF(sx, sy)

        # Shade the track before the grid so distance markers cross both lanes.
        band_y = 0.40 if self.two_lanes else 0.20
        tl = to_px(0.0, band_y)
        br = to_px(self.track_length_m, -band_y)
        p.fillRect(QRectF(tl, br), QColor('#122239'))
        p.setFont(QFont('DejaVu Sans Mono', 8))
        meter_width = plot_w / (x_max - x_min)
        tick_step = max(1, math.ceil(36 / meter_width))
        for xm in range(0, int(self.track_length_m) + 1, tick_step):
            x = to_px(xm, 0).x()
            p.setPen(QPen(QColor('#2b3d53'), 1, Qt.DotLine))
            p.drawLine(QPointF(x, pad_t), QPointF(x, h - pad_b))
            p.setPen(QColor('#91a6bf'))
            p.drawText(QRectF(x - 18, h - 23, 36, 18), Qt.AlignCenter, f'{xm} m')

        p.setPen(QPen(QColor('#869eb9'), 2))
        for y in (-band_y, band_y):
            p.drawLine(to_px(0, y), to_px(self.track_length_m, y))
        if self.two_lanes:
            p.setPen(QPen(QColor('#526983'), 2, Qt.DashLine))
            p.drawLine(to_px(0, 0), to_px(self.track_length_m, 0))

        lanes = [(0.20, 'L −1'), (-0.20, 'R +1')] if self.two_lanes else [(0.0, 'LANE')]
        for lane_y, name in lanes:
            y = to_px(0, lane_y).y()
            p.setPen(QColor('#a4b9d0'))
            p.drawText(QRectF(3, y - 10, pad_l, 20), Qt.AlignCenter, name)
            p.setPen(QPen(QColor('#304965'), 2))
            for x in range(int(tl.x()) + 64, int(br.x()) - 22, 92):
                p.drawPolyline(QPolygonF([QPointF(x, y-4), QPointF(x+4, y), QPointF(x, y+4)]))

        p.setPen(QColor('#93abc5'))
        p.drawText(QRectF(tl.x() - 18, 5, 44, 18), Qt.AlignCenter, 'START')
        p.setPen(QColor('#63e4b8'))
        p.drawText(QRectF(br.x() - 120, 5, 138, 18), Qt.AlignRight | Qt.AlignVCenter,
                   f'FINISH  {self.track_length_m:.2f} m')
        p.setPen(QPen(QColor('#51dfaf'), 2))
        p.drawLine(to_px(self.track_length_m, band_y + 0.06), to_px(self.track_length_m, -band_y - 0.06))
        for i in range(int((br.y() - tl.y()) / 5)):
            p.fillRect(QRectF(br.x() + 4 + 5 * (i % 2), tl.y() + 5 * i, 5, 5), QColor('#8cbbc0'))

        # Detected obstacle markers (track-frame coordinates, real 0.28 m x 0.30 m box + label)
        p.setFont(QFont('Monospace', 7, QFont.Bold))
        for idx, (ox, oy) in enumerate(self.obs_markers, 1):
            p_tl = to_px(ox - 0.14, oy + 0.15)
            p_br = to_px(ox + 0.14, oy - 0.15)
            rw = max(14, int(p_br.x() - p_tl.x()))
            rh = max(18, int(p_br.y() - p_tl.y()))
            p.setPen(QPen(QColor('#f87171'), 2))
            p.setBrush(QBrush(QColor(239, 68, 68, 175)))
            p.drawRect(int(p_tl.x()), int(p_tl.y()), rw, rh)
            p.setPen(QColor('#ffffff'))
            p.drawText(int(p_tl.x()) - 4, int(p_tl.y()) - 3, f'OBS {idx}')

        # Live approaching obstacle indicator (drawn whenever ToF currently detects an obstacle!)
        if self.live_obs is not None:
            lox, loy = self.live_obs
            p_tl = to_px(lox - 0.14, loy + 0.15)
            p_br = to_px(lox + 0.14, loy - 0.15)
            rw = max(14, int(p_br.x() - p_tl.x()))
            rh = max(18, int(p_br.y() - p_tl.y()))
            p.setPen(QPen(QColor('#fbbf24'), 2, Qt.DashLine))
            p.setBrush(QBrush(QColor(245, 158, 11, 120)))
            p.drawRect(int(p_tl.x()), int(p_tl.y()), rw, rh)
            p.setPen(QColor('#fde68a'))
            p.drawText(int(p_tl.x()) - 2, int(p_br.y()) + 10, 'ToF!')

        # Manual Go-To-Pose target marker (cyan/gold crosshair + heading arrow)
        if self.goto_goal is not None:
            gx, gy, gyaw = self.goto_goal
            gp = to_px(gx, gy)
            p.setPen(QPen(QColor('#facc15'), 2))
            p.setBrush(QBrush(QColor(250, 204, 21, 70)))
            p.drawEllipse(gp, 8, 8)
            g_tip = to_px(gx + 0.28 * math.cos(gyaw), gy + 0.28 * math.sin(gyaw))
            p.drawLine(gp, g_tip)
            p.setPen(QColor('#fde047'))
            p.drawText(int(gp.x()) + 10, int(gp.y()) - 6, 'GOAL')

        # Track-anchored trajectory trail colored by state
        if len(self.trail) >= 2:
            for i in range(1, len(self.trail)):
                x0, y0, _ = self.trail[i - 1]
                x1, y1, st = self.trail[i]
                col = QColor('#f99847') if 'SWITCH' in st else (
                    QColor('#38bdf8') if st == 'LANE_SETTLE' else (
                        QColor('#ef4444') if 'STOP' in st else QColor('#10b981')
                    )
                )
                p.setPen(QPen(col, 2.5))
                p.drawLine(to_px(x0, y0), to_px(x1, y1))

        # Robot body polygon (38.5 x 29.5 cm) in track-frame coordinates
        rx, ry = self.ekf_x, self.ekf_y
        c, s = math.cos(self.ekf_yaw), math.sin(self.ekf_yaw)
        hl, hw = 0.192, 0.147
        corners = [
            (rx + c * hl - s * hw, ry + s * hl + c * hw),
            (rx + c * hl + s * hw, ry + s * hl - c * hw),
            (rx - c * hl + s * hw, ry - s * hl - c * hw),
            (rx - c * hl - s * hw, ry - s * hl + c * hw),
        ]
        poly = QPolygonF([to_px(cx, cy) for cx, cy in corners])
        p.setPen(QPen(QColor('#38bdf8'), 2))
        p.setBrush(QBrush(QColor(56, 189, 248, 160)))
        p.drawPolygon(poly)

        # Mark the wheels in the same track frame as the body.
        p.setPen(QPen(QColor('#82ddf8'), 2.5))
        for side in (-1, 1):
            for axle in (-0.115, 0.115):
                points = [to_px(rx + c * dx - s * side * hw, ry + s * dx + c * side * hw)
                          for dx in (axle - 0.04, axle + 0.04)]
                p.drawLine(*points)

        # Heading nose dot
        nose = to_px(rx + c * 0.22, ry + s * 0.22)
        p.setBrush(QBrush(QColor('#facc15')))
        p.setPen(Qt.NoPen)
        p.drawEllipse(nose, 3.5, 3.5)

        p.end()


# ---------------------------------------------------------------------------
# Lightweight 2D Free-Space Manual Map & ToF Wall Scanner (QPainter, ~15 Hz)
# ---------------------------------------------------------------------------
class ManualMapCanvas(QWidget):
    """Isotropic 2D top-down manual map with live ToF wall drawing and (X, Y, theta) HUD."""

    def __init__(self, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self.setMinimumHeight(166)
        self.setMouseTracking(False)
        self.setFocusPolicy(Qt.NoFocus)

        self.pose_x: float = 0.0
        self.pose_y: float = 0.0
        self.pose_yaw: float = 0.0
        self.vel_v: float = 0.0
        self.vel_w: float = 0.0
        self.ekf_active: bool = False
        self.tof_m: float = float('nan')
        self.tof_guard_enabled: bool = True
        self.tof_guard_dist_m: float = 0.35
        self.tof_guard_tripped: bool = False
        self.trail: list[tuple[float, float]] = []
        self.wall_points: list[tuple[float, float]] = []
        self.wall_segments: list[tuple[float, float, float, float, bool]] = []
        self.goto_goal: Optional[tuple[float, float, float]] = None

        # Viewport camera state (auto-fits by default; wheel/drag switches to manual pan/zoom)
        self._auto_fit: bool = True
        self._cam_cx: float = 0.35
        self._cam_cy: float = 0.0
        self._px_per_m: float = 95.0
        self._drag_last: Optional[QPointF] = None

    def reset_view(self) -> None:
        self._auto_fit = True
        self.update()

    def update_state(
        self,
        x: float,
        y: float,
        yaw: float,
        v: float,
        w: float,
        ekf_active: bool,
        tof_m: float,
        tof_guard_enabled: bool,
        tof_guard_dist_m: float,
        tof_guard_tripped: bool,
        trail: list[tuple[float, float]],
        wall_points: list[tuple[float, float]],
        wall_segments: list[tuple[float, float, float, float, bool]],
        goto_goal: Optional[tuple[float, float, float]] = None,
    ) -> None:
        self.pose_x = float(x) if math.isfinite(x) else 0.0
        self.pose_y = float(y) if math.isfinite(y) else 0.0
        self.pose_yaw = float(yaw) if math.isfinite(yaw) else 0.0
        self.vel_v = float(v) if math.isfinite(v) else 0.0
        self.vel_w = float(w) if math.isfinite(w) else 0.0
        self.ekf_active = bool(ekf_active)
        self.tof_m = float(tof_m)
        self.tof_guard_enabled = bool(tof_guard_enabled)
        self.tof_guard_dist_m = float(tof_guard_dist_m)
        self.tof_guard_tripped = bool(tof_guard_tripped)
        self.trail = trail
        self.wall_points = wall_points
        self.wall_segments = wall_segments
        self.goto_goal = goto_goal
        self.update()

    def wheelEvent(self, event) -> None:
        delta = event.angleDelta().y()
        if delta == 0:
            return
        factor = 1.15 if delta > 0 else (1.0 / 1.15)
        self._auto_fit = False
        self._px_per_m = max(18.0, min(420.0, self._px_per_m * factor))
        self.update()

    def mousePressEvent(self, event) -> None:
        if event.button() == Qt.LeftButton:
            self._drag_last = QPointF(event.pos())
            self._auto_fit = False

    def mouseMoveEvent(self, event) -> None:
        if self._drag_last is not None and (event.buttons() & Qt.LeftButton):
            cur = QPointF(event.pos())
            dx_px = cur.x() - self._drag_last.x()
            dy_px = cur.y() - self._drag_last.y()
            self._drag_last = cur
            ppm = max(1.0, self._px_per_m)
            self._cam_cx -= dx_px / ppm
            self._cam_cy += dy_px / ppm
            self.update()

    def mouseReleaseEvent(self, event) -> None:
        if event.button() == Qt.LeftButton:
            self._drag_last = None

    def mouseDoubleClickEvent(self, event) -> None:
        _ = event
        self.reset_view()

    @staticmethod
    def _pick_grid_step(px_per_m: float) -> float:
        for step in (0.1, 0.25, 0.5, 1.0, 2.0, 5.0):
            if step * px_per_m >= 44.0:
                return step
        return 5.0

    def _compute_camera(self, plot_w: float, plot_h: float) -> tuple[float, float, float]:
        if not self._auto_fit:
            return self._cam_cx, self._cam_cy, self._px_per_m

        c_y, s_y = math.cos(self.pose_yaw), math.sin(self.pose_yaw)
        reach = self.tof_m if (math.isfinite(self.tof_m) and _TOF_MAP_MIN_M < self.tof_m < _TOF_MAP_MAX_M) else 1.20
        xs = [0.0, self.pose_x, self.pose_x + (_TOF_FRONT_OFFSET_M + reach) * c_y]
        ys = [0.0, self.pose_y, self.pose_y + (_TOF_FRONT_OFFSET_M + reach) * s_y]
        for tx, ty in self.trail:
            xs.append(tx)
            ys.append(ty)
        for wx, wy in self.wall_points:
            xs.append(wx)
            ys.append(wy)
        if self.goto_goal is not None:
            xs.append(self.goto_goal[0])
            ys.append(self.goto_goal[1])

        min_x, max_x = min(xs) - 0.55, max(xs) + 0.55
        min_y, max_y = min(ys) - 0.55, max(ys) + 0.55
        span_x = max(2.6, max_x - min_x)
        span_y = max(2.2, max_y - min_y)
        cx = 0.5 * (min_x + max_x)
        cy = 0.5 * (min_y + max_y)
        ppm = max(18.0, min(260.0, min(plot_w / span_x, plot_h / span_y)))
        self._cam_cx = cx
        self._cam_cy = cy
        self._px_per_m = ppm
        return cx, cy, ppm

    def paintEvent(self, event) -> None:
        _ = event
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        w, h = self.width(), self.height()
        p.fillRect(0, 0, w, h, QColor('#070d19'))

        pad_l, pad_r, pad_t, pad_b = 46, 14, 14, 26
        plot_w = max(60.0, float(w - pad_l - pad_r))
        plot_h = max(60.0, float(h - pad_t - pad_b))
        origin_px_x = pad_l + 0.5 * plot_w
        origin_px_y = pad_t + 0.5 * plot_h

        cam_cx, cam_cy, ppm = self._compute_camera(plot_w, plot_h)

        def to_px(wx: float, wy: float) -> QPointF:
            return QPointF(
                origin_px_x + (wx - cam_cx) * ppm,
                origin_px_y - (wy - cam_cy) * ppm,
            )

        plot_rect = QRectF(pad_l, pad_t, plot_w, plot_h)
        world_x_min = cam_cx - (0.5 * plot_w) / ppm
        world_x_max = cam_cx + (0.5 * plot_w) / ppm
        world_y_min = cam_cy - (0.5 * plot_h) / ppm
        world_y_max = cam_cy + (0.5 * plot_h) / ppm

        # ---- 1. Adaptive metric grid & axes ----
        grid_step = self._pick_grid_step(ppm)
        p.save()
        p.setClipRect(plot_rect)

        x_idx0 = int(math.floor(world_x_min / grid_step))
        x_idx1 = int(math.ceil(world_x_max / grid_step))
        y_idx0 = int(math.floor(world_y_min / grid_step))
        y_idx1 = int(math.ceil(world_y_max / grid_step))

        grid_pen = QPen(QColor('#162236'), 1, Qt.DotLine)
        axis_pen = QPen(QColor('#2d4059'), 1.5, Qt.SolidLine)

        for xi in range(x_idx0, x_idx1 + 1):
            wx = xi * grid_step
            p.setPen(axis_pen if xi == 0 else grid_pen)
            p.drawLine(to_px(wx, world_y_min), to_px(wx, world_y_max))
        for yi in range(y_idx0, y_idx1 + 1):
            wy = yi * grid_step
            p.setPen(axis_pen if yi == 0 else grid_pen)
            p.drawLine(to_px(world_x_min, wy), to_px(world_x_max, wy))

        # Origin triad (0, 0): +X red right, +Y green up
        o_pt = to_px(0.0, 0.0)
        p.setPen(QPen(QColor('#f87171'), 2))
        p.drawLine(o_pt, to_px(0.28, 0.0))
        p.setPen(QPen(QColor('#4ade80'), 2))
        p.drawLine(o_pt, to_px(0.0, 0.28))
        p.setPen(Qt.NoPen)
        p.setBrush(QBrush(QColor('#94a3b8')))
        p.drawEllipse(o_pt, 3.0, 3.0)
        p.setFont(QFont('Monospace', 8))
        p.setPen(QColor('#64748b'))
        p.drawText(int(o_pt.x()) + 6, int(o_pt.y()) + 12, '(0,0)')

        # ---- 2. Driven trajectory trail ----
        if len(self.trail) >= 2:
            p.setPen(QPen(QColor('#10b981'), 2.2, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
            poly_trail = QPolygonF([to_px(tx, ty) for tx, ty in self.trail])
            p.drawPolyline(poly_trail)

        # ---- 3. ToF scanned walls (batched QPainterPath glow + crisp wall segments + hit nodes) ----
        if self.wall_segments:
            path_all = QPainterPath()
            path_conn = QPainterPath()
            path_slab = QPainterPath()
            for x1, y1, x2, y2, is_conn in self.wall_segments:
                p1 = to_px(x1, y1)
                p2 = to_px(x2, y2)
                path_all.moveTo(p1)
                path_all.lineTo(p2)
                if is_conn:
                    path_conn.moveTo(p1)
                    path_conn.lineTo(p2)
                else:
                    path_slab.moveTo(p1)
                    path_slab.lineTo(p2)

            p.setBrush(Qt.NoBrush)
            p.setPen(QPen(QColor(239, 68, 68, 70), 8.5, Qt.SolidLine, Qt.RoundCap))
            p.drawPath(path_all)
            p.setPen(QPen(QColor('#f97316'), 3.4, Qt.SolidLine, Qt.RoundCap))
            p.drawPath(path_conn)
            p.setPen(QPen(QColor('#fb923c'), 3.4, Qt.SolidLine, Qt.RoundCap))
            p.drawPath(path_slab)

        if self.wall_points and len(self.wall_points) <= 450:
            p.setPen(Qt.NoPen)
            p.setBrush(QBrush(QColor('#fde68a')))
            for wx, wy in self.wall_points:
                p.drawEllipse(to_px(wx, wy), 2.0, 2.0)

        # ---- 4. Live ToF sensor 25-deg FOV cone & hit indicator ----
        rx, ry, ryaw = self.pose_x, self.pose_y, self.pose_yaw
        c_r, s_r = math.cos(ryaw), math.sin(ryaw)
        fx = rx + _TOF_FRONT_OFFSET_M * c_r
        fy = ry + _TOF_FRONT_OFFSET_M * s_r
        f_px = to_px(fx, fy)

        tof_has_hit = math.isfinite(self.tof_m) and (_TOF_MAP_MIN_M < self.tof_m < _TOF_MAP_MAX_M)
        fov_half = math.radians(12.5)
        cone_len = self.tof_m if tof_has_hit else 1.20
        cone_l = to_px(fx + cone_len * math.cos(ryaw + fov_half), fy + cone_len * math.sin(ryaw + fov_half))
        cone_r = to_px(fx + cone_len * math.cos(ryaw - fov_half), fy + cone_len * math.sin(ryaw - fov_half))
        cone_poly = QPolygonF([f_px, cone_l, cone_r])

        if tof_has_hit:
            near_stop = self.tof_guard_tripped or (
                self.tof_guard_enabled and self.tof_m <= self.tof_guard_dist_m
            )
            cone_fill = QColor(239, 68, 68, 65) if near_stop else QColor(245, 158, 11, 50)
            beam_col = QColor('#ef4444') if near_stop else QColor('#fbbf24')
            p.setPen(QPen(QColor(beam_col.red(), beam_col.green(), beam_col.blue(), 110), 1, Qt.DashLine))
            p.setBrush(QBrush(cone_fill))
            p.drawPolygon(cone_poly)

            hx = fx + self.tof_m * c_r
            hy = fy + self.tof_m * s_r
            h_px = to_px(hx, hy)
            p.setPen(QPen(beam_col, 1.8, Qt.DashLine))
            p.drawLine(f_px, h_px)

            # Live highlighted wall patch at current ToF hit
            tang = ryaw + math.pi * 0.5
            slab_r = max(0.075, self.tof_m * math.tan(fov_half) * 0.45)
            ct, st = math.cos(tang) * slab_r, math.sin(tang) * slab_r
            p.setPen(QPen(QColor('#fef08a') if not near_stop else QColor('#fca5a5'), 4.2, Qt.SolidLine, Qt.RoundCap))
            p.drawLine(to_px(hx - ct, hy - st), to_px(hx + ct, hy + st))

            p.setFont(QFont('Monospace', 8, QFont.Bold))
            p.setPen(QColor('#fca5a5') if near_stop else QColor('#fde68a'))
            tag = f'STOP {self.tof_m:.2f}m' if near_stop else f'{self.tof_m:.2f}m'
            p.drawText(int(h_px.x()) + 8, int(h_px.y()) - 6, tag)
        else:
            p.setPen(QPen(QColor(16, 185, 129, 70), 1, Qt.DashLine))
            p.setBrush(QBrush(QColor(16, 185, 129, 22)))
            p.drawPolygon(cone_poly)

        # ---- 5. Go-To Pose goal marker (if active) ----
        if self.goto_goal is not None:
            gx, gy, gyaw = self.goto_goal
            gp = to_px(gx, gy)
            rp = to_px(rx, ry)
            p.setPen(QPen(QColor(250, 204, 21, 130), 1.5, Qt.DashLine))
            p.drawLine(rp, gp)
            p.setPen(QPen(QColor('#facc15'), 2))
            p.setBrush(QBrush(QColor(250, 204, 21, 70)))
            p.drawEllipse(gp, 8, 8)
            g_tip = to_px(gx + 0.30 * math.cos(gyaw), gy + 0.30 * math.sin(gyaw))
            p.drawLine(gp, g_tip)
            p.setFont(QFont('Monospace', 8, QFont.Bold))
            p.setPen(QColor('#fde047'))
            p.drawText(int(gp.x()) + 10, int(gp.y()) - 6, f'GOAL ({gx:+.2f},{gy:+.2f})')

        # ---- 6. Robot footprint (38.5 x 29.5 cm) + 4 wheels + heading arrow ----
        def _rot_rect(cx_l: float, cy_l: float, r_hl: float, r_hw: float) -> QPolygonF:
            pts_local = [
                (cx_l + r_hl, cy_l + r_hw),
                (cx_l + r_hl, cy_l - r_hw),
                (cx_l - r_hl, cy_l - r_hw),
                (cx_l - r_hl, cy_l + r_hw),
            ]
            return QPolygonF([
                to_px(rx + c_r * lx - s_r * ly, ry + s_r * lx + c_r * ly)
                for lx, ly in pts_local
            ])

        # 4 wheels at CAD axle positions (x = +/-0.090 m, y = +/-0.1285 m)
        p.setPen(QPen(QColor('#475569'), 1))
        p.setBrush(QBrush(QColor('#1e293b')))
        for wx_l in (+0.090, -0.090):
            for wy_l in (+0.1285, -0.1285):
                p.drawPolygon(_rot_rect(wx_l, wy_l, 0.042, 0.019))

        # Chassis rectangle
        p.setPen(QPen(QColor('#38bdf8'), 2))
        p.setBrush(QBrush(QColor(56, 189, 248, 155)))
        p.drawPolygon(_rot_rect(0.0, 0.0, 0.1925, 0.1475))

        # Heading arrow & center marker
        r_center = to_px(rx, ry)
        r_nose = to_px(rx + c_r * 0.23, ry + s_r * 0.23)
        p.setPen(QPen(QColor('#facc15'), 2.2))
        p.drawLine(r_center, r_nose)
        p.setPen(Qt.NoPen)
        p.setBrush(QBrush(QColor('#facc15')))
        p.drawEllipse(r_nose, 3.6, 3.6)
        p.setBrush(QBrush(QColor('#ffffff')))
        p.drawEllipse(r_center, 2.4, 2.4)

        p.restore()

        # ---- 7. Plot border + axis tick labels ----
        p.setPen(QPen(QColor('#1e293b'), 1))
        p.drawRect(plot_rect)

        p.setFont(QFont('Monospace', 8))
        p.setPen(QColor('#64748b'))
        for xi in range(x_idx0, x_idx1 + 1):
            wx = xi * grid_step
            px_x = to_px(wx, 0.0).x()
            if pad_l + 10 <= px_x <= w - pad_r - 12:
                lbl = f'{wx:.1f}' if grid_step < 1.0 else f'{wx:.0f}m'
                p.drawText(int(px_x) - 14, h - 8, lbl)
        for yi in range(y_idx0, y_idx1 + 1):
            wy = yi * grid_step
            px_y = to_px(0.0, wy).y()
            if pad_t + 10 <= px_y <= h - pad_b - 6:
                lbl = f'{wy:+.1f}' if grid_step < 1.0 else f'{wy:+.0f}m'
                p.drawText(4, int(px_y) + 4, lbl)

        # ---- 8. Live (X, Y, theta) Coordinates HUD Overlay (Top-Left) ----
        theta_deg = math.degrees(self.pose_yaw)
        src_tag = 'EKF' if self.ekf_active else 'ENC'
        if tof_has_hit:
            tof_txt = f'ToF: {self.tof_m:.2f}m [WALL]'
            tof_col = QColor('#f87171') if self.tof_guard_tripped else QColor('#fbbf24')
        elif math.isfinite(self.tof_m) or math.isinf(self.tof_m):
            tof_txt = 'ToF: Clear'
            tof_col = QColor('#4ade80')
        else:
            tof_txt = 'ToF: --'
            tof_col = QColor('#94a3b8')

        f1 = QFont('Monospace', 10, QFont.Bold)
        f2 = QFont('Monospace', 8)
        line1 = f'X: {self.pose_x:+.2f} m   Y: {self.pose_y:+.2f} m   θ: {theta_deg:+6.1f}°'
        vel_str = f'[{src_tag}] v:{self.vel_v:+.2f} m/s  ω:{self.vel_w:+.2f} rad/s  | '

        p.setFont(f1)
        w1 = p.fontMetrics().horizontalAdvance(line1)
        p.setFont(f2)
        fm2 = p.fontMetrics()
        vel_px = fm2.horizontalAdvance(vel_str)
        w2 = vel_px + fm2.horizontalAdvance(tof_txt)

        hud_w = min(int(plot_w) - 12, max(w1, w2) + 22)
        hud_rect = QRectF(pad_l + 8, pad_t + 8, hud_w, 46)
        p.setPen(QPen(QColor(56, 189, 248, 175), 1.2))
        p.setBrush(QBrush(QColor(11, 17, 32, 220)))
        p.drawRoundedRect(hud_rect, 6, 6)

        p.setFont(f1)
        p.setPen(QColor('#f8fafc'))
        p.drawText(int(hud_rect.left()) + 10, int(hud_rect.top()) + 20, line1)

        p.setFont(f2)
        p.setPen(QColor('#94a3b8'))
        p.drawText(int(hud_rect.left()) + 10, int(hud_rect.top()) + 38, vel_str)
        p.setPen(tof_col)
        p.drawText(int(hud_rect.left()) + 10 + vel_px, int(hud_rect.top()) + 38, tof_txt)

        # ---- 9. Compact Legend / Status Pill (Bottom-Right) ----
        mode_tag = 'Auto-Fit' if self._auto_fit else 'Pan/Zoom (Dbl-Click Fit)'
        info_txt = f'Grid {grid_step:g}m | Walls: {len(self.wall_points)} | {mode_tag} | +X→ +Y↑'
        p.setFont(QFont('Monospace', 8))
        iw = p.fontMetrics().horizontalAdvance(info_txt) + 14
        info_rect = QRectF(w - pad_r - iw - 6, h - pad_b - 22, iw, 18)
        p.setPen(QPen(QColor('#1e293b'), 1))
        p.setBrush(QBrush(QColor(11, 17, 32, 205)))
        p.drawRoundedRect(info_rect, 4, 4)
        p.setPen(QColor('#94a3b8'))
        p.drawText(int(info_rect.left()) + 7, int(info_rect.top()) + 13, info_txt)

        p.end()


# ---------------------------------------------------------------------------
# Main Competition Run & Monitor Window
# ---------------------------------------------------------------------------
class RunMonitorWindow(QMainWindow):
    log_signal = pyqtSignal(str)
    proc_done_signal = pyqtSignal(int)

    def __init__(self, ros_node: RunMonitorNode) -> None:
        super().__init__()
        self.ros_node = ros_node
        self.repo_root = _find_repo_root()
        self.active_proc: Optional[subprocess.Popen] = None
        self._proc_kind: str = 'none'  # 'none' | 'preview' | 'bridge' | 'run'
        self._pending_launch_after_preview: bool = False
        self._active_csv_path: Optional[str] = None
        self._run_counter: int = 0
        self._manual_map_active: bool = False
        self._held_drive_keys: set[int] = set()
        self._last_ui_styles: dict[str, tuple[str, str]] = {}

        self.setWindowTitle('MCT443s AMR — Run control')
        screen = self.screen().availableGeometry()
        self.resize(min(1320, screen.width()), min(860, screen.height() - 50))
        self._launch_timer = QTimer(self)
        self._launch_timer.setSingleShot(True)
        self._launch_timer.timeout.connect(self._launch_pending_run)
        self._apply_theme()

        self.log_signal.connect(self._append_log)
        self.proc_done_signal.connect(self._on_proc_done)

        self._build_ui()
        self._refresh_ui()
        QApplication.instance().installEventFilter(self)

        # 15 Hz UI refresh
        self.ui_timer = QTimer(self)
        self.ui_timer.timeout.connect(self._refresh_ui)
        self.ui_timer.start(66)

    def _apply_theme(self) -> None:
        palette = self.palette()
        palette.setColor(QPalette.Base, QColor('#0c1522'))
        palette.setColor(QPalette.Window, QColor('#131d2b'))
        palette.setColor(QPalette.Button, QColor('#22334a'))
        palette.setColor(QPalette.ButtonText, QColor('#bce2ff'))
        palette.setColor(QPalette.Text, QColor('#72dfff'))
        palette.setColor(QPalette.Highlight, QColor('#247597'))
        self.setPalette(palette)
        self.setStyleSheet("""
            QMainWindow { background: #0b111b; }
            QWidget { color: #e4edf7; font: 10pt 'Ubuntu', sans-serif; }
            QFrame#panel, QTabWidget::pane {
                background: #131d2b; border: 1px solid #263449; border-radius: 9px;
            }
            QFrame#divider { background: #29374a; max-height: 1px; }
            QLabel#brand { font-size: 14pt; font-weight: bold; color: #f5faff; }
            QLabel#section { color: #8ca5bf; font-size: 8.5pt; font-weight: bold; letter-spacing: 1px; }
            QLabel#caption { color: #a3b5ca; font-size: 9pt; }
            QLabel#metric { font: bold 11pt 'DejaVu Sans Mono'; }
            QLabel#readout { font: bold 15pt 'DejaVu Sans Mono'; }
            QTabWidget::pane { top: -1px; border-top-left-radius: 0; }
            QTabBar::tab {
                color: #9baec4; background: #0e1724; border: 1px solid #263449;
                border-top-left-radius: 7px; border-top-right-radius: 7px;
                padding: 9px 18px; font-weight: bold;
            }
            QTabBar::tab:selected { color: #65deff; background: #131d2b; border-bottom: 2px solid #48cdf3; }
            QTabBar::tab:hover:!selected { background: #1a2a3c; }
            QTabBar::tab:disabled, QWidget:disabled { color: #718298; }
            QScrollArea, QScrollArea > QWidget > QWidget { background: transparent; border: none; }
            QScrollBar:vertical { background: #101825; width: 9px; }
            QScrollBar::handle:vertical { background: #3e526a; min-height: 25px; border-radius: 4px; }
            QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical { height: 0; }
            QSplitter::handle { background: #0b111b; }
            QSplitter::handle:hover { background: #355471; }
            QPushButton {
                background: #203047; color: #e3edfa; border: 1px solid #354860;
                border-radius: 6px; padding: 6px 10px; font-weight: bold;
            }
            QPushButton:hover, QPushButton:focus { background: #2d415a; border-color: #64d8fe; }
            QPushButton:pressed, QPushButton:checked { background: #12415a; color: #76e4ff; }
            QPushButton#btnGo { background: #38c8ee; color: #071722; border-color: #6ce1ff; font-size: 11pt; padding: 9px; }
            QPushButton#btnGo:hover { background: #77e2ff; }
            QPushButton#btnStop, QPushButton#danger { background: #38202b; color: #ff9aa6; border-color: #7e3848; }
            QPushButton#btnEstop { background: #d22942; border: 1px solid #ff6272; color: white; font-size: 11pt; padding: 9px 16px; }
            QPushButton#btnEstop:hover, QPushButton#btnStop:hover, QPushButton#danger:hover { background: #ed3850; color: white; }
            QPushButton#btnPreset:checked { background: #10374a; border-color: #38c8ee; color: #76e4ff; }
            QPushButton#btnPreview { color: #7ce1ff; background: #162f43; border-color: #275570; }
            QPushButton#btnPreview:hover { background: #21445d; }
            QPushButton#btnPreviewActive { background: #593c1a; border-color: #f7b857; color: #ffcf83; }
            QPushButton:disabled, QPushButton#btnGo:disabled, QPushButton#btnStop:disabled,
            QPushButton#btnPreview:disabled, QPushButton#btnPreset:disabled {
                background: #152030; color: #728399; border-color: #29394d;
            }
            QComboBox, QDoubleSpinBox, QLineEdit {
                background: #0c1522; border: 1px solid #304259; border-radius: 5px; padding: 5px 7px;
                selection-background-color: #125573;
            }
            QComboBox:focus, QDoubleSpinBox:focus, QLineEdit:focus { border-color: #4fc9ec; }
            QComboBox QAbstractItemView { background: #152338; selection-background-color: #22506a; }
            QCheckBox { spacing: 7px; }
            QCheckBox#arm, QCheckBox#guard { color: #ffbd68; font-weight: bold; }
            QPlainTextEdit, QTableWidget {
                background: #0c1522; alternate-background-color: #142137; border: none;
                color: #bdcede; selection-background-color: #174261;
            }
            QPlainTextEdit { font: 9pt 'DejaVu Sans Mono'; padding: 6px; }
            QHeaderView::section { background: #1d2d43; color: #a7bdd5; padding: 5px; border: none; font-weight: bold; }
            QProgressBar { background: #2b3c51; border: none; border-radius: 3px; }
            QProgressBar::chunk { background: #49d3f7; border-radius: 3px; }
        """)

    @staticmethod
    def _label(text: str, role: str = 'caption') -> QLabel:
        label = QLabel(text)
        label.setObjectName(role)
        return label

    @staticmethod
    def _panel() -> QFrame:
        panel = QFrame()
        panel.setObjectName('panel')
        return panel

    @staticmethod
    def _scroll_page(content: QWidget) -> QScrollArea:
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.NoFrame)
        scroll.setWidget(content)
        return scroll

    def _build_ui(self) -> None:
        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(12, 10, 12, 12)
        root.setSpacing(10)
        self._build_header(root)

        body = QHBoxLayout()
        body.setSpacing(12)
        root.addLayout(body, 1)
        self.controls = QTabWidget()
        self.controls.tabBar().setExpanding(True)
        self.controls.tabBar().setFocusPolicy(Qt.NoFocus)
        self.controls.addTab(self._build_race_page(), 'Race setup')
        self.controls.addTab(self._build_manual_page(), 'Manual drive')
        # Allow for larger system fonts without consuming the map on laptop screens.
        width = max(364, round(3.7 * self.logicalDpiX()))
        for spin in self.controls.findChildren(QDoubleSpinBox):
            spin.setButtonSymbols(QDoubleSpinBox.PlusMinus)
        for check in self.controls.findChildren(QCheckBox):
            check.setPalette(self.palette())
        self.controls.setFixedWidth(width)
        self.controls.tabBar().setFixedWidth(width)
        body.addWidget(self.controls)

        monitor = QSplitter(Qt.Vertical)
        monitor.setChildrenCollapsible(False)
        monitor.setHandleWidth(10)
        monitor.addWidget(self._build_monitor())
        monitor.addWidget(self._build_history())
        monitor.setStretchFactor(0, 1)
        monitor.setStretchFactor(1, 0)
        monitor.setSizes([520, 155])
        body.addWidget(monitor, 1)

        self.controls.currentChanged.connect(self._on_page_changed)
        self.cmb_exec.currentIndexChanged.connect(self._sync_controls)
        self._sync_controls()
        self._append_log('[Ready] Select a preset or adjust the run settings. Space triggers E-STOP.')

    def _build_header(self, root: QVBoxLayout) -> None:
        top = self._panel()
        tl = QHBoxLayout(top)
        tl.setContentsMargins(10, 9, 10, 9)
        tl.setSpacing(6)
        mark = QLabel()
        logo = QPixmap(32, 32)
        logo.fill(Qt.transparent)
        painter = QPainter(logo)
        painter.setRenderHint(QPainter.Antialiasing)
        for x, color in [(2, '#42d3fb'), (13, '#218abd')]:
            painter.setPen(QPen(QColor(color), 5, Qt.SolidLine, Qt.SquareCap, Qt.MiterJoin))
            painter.drawPolyline(QPolygonF([QPointF(x+2, 6), QPointF(x+11, 16), QPointF(x+2, 26)]))
        painter.end()
        mark.setPixmap(logo)
        tl.addWidget(mark)
        tl.addWidget(self._label('Run control', 'brand'))
        self.cmb_exec = QComboBox()
        self.cmb_exec.addItems(['Remote Pi 4', 'Local ROS 2'])
        self.cmb_pi_host = QComboBox()
        self.cmb_pi_host.setEditable(True)
        self.cmb_pi_host.setInsertPolicy(QComboBox.InsertAtTop)
        self.cmb_pi_host.setFixedWidth(176)
        self.cmb_pi_host.setToolTip('SSH target (user@host)')
        saved_host = _load_saved_pi_host()
        for host in dict.fromkeys([saved_host, 'amr@192.168.8.238', 'amr@172.20.10.3']):
            if host:
                self.cmb_pi_host.addItem(host)
        self.cmb_pi_host.setCurrentText(saved_host)
        self.cmb_pi_host.currentTextChanged.connect(lambda t: _save_pi_host(t) if '@' in t else None)
        self.btn_ssh = QPushButton('Test SSH')
        self.btn_ssh.clicked.connect(self.test_ssh_connection)
        self.btn_tools = QPushButton('Pi tools')
        self.btn_tools.setCheckable(True)
        self.lbl_conn = QLabel()
        btn_release = QPushButton('Release E-STOP')
        btn_release.clicked.connect(self.release_estop)
        btn_estop = QPushButton('E-STOP   [Space]')
        btn_estop.setObjectName('btnEstop')
        btn_estop.clicked.connect(self.trigger_estop)

        tl.addWidget(self.cmb_exec)
        tl.addWidget(self.cmb_pi_host)
        tl.addWidget(self.btn_ssh)
        tl.addWidget(self.btn_tools)
        tl.addStretch()
        tl.addWidget(self.lbl_conn)
        tl.addWidget(btn_release)
        tl.addWidget(btn_estop)
        root.addWidget(top)

        self.pi_tools = self._panel()
        tools = QHBoxLayout(self.pi_tools)
        self.txt_pi_ws = QLineEdit('~/MCT443s-AMR-Project/ros2_ws')
        tools.addWidget(self._label('Pi workspace'))
        tools.addWidget(self.txt_pi_ws, 1)
        btn_kill_pi = QPushButton('Stop all Pi ROS nodes')
        btn_kill_pi.setObjectName('danger')
        btn_kill_pi.setToolTip('Force-stop any leftover ROS 2 launch processes and nodes on the Pi')
        btn_kill_pi.clicked.connect(self.kill_remote_ros)
        tools.addWidget(btn_kill_pi)
        self.pi_tools.hide()
        self.btn_tools.toggled.connect(self.pi_tools.setVisible)
        root.addWidget(self.pi_tools)

    def _build_race_page(self) -> QWidget:
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(0)
        self.race_fields = QWidget()
        fields = QVBoxLayout(self.race_fields)
        fields.setContentsMargins(14, 12, 14, 8)
        fields.setSpacing(9)
        fields.addWidget(self._label('COMPETITION PRESETS', 'section'))
        presets = QGridLayout()
        presets.setSpacing(6)
        self.preset_buttons = {}
        for task, mode, lane, detect, clear in [
            (0, 'safe', 1, 0.60, 0.80), (0, 'fast', 1, 0.60, 0.80),
            (1, 'safe', 0, 0.90, 1.10), (1, 'fast', 0, 1.08, 1.28),
        ]:
            button = QPushButton(f'Task {task + 1}  ·  {mode.title()}')
            button.setObjectName('btnPreset')
            button.setCheckable(True)
            values = (task, mode, 10.02, lane, detect, clear)
            button.clicked.connect(lambda _, args=values: self._apply_preset(*args))
            self.preset_buttons[values] = button
            presets.addWidget(button, task, int(mode == 'fast'))
        fields.addLayout(presets)
        fields.addSpacing(3)
        fields.addWidget(self._label('RUN PARAMETERS', 'section'))
        self.cmb_task = QComboBox()
        self.cmb_task.addItems(['Task 1 · Single lane', 'Task 2 · Lane switching'])
        self.cmb_task.setCurrentIndex(1)
        self.cmb_task.currentIndexChanged.connect(self._on_task_changed)
        self.cmb_mode = QComboBox()
        self.cmb_mode.addItems(['fast', 'safe'])
        self.cmb_mode.currentTextChanged.connect(self._on_mode_changed)
        self.cmb_lane = QComboBox()
        self.cmb_lane.addItem('Auto-detect (3 tapes)', 0)
        self.cmb_lane.addItem('Right lane (+1)', 1)
        self.cmb_lane.addItem('Left lane (−1)', -1)
        cruise, switch = self._PROFILE_SPEEDS[self.cmb_mode.currentText()]
        self.spn_v_cruise = self._spin(0.20, 1.00, 0.02, cruise, ' m/s')
        self.spn_v_switch = self._spin(0.20, 0.85, 0.02, switch, ' m/s')
        self.spn_dist = self._spin(1.0, 20.0, 0.50, 10.02, ' m')
        self.spn_det = self._spin(0.30, 1.40, 0.02, 1.08, ' m')
        self.spn_clr = self._spin(0.40, 1.60, 0.02, 1.28, ' m')
        self.spn_det.setToolTip('ToF obstacle detection distance')
        self.spn_clr.setToolTip('ToF obstacle clear distance')
        params = QGridLayout()
        params.setHorizontalSpacing(8)
        params.setVerticalSpacing(6)
        for row, (name, combo) in enumerate([('Task', self.cmb_task), ('Start lane', self.cmb_lane)]):
            params.addWidget(self._label(name), row, 0)
            params.addWidget(combo, row, 1, 1, 3)
        for i, (name, control) in enumerate([
            ('Profile', self.cmb_mode), ('Length', self.spn_dist),
            ('Cruise', self.spn_v_cruise), ('Switch', self.spn_v_switch),
            ('Detect', self.spn_det), ('Clear', self.spn_clr),
        ]):
            row, col = 2 + i // 2, 2 * (i % 2)
            params.addWidget(self._label(name), row, col)
            params.addWidget(control, row, col + 1)
        params.setColumnStretch(1, 1)
        params.setColumnStretch(3, 1)
        fields.addLayout(params)
        for combo in (self.cmb_task, self.cmb_mode, self.cmb_lane):
            combo.currentIndexChanged.connect(self._sync_preset)
        for spin in (self.spn_v_cruise, self.spn_v_switch, self.spn_dist, self.spn_det, self.spn_clr):
            spin.valueChanged.connect(self._sync_preset)
        self._sync_preset()

        fields.addSpacing(3)
        fields.addWidget(self._label('TELEMETRY', 'section'))
        self.chk_zero_dds = QCheckBox('Race mode  ·  No Wi-Fi DDS')
        self.chk_zero_dds.setChecked(True)
        self.chk_zero_dds.setToolTip('Keep ROS 2 on the Pi. State, timer and lane updates use SSH.')
        self.chk_zero_dds.toggled.connect(self._on_zero_dds_toggled)
        self.chk_live_video = QCheckBox('Live BEV camera during run')
        self.chk_live_video.setToolTip('Uses DDS and turns off race mode.')
        self.chk_live_video.toggled.connect(self._on_live_video_toggled)
        self.chk_record_csv = QCheckBox('Save telemetry CSV')
        self.chk_record_csv.setChecked(True)
        self.telemetry_hint = self._label('')
        self.telemetry_hint.setWordWrap(True)
        for control in (self.chk_zero_dds, self.chk_live_video, self.chk_record_csv, self.telemetry_hint):
            fields.addWidget(control)
        fields.addStretch()
        layout.addWidget(self._scroll_page(self.race_fields), 1)

        divider = QFrame()
        divider.setObjectName('divider')
        divider.setFixedHeight(1)
        layout.addWidget(divider)
        actions = QGridLayout()
        actions.setContentsMargins(12, 10, 12, 12)
        actions.setSpacing(8)
        self.btn_preview = QPushButton('Camera check  ·  Motors off')
        self.btn_preview.setObjectName('btnPreview')
        self.btn_preview.setToolTip('Check tape alignment and lane detection. Launching a run stops the preview.')
        self.btn_preview.clicked.connect(self.toggle_camera_preview)
        self.btn_go = QPushButton('▶   Launch run')
        self.btn_go.setObjectName('btnGo')
        self.btn_go.clicked.connect(self.launch_run)
        self.btn_stop = QPushButton('■   Stop')
        self.btn_stop.setObjectName('btnStop')
        self.btn_stop.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.btn_stop.clicked.connect(self.stop_active_process)
        actions.addWidget(self.btn_preview, 0, 0, 1, 2)
        actions.addWidget(self.btn_go, 1, 0)
        actions.addWidget(self.btn_stop, 1, 1)
        actions.setColumnStretch(0, 2)
        actions.setColumnStretch(1, 1)
        layout.addLayout(actions)
        return page

    @staticmethod
    def _spin(low: float, high: float, step: float, value: float, suffix: str) -> QDoubleSpinBox:
        spin = QDoubleSpinBox()
        spin.setRange(low, high)
        spin.setSingleStep(step)
        spin.setValue(value)
        spin.setSuffix(suffix)
        return spin

    def _build_manual_page(self) -> QWidget:
        self.manual_fields = QWidget()
        ml = QVBoxLayout(self.manual_fields)
        ml.setContentsMargins(12, 12, 12, 12)
        ml.setSpacing(7)
        ml.addWidget(self._label('MANUAL DRIVE', 'section'))

        self.btn_bridge = QPushButton('Start manual bridge')
        self.btn_bridge.setObjectName('btnPreview')
        self.btn_bridge.setToolTip(
            'Starts ESP32 bridge + encoder/ToF calibration + obstacle_node + EKF IMU fusion on Pi '
            '(no task autonomy) for accurate manual driving and Go-To (x, y, θ).'
        )
        self.btn_bridge.clicked.connect(self.toggle_bridge_only)
        ml.addWidget(self.btn_bridge)

        tof_row = QHBoxLayout()
        self.chk_tof_guard = QCheckBox('ToF stop below')
        self.chk_tof_guard.setChecked(True)
        self.chk_tof_guard.setObjectName('guard')
        self.chk_tof_guard.setToolTip(
            'Blocks forward motion (D-pad & Go-To) if ToF sees an obstacle closer than this distance; '
            'reverse and in-place turning remain allowed.'
        )
        self.spn_tof_guard = self._spin(0.15, 1.00, 0.05, 0.35, ' m')
        self.chk_tof_guard.toggled.connect(lambda _=False: self._sync_tof_guard())
        self.spn_tof_guard.valueChanged.connect(lambda _=0.0: self._sync_tof_guard())
        self.lbl_tof_guard = QLabel('OK')
        self.lbl_tof_guard.setStyleSheet('color:#22c55e; font-size:8.5pt; font-weight:bold;')
        tof_row.addWidget(self.chk_tof_guard)
        tof_row.addWidget(self.spn_tof_guard)
        tof_row.addStretch(1)
        tof_row.addWidget(self.lbl_tof_guard)
        ml.addLayout(tof_row)

        arm_row = QHBoxLayout()
        self.chk_arm_teleop = QCheckBox('Arm drive')
        self.chk_arm_teleop.setToolTip('Switching to Race setup disarms manual drive.')
        self.chk_arm_teleop.setObjectName('arm')
        self.chk_arm_teleop.toggled.connect(self._on_teleop_arm_toggled)
        self.chk_latch_teleop = QCheckBox('Latch')
        self.chk_latch_teleop.setToolTip('Checked = click once to hold speed; Unchecked = hold button/key to move.')
        self.lbl_teleop_subs = QLabel('disarmed')
        self.lbl_teleop_subs.setStyleSheet('color:#64748b; font-size:8.5pt;')
        arm_row.addWidget(self.chk_arm_teleop)
        arm_row.addWidget(self.chk_latch_teleop)
        arm_row.addStretch(1)
        arm_row.addWidget(self.lbl_teleop_subs)
        ml.addLayout(arm_row)

        spd_row = QHBoxLayout()
        self.spn_man_v = self._spin(0.08, 0.74, 0.05, 0.30, ' m/s')
        self.spn_man_w = self._spin(MIN_TURN_RADPS, MAX_TURN_RADPS, 0.20, 2.00, ' rad/s')
        self.spn_man_w.setToolTip(
            f'Manual rotation rate or Go-To angular speed limit (Go-To floor {MIN_GOTO_TURN_RADPS:.2f} rad/s). '
            'Positive is CCW. Skid-steer breakaway on floor is ~0.42 rad/s.'
        )
        self.spn_man_w.valueChanged.connect(self.ros_node.update_turn_rate)
        spd_row.addWidget(self._label('Speed'))
        spd_row.addWidget(self.spn_man_v)
        spd_row.addWidget(self._label('Turn'))
        spd_row.addWidget(self.spn_man_w)
        ml.addLayout(spd_row)
        self.lbl_turn_rate = self._label('')
        self.lbl_turn_rate.setToolTip('Rotation in rad/s. EKF uses filtered odometry. ENC uses wheel odometry.')
        ml.addWidget(self.lbl_turn_rate)

        dpad = QGridLayout()
        dpad.setSpacing(4)
        self.teleop_btns: list[QPushButton] = []

        def _mk_drive_btn(label: str, v_sign: float, w_sign: float) -> QPushButton:
            b = QPushButton(label)
            b.setEnabled(False)
            b.setFocusPolicy(Qt.NoFocus)
            b.setMinimumHeight(32)
            if v_sign == 0.0 and w_sign == 0.0:
                b.setObjectName('btnStop')
                b.clicked.connect(self._teleop_stop)
            else:
                b.pressed.connect(lambda vs=v_sign, ws=w_sign: self._teleop_press(vs, ws))
                b.released.connect(self._teleop_release)
            self.teleop_btns.append(b)
            return b

        dpad.addWidget(_mk_drive_btn('▲ W · Fwd', +1.0, 0.0), 0, 1)
        dpad.addWidget(_mk_drive_btn('↺ A · CCW', 0.0, +1.0), 1, 0)
        dpad.addWidget(_mk_drive_btn('■ STOP', 0.0, 0.0), 1, 1)
        dpad.addWidget(_mk_drive_btn('↻ D · CW', 0.0, -1.0), 1, 2)
        dpad.addWidget(_mk_drive_btn('▼ S · Rev', -1.0, 0.0), 2, 1)
        ml.addLayout(dpad)
        ml.addWidget(self._label('WASD or arrows to drive  ·  X to stop'))

        # ---- Go-To Pose (x, y, theta) Manual Testing ----
        sep = QFrame()
        sep.setFixedHeight(1)
        sep.setObjectName('divider')
        ml.addWidget(sep)
        ml.addWidget(self._label('GO TO POSE', 'section'))

        gt_grid = QGridLayout()
        gt_grid.setSpacing(6)
        self.spn_gt_x = self._spin(-5.0, 10.0, 0.10, 1.00, ' m')
        self.spn_gt_y = self._spin(-5.0, 5.0, 0.10, 0.00, ' m')
        self.spn_gt_th = self._spin(-180.0, 180.0, 15.0, 0.0, ' °')
        self.spn_gt_th.setDecimals(0)

        gt_grid.addWidget(QLabel('X (fwd):'), 0, 0)
        gt_grid.addWidget(self.spn_gt_x, 0, 1)
        gt_grid.addWidget(QLabel('Y (left):'), 0, 2)
        gt_grid.addWidget(self.spn_gt_y, 0, 3)
        gt_grid.addWidget(QLabel('θ (CCW):'), 1, 0)
        gt_grid.addWidget(self.spn_gt_th, 1, 1)
        self.chk_gt_match_th = QCheckBox('Match θ')
        self.chk_gt_match_th.setChecked(True)
        self.chk_gt_match_th.setToolTip('Uncheck to drive to (X, Y) only and ignore final heading θ.')
        self.chk_gt_rel = QCheckBox('Relative')
        self.chk_gt_rel.setChecked(True)
        self.chk_gt_rel.setToolTip('Checked = relative to current pose; Unchecked = absolute odom coordinates.')
        gt_grid.addWidget(self.chk_gt_match_th, 1, 2)
        gt_grid.addWidget(self.chk_gt_rel, 1, 3)
        ml.addLayout(gt_grid)

        gt_btns = QHBoxLayout()
        self.btn_goto_go = QPushButton('Go to pose')
        self.btn_goto_go.setObjectName('btnGo')
        self.btn_goto_go.setEnabled(False)
        self.btn_goto_go.clicked.connect(self._start_goto_pose)
        self.btn_goto_cancel = QPushButton('■ Cancel')
        self.btn_goto_cancel.setObjectName('btnStop')
        self.btn_goto_cancel.setEnabled(False)
        self.btn_goto_cancel.clicked.connect(self._cancel_goto_pose)
        self.teleop_btns.extend([self.btn_goto_go, self.btn_goto_cancel])
        gt_btns.addWidget(self.btn_goto_go, 2)
        gt_btns.addWidget(self.btn_goto_cancel, 1)
        ml.addLayout(gt_btns)

        self.lbl_goto_status = QLabel('Go-To: Idle')
        self.lbl_goto_status.setStyleSheet('color:#94a3b8; font-size:8.5pt; font-family:Monospace;')
        ml.addWidget(self.lbl_goto_status)

        self.lbl_man_pose = QLabel('Pose: X=+0.00m  Y=+0.00m  θ=+0°')
        self.lbl_man_pose.setWordWrap(True)
        self.lbl_man_pose.setStyleSheet('color:#7dd3fc; font-size:8.5pt; font-family:Monospace; font-weight:bold;')
        ml.addWidget(self.lbl_man_pose)

        pose_btns = QHBoxLayout()
        btn_zero_pose = QPushButton('Zero pose')
        btn_zero_pose.clicked.connect(self._zero_manual_pose)
        self.btn_ret_origin = QPushButton('Return to origin')
        self.btn_ret_origin.setEnabled(False)
        self.btn_ret_origin.clicked.connect(self._return_to_origin)
        self.teleop_btns.append(self.btn_ret_origin)
        pose_btns.addWidget(btn_zero_pose)
        pose_btns.addWidget(self.btn_ret_origin)
        ml.addLayout(pose_btns)

        ml.addStretch()
        self.lbl_goto_status.setWordWrap(True)
        return self._scroll_page(self.manual_fields)

    def _build_monitor(self) -> QWidget:
        monitor = QWidget()
        column = QVBoxLayout(monitor)
        column.setContentsMargins(0, 0, 0, 0)
        column.setSpacing(10)

        self.race_summary = self._panel()
        summary = QGridLayout(self.race_summary)
        summary.setContentsMargins(16, 12, 16, 13)
        summary.setHorizontalSpacing(22)
        summary.setVerticalSpacing(5)
        self.lbl_fsm = self._label('Idle', 'readout')
        self.lbl_timer = self._label('00.00 s', 'readout')
        self.lbl_timer.setStyleSheet('color:#65deff;')
        self.lbl_progress = self._label('', 'metric')
        self.lbl_percent = self._label('', 'caption')
        self.prog_track = QProgressBar()
        self.prog_track.setTextVisible(False)
        self.prog_track.setFixedHeight(6)
        summary.addWidget(self._label('RUN STATE', 'section'), 0, 0)
        summary.addWidget(self.lbl_fsm, 1, 0)
        summary.addWidget(self._label('ELAPSED', 'section'), 0, 1)
        summary.addWidget(self.lbl_timer, 1, 1)
        summary.setColumnStretch(2, 1)
        summary.addWidget(self.lbl_progress, 0, 2)
        summary.addWidget(self.lbl_percent, 0, 3)
        summary.addWidget(self.prog_track, 1, 2, 1, 2)
        column.addWidget(self.race_summary)

        self.telemetry = QWidget()
        grid = QGridLayout(self.telemetry)
        grid.setContentsMargins(0, 0, 0, 0)
        grid.setSpacing(8)
        self.cards: dict[str, QLabel] = {}
        for index, (key, title) in enumerate([
            ('lane', 'Active lane'), ('vel', 'Linear / angular velocity'), ('tof', 'ToF distance'),
            ('ey', 'Lateral error / RMSE'), ('epsi', 'Heading error / confidence'), ('sw', 'Switches / minimum ToF'),
        ]):
            box = self._panel()
            stack = QVBoxLayout(box)
            stack.setContentsMargins(13, 8, 13, 9)
            stack.setSpacing(4)
            stack.addWidget(self._label(title))
            self.cards[key] = self._label('—', 'metric')
            stack.addWidget(self.cards[key])
            grid.addWidget(box, index // 3, index % 3)
            grid.setColumnStretch(index % 3, 1)
        column.addWidget(self.telemetry)

        views = QHBoxLayout()
        views.setSpacing(10)
        column.addLayout(views, 1)
        self.gb_map = self._panel()
        ml = QVBoxLayout(self.gb_map)
        ml.setContentsMargins(6, 7, 6, 6)
        ml.setSpacing(6)
        self.track_bar = QWidget()
        bar = QHBoxLayout(self.track_bar)
        bar.setContentsMargins(7, 3, 7, 4)
        bar.addWidget(self._label('TRACK VIEW', 'section'))
        bar.addStretch()
        for title, color in [('Follow', '#10b981'), ('Switch', '#f99847'), ('Settle', '#38bdf8'), ('Obstacle', '#f87171')]:
            label = self._label(f'●  {title}')
            label.setStyleSheet(f'color:{color};')
            bar.addSpacing(6)
            bar.addWidget(label)
        ml.addWidget(self.track_bar)

        self.manual_map_bar = QWidget()
        mmb = QHBoxLayout(self.manual_map_bar)
        mmb.setContentsMargins(7, 0, 2, 0)
        mmb.addWidget(self._label('WALL MAP', 'section'))
        mmb.addSpacing(8)
        mmb.addWidget(self._label('Drag to pan  ·  Scroll to zoom'))
        mmb.addStretch()
        for title, action in [('Fit map', lambda: self.manual_map_canvas.reset_view()),
                              ('Clear walls', self._clear_manual_walls)]:
            button = QPushButton(title)
            button.setFocusPolicy(Qt.NoFocus)
            button.clicked.connect(action)
            mmb.addWidget(button)
        self.manual_map_bar.hide()
        ml.addWidget(self.manual_map_bar)
        self.map_stack = QStackedWidget()
        self.track_canvas = TrackCanvas()
        self.manual_map_canvas = ManualMapCanvas()
        self.map_stack.addWidget(self.track_canvas)
        self.map_stack.addWidget(self.manual_map_canvas)
        ml.addWidget(self.map_stack, 1)
        views.addWidget(self.gb_map, 3)

        self.gb_bev = self._panel()
        camera = QVBoxLayout(self.gb_bev)
        camera.addWidget(self._label('BEV CAMERA', 'section'))
        self.lbl_video = self._label('Waiting for camera…')
        self.lbl_video.setAlignment(Qt.AlignCenter)
        self.lbl_video.setWordWrap(True)
        self.lbl_video.setMinimumSize(180, 140)
        self.lbl_video.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Ignored)
        self.lbl_video.setStyleSheet('background:#070d19;')
        camera.addWidget(self.lbl_video, 1)
        self.gb_bev.hide()
        views.addWidget(self.gb_bev, 2)
        return monitor

    def _build_history(self) -> QTabWidget:
        self.history = QTabWidget()
        self.history.setMinimumHeight(114)
        self.txt_log = QPlainTextEdit()
        self.txt_log.setReadOnly(True)
        self.txt_log.setMaximumBlockCount(1500)
        self.history.addTab(self.txt_log, 'Console')
        self.tbl_runs = QTableWidget(0, 10)
        self.tbl_runs.setHorizontalHeaderLabels([
            '#', 'Task', 'Mode', 'Start', 'Time (s)', 'End X', 'Sw', 'RMSE', 'Max |e_y|', 'Result',
        ])
        header = self.tbl_runs.horizontalHeader()
        header.setSectionResizeMode(QHeaderView.ResizeToContents)
        header.setStretchLastSection(True)
        self.tbl_runs.verticalHeader().hide()
        self.tbl_runs.setShowGrid(False)
        self.tbl_runs.setMinimumHeight(68)
        self.tbl_runs.setAlternatingRowColors(True)
        self.tbl_runs.setEditTriggers(QTableWidget.NoEditTriggers)
        self.tbl_runs.setSelectionBehavior(QTableWidget.SelectRows)
        self.history.addTab(self.tbl_runs, 'Scorecard (0)')
        clear = QPushButton('Clear scorecard')
        clear.clicked.connect(self._clear_scorecard)
        self.history.setCornerWidget(clear)
        clear.hide()
        self.history.currentChanged.connect(lambda index: clear.setVisible(index == 1))
        return self.history

    def _on_page_changed(self, index: int) -> None:
        # Never leave latched drive commands running behind another page.
        if index == 0:
            self.chk_arm_teleop.setChecked(False)
        self._sync_map_view_mode(index == 1)
        self._sync_controls()

    def _zero_dds(self) -> bool:
        return self.cmb_exec.currentIndex() == 0 and self.chk_zero_dds.isChecked()

    def _sync_controls(self) -> None:
        remote = self.cmb_exec.currentIndex() == 0
        pending = self._pending_launch_after_preview
        running = self._proc_kind == 'run'
        idle = self._proc_kind == 'none' and not pending
        self.cmb_exec.setEnabled(idle)
        self.cmb_pi_host.setEnabled(idle)
        self.txt_pi_ws.setEnabled(idle)
        if not remote:
            self.btn_tools.setChecked(False)
        for widget in (self.cmb_pi_host, self.btn_ssh, self.btn_tools, self.chk_zero_dds):
            widget.setVisible(remote)
        self.controls.setTabEnabled(1, not running and self._proc_kind != 'preview' and not pending)
        for widget in (*self.preset_buttons.values(), self.cmb_task, self.cmb_mode, self.cmb_lane,
                       self.spn_v_cruise, self.spn_v_switch, self.spn_dist, self.spn_det, self.spn_clr,
                       self.chk_zero_dds, self.chk_record_csv):
            widget.setEnabled(not running and not pending)
        self.chk_live_video.setEnabled(not pending and not (running and self._zero_dds()))
        self.btn_go.setEnabled(not running and not pending)
        self.btn_stop.setEnabled(not idle)
        self.btn_stop.setText('Cancel' if pending else '■   Stop')
        self.btn_preview.setEnabled(not running and not pending and self._proc_kind != 'bridge')
        self.btn_bridge.setEnabled(idle or (self._proc_kind == 'bridge' and not pending))
        self.telemetry_hint.setText(
            'SSH updates only. CSV has limited sensor data.'
            if self._zero_dds() else 'Live telemetry uses DDS.'
        )

    def _sync_preset(self) -> None:
        mode = self.cmb_mode.currentText()
        values = (self.cmb_task.currentIndex(), mode, self.spn_dist.value(),
                  self.cmb_lane.currentData(), self.spn_det.value(), self.spn_clr.value())
        speeds = (self.spn_v_cruise.value(), self.spn_v_switch.value())
        for preset, button in self.preset_buttons.items():
            button.setChecked(values == preset and speeds == self._PROFILE_SPEEDS[mode])

    # ------------------------------------------------------------------
    # Presets & Controls
    # ------------------------------------------------------------------
    def _apply_preset(
        self, task_idx: int, mode: str, dist_m: float, lane_val: int, det_m: float, clr_m: float
    ) -> None:
        self.cmb_task.setCurrentIndex(task_idx)
        self.cmb_mode.setCurrentText(mode)
        self._on_mode_changed(mode)
        self.spn_dist.setValue(dist_m)
        li = self.cmb_lane.findData(lane_val)
        if li >= 0:
            self.cmb_lane.setCurrentIndex(li)
        self.spn_det.setValue(det_m)
        self.spn_clr.setValue(clr_m)
        self._sync_preset()
        self._append_log(
            f'[Preset] Task {task_idx + 1} | mode={mode} | dist={dist_m:.2f}m | '
            f'lane={lane_val} | ToF={det_m:.2f}/{clr_m:.2f}m'
        )

    def _pi_host(self) -> str:
        return self.cmb_pi_host.currentText().strip()

    _PROFILE_SPEEDS = {'fast': (0.80, 0.65), 'safe': (0.55, 0.36)}

    def _on_mode_changed(self, mode: str) -> None:
        cruise, switch = self._PROFILE_SPEEDS[mode]
        self.spn_v_cruise.setValue(cruise)
        self.spn_v_switch.setValue(switch)

    def _on_task_changed(self, idx: int) -> None:
        self.ros_node.set_two_lanes(idx == 1)
        if idx == 1:  # Task 2
            self.spn_det.setValue(1.08)
            self.spn_clr.setValue(1.28)
            self.cmb_lane.setCurrentIndex(0)  # Auto (0)
        else:  # Task 1
            self.spn_det.setValue(0.60)
            self.spn_clr.setValue(0.80)
            li = self.cmb_lane.findData(1)
            if li >= 0:
                self.cmb_lane.setCurrentIndex(li)

    # ------------------------------------------------------------------
    # Manual Test Drive (Safe Gated Teleop)
    # ------------------------------------------------------------------
    def _on_teleop_arm_toggled(self, armed: bool) -> None:
        if armed and self._proc_kind == 'run':
            self.chk_arm_teleop.blockSignals(True)
            self.chk_arm_teleop.setChecked(False)
            self.chk_arm_teleop.blockSignals(False)
            self._append_log('[Manual] Cannot arm Manual Drive while an autonomous race is running!')
            return
        self.ros_node.set_teleop_armed(armed)
        for b in self.teleop_btns:
            b.setEnabled(armed)
        if armed:
            self.ros_node.publish_estop(False)
            self._append_log('[Manual] ARMED (/cmd_vel active — use D-pad or W/A/S/D keys; SPACE = E-STOP).')
        else:
            self._held_drive_keys.clear()
            self._append_log('[Manual] DISARMED (/cmd_vel publisher destroyed — zero conflict with autonomy).')

    def _teleop_press(self, v_sign: float, w_sign: float) -> None:
        if not self.chk_arm_teleop.isChecked():
            return
        self.ros_node.set_teleop_cmd(v_sign * self.spn_man_v.value(), w_sign * self.spn_man_w.value())

    def _teleop_release(self) -> None:
        if not self.chk_latch_teleop.isChecked():
            self.ros_node.set_teleop_cmd(0.0, 0.0)

    def _teleop_stop(self) -> None:
        self._held_drive_keys.clear()
        self.ros_node.set_teleop_cmd(0.0, 0.0)

    def _apply_held_drive_keys(self) -> None:
        if not self.chk_arm_teleop.isChecked():
            return
        keys = self._held_drive_keys
        v_sign = (1.0 if (Qt.Key_W in keys or Qt.Key_Up in keys) else 0.0) - (
            1.0 if (Qt.Key_S in keys or Qt.Key_Down in keys) else 0.0
        )
        w_sign = (1.0 if (Qt.Key_A in keys or Qt.Key_Left in keys) else 0.0) - (
            1.0 if (Qt.Key_D in keys or Qt.Key_Right in keys) else 0.0
        )
        self._teleop_press(v_sign, w_sign)

    def _start_goto_pose(self) -> None:
        if not self.chk_arm_teleop.isChecked():
            self._append_log('[Go-To] ARM Manual Drive first!')
            return
        if self._proc_kind == 'run':
            self._append_log('[Go-To] Stop the autonomous race before using Manual Go-To Pose.')
            return
        ok, msg = self.ros_node.start_goto_pose(
            x_m=self.spn_gt_x.value(),
            y_m=self.spn_gt_y.value(),
            theta_deg=self.spn_gt_th.value(),
            match_theta=self.chk_gt_match_th.isChecked(),
            relative=self.chk_gt_rel.isChecked(),
            v_max=self.spn_man_v.value(),
            w_max=self.spn_man_w.value(),
        )
        self._append_log(('[Go-To] ' if ok else '[Go-To ERROR] ') + msg)

    def _sync_tof_guard(self) -> None:
        self.ros_node.set_tof_guard(self.chk_tof_guard.isChecked(), self.spn_tof_guard.value())

    def _zero_manual_pose(self) -> None:
        self.ros_node.zero_manual_pose()
        self.manual_map_canvas.reset_view()
        self._append_log('[Manual] Pose zeroed to (0.00, 0.00, 0°) and 2D manual map cleared.')

    def _clear_manual_walls(self) -> None:
        self.ros_node.clear_manual_walls()
        self._append_log('[Manual] Cleared scanned ToF walls from 2D map.')

    def _sync_map_view_mode(self, is_manual: bool) -> None:
        if is_manual == self._manual_map_active:
            return
        self._manual_map_active = is_manual
        self.ros_node.set_manual_mode(is_manual)
        self.map_stack.setCurrentIndex(1 if is_manual else 0)
        self.manual_map_bar.setVisible(is_manual)
        self.track_bar.setVisible(not is_manual)
        self.race_summary.setVisible(not is_manual)
        self.telemetry.setVisible(not is_manual)
        if is_manual:
            self.manual_map_canvas.reset_view()

    def _return_to_origin(self) -> None:
        if not self.chk_arm_teleop.isChecked():
            self._append_log('[Go-To] ARM Manual Drive first!')
            return
        if self._proc_kind == 'run':
            self._append_log('[Go-To] Stop the autonomous race first.')
            return
        ok, msg = self.ros_node.start_goto_pose(
            x_m=0.0, y_m=0.0, theta_deg=0.0,
            match_theta=self.chk_gt_match_th.isChecked(),
            relative=False,
            v_max=self.spn_man_v.value(),
            w_max=self.spn_man_w.value(),
        )
        self._append_log(('[Go-To Origin] ' if ok else '[Go-To ERROR] ') + msg)

    def _cancel_goto_pose(self) -> None:
        self.ros_node.cancel_goto_pose('Cancelled')
        self._append_log('[Go-To] Cancelled (robot stopped).')

    @staticmethod
    def _is_spinbox_widget(widget: Optional[QWidget]) -> bool:
        return isinstance(widget, QDoubleSpinBox) or (
            isinstance(widget, QLineEdit) and isinstance(widget.parent(), QDoubleSpinBox)
        )

    @staticmethod
    def _is_plain_text_editor(widget: Optional[QWidget]) -> bool:
        return isinstance(widget, QLineEdit) and not isinstance(widget.parent(), QDoubleSpinBox)

    def eventFilter(self, obj, event) -> bool:
        if obj is self and event.type() == QEvent.WindowDeactivate:
            if self._held_drive_keys:
                self._held_drive_keys.clear()
                self._teleop_release()
            return super().eventFilter(obj, event)

        # Intercept safety and manual-drive keys before child widgets (scroll areas, tabs, buttons,
        # or numeric spinboxes) swallow them or move focus unexpectedly.
        if (event.type() in (QEvent.KeyPress, QEvent.KeyRelease)
                and isinstance(obj, QWidget) and (obj is self or self.isAncestorOf(obj))):
            is_press = event.type() == QEvent.KeyPress
            fresh_press = is_press and not event.isAutoRepeat()
            k = event.key()
            if k == Qt.Key_Space:
                if fresh_press:
                    self._held_drive_keys.clear()
                    self.trigger_estop()
                return True
            if (k == Qt.Key_X and self.chk_arm_teleop.isChecked()
                    and event.modifiers() == Qt.NoModifier):
                if fresh_press:
                    self._teleop_stop()
                return True

            focus = self.focusWidget()
            if (is_press and k in (Qt.Key_Return, Qt.Key_Enter)
                    and focus in (self.spn_man_v, self.spn_man_w, self.spn_man_v.lineEdit(), self.spn_man_w.lineEdit())):
                spin = focus.parent() if isinstance(focus, QLineEdit) else focus
                if isinstance(spin, QDoubleSpinBox):
                    spin.interpretText()
                    spin.clearFocus()
                return True

            if self.chk_arm_teleop.isChecked() and event.modifiers() == Qt.NoModifier:
                wasd = k in (Qt.Key_W, Qt.Key_S, Qt.Key_A, Qt.Key_D)
                arrows = k in (Qt.Key_Up, Qt.Key_Down, Qt.Key_Left, Qt.Key_Right)
                if not is_press and k in self._held_drive_keys:
                    if event.isAutoRepeat():
                        return True
                    self._held_drive_keys.discard(k)
                    if self._held_drive_keys:
                        self._apply_held_drive_keys()
                    else:
                        self._teleop_release()
                    return True
                allow_drive = (wasd and not self._is_plain_text_editor(focus)) or (
                    arrows and not self._is_plain_text_editor(focus) and not self._is_spinbox_widget(focus)
                )
                if allow_drive:
                    if event.isAutoRepeat():
                        return True
                    if is_press:
                        self._held_drive_keys.add(k)
                        self._apply_held_drive_keys()
                    return True
        return super().eventFilter(obj, event)

    def toggle_bridge_only(self) -> None:
        if self.active_proc is not None:
            if self._proc_kind == 'bridge':
                self.stop_active_process()
                return
            self._append_log('[Manual] Stop the currently running process before starting ESP32 Bridge.')
            return

        self.ros_node.publish_estop(False)
        self.ros_node.reset_run_stats()
        is_remote = self.cmb_exec.currentIndex() == 0
        ws_raw = self.txt_pi_ws.text().strip() if is_remote else os.path.join(self.repo_root, 'ros2_ws')

        det_d = self.spn_tof_guard.value()
        clr_d = min(1.30, det_d + 0.10)
        bridge_group = (
            f'WS_ABS=$(eval echo {ws_raw}) && CFG_DIR="${{WS_ABS}}/src/amr_robot/config" && '
            "trap 'kill 0' INT TERM EXIT; "
            'ros2 run tf2_ros static_transform_publisher --frame-id base_footprint --child-frame-id imu_link >/dev/null 2>&1 & '
            'ros2 run amr_robot encoder_filter_node --mode filter '
            '--input-topic /wheel/odom_unfiltered --output-topic /wheel/odom_raw '
            '--yaml "${CFG_DIR}/encoder_calib.yaml" --ros-args -p publish_tf:=false & '
            'ros2 run amr_robot tof_calib_node --mode apply --yaml "${CFG_DIR}/tof_calib.yaml" & '
            f'ros2 run amr_robot obstacle_node --ros-args -p detect_distance_m:={det_d:.2f} '
            f'-p clear_distance_m:={clr_d:.2f} -p confirm_samples:=7 & '
            'ros2 run robot_localization ekf_node --ros-args -r __node:=ekf_filter_node '
            '--params-file "${CFG_DIR}/ekf.yaml" & '
            'ros2 run amr_robot goto_pose_node & '
            'ros2 run amr_robot esp32_bridge_node --ros-args -p odom_topic:=/wheel/odom_unfiltered '
            '-p tof_topic:=/tof/range_raw -p publish_tf:=false'
        )

        if is_remote:
            host = self._pi_host()
            dds_env = _build_remote_dds_exports(host)
            remote_sh = (
                f'{_REMOTE_KILL_CMD}; '
                f'{dds_env} && '
                f'source /opt/ros/jazzy/setup.bash && '
                f'source {ws_raw}/install/setup.bash && '
                f'{bridge_group}'
            )
            cmd = [
                'ssh', '-tt', '-o', 'ConnectTimeout=5',
                '-o', 'StrictHostKeyChecking=accept-new',
                '-o', 'ServerAliveInterval=3', '-o', 'ServerAliveCountMax=2',
                host, f'bash -lc {shlex.quote(remote_sh)}',
            ]
        else:
            local_sh = (
                f'source /opt/ros/jazzy/setup.bash && '
                f'source "{self.repo_root}/ros2_ws/install/setup.bash" && {bridge_group}'
            )
            cmd = ['bash', '-lc', local_sh]

        self._append_log('[Manual] Starting ESP32 Bridge + EKF (IMU+Encoders) + ToF Guard on Pi (autonomy OFF)...')
        try:
            self.active_proc = subprocess.Popen(
                cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                text=True, bufsize=1, preexec_fn=os.setsid,
            )
        except Exception as exc:
            self._append_log(f'[ERROR] Bridge launch failed: {exc}')
            self.active_proc = None
            return

        self._proc_kind = 'bridge'
        self._sync_controls()
        self.btn_bridge.setText('■   Stop manual bridge')
        self.btn_bridge.setObjectName('btnPreviewActive')
        self.btn_bridge.style().unpolish(self.btn_bridge)
        self.btn_bridge.style().polish(self.btn_bridge)
        threading.Thread(target=self._stream_proc, args=(self.active_proc,), daemon=True).start()

    def _on_zero_dds_toggled(self, checked: bool) -> None:
        if checked and self.chk_live_video.isChecked():
            self.chk_live_video.blockSignals(True)
            self.chk_live_video.setChecked(False)
            self.chk_live_video.blockSignals(False)
            if self._proc_kind != 'preview':
                self.ros_node.set_video_enabled(False)
                self.gb_bev.setVisible(False)
            self._append_log('[Mode] Race Mode (Zero Wi-Fi DDS) enabled -> disabled live camera stream during motion.')

        self._sync_controls()

    def _on_live_video_toggled(self, checked: bool) -> None:
        if checked and self.chk_zero_dds.isChecked():
            self.chk_zero_dds.blockSignals(True)
            self.chk_zero_dds.setChecked(False)
            self.chk_zero_dds.blockSignals(False)
            self._append_log('[Mode] Live BEV Camera during motion enabled -> switched to BEST_EFFORT DDS mode.')
        if self._proc_kind == 'run':
            self.ros_node.set_video_enabled(checked)
            self.lbl_video.setText('Waiting for camera…')
            self.gb_bev.setVisible(checked)
        self._sync_controls()

    def toggle_camera_preview(self) -> None:
        if self.active_proc is not None:
            if self._proc_kind == 'preview':
                self._stop_preview_and_cleanup()
                return
            self._append_log('[Preview] Cannot start camera preview while a race run is active.')
            return

        self.ros_node.reset_run_stats()
        self.gb_bev.setVisible(True)
        self.lbl_video.setPixmap(QPixmap())
        self.lbl_video.setText('Starting camera_node + lane_node on Pi...\n(Motors OFF — waiting for BEV stream)')
        self.ros_node.set_video_enabled(True)

        is_task2 = self.cmb_task.currentIndex() == 1
        track_lanes = 0 if is_task2 else 1
        bev_y_half = 0.42 if is_task2 else 0.36
        lane_val = int(self.cmb_lane.currentData()) if is_task2 else 1

        is_remote = self.cmb_exec.currentIndex() == 0
        ws_raw = self.txt_pi_ws.text().strip() if is_remote else os.path.join(self.repo_root, 'ros2_ws')

        # Resolve ~ cleanly inside the target shell so file:// camera_info_url gets an absolute path
        cam_cmd = (
            'ros2 run camera_ros camera_node --ros-args -r __node:=camera '
            '-p width:=320 -p height:=240 -p format:=RGB888 '
            '-p FrameDurationLimits:="[33333, 33333]" '
            '-p camera_info_url:="file://${CFG_DIR}/camera_calib.yaml" '
            '-r ~/image_raw:=/camera/image_raw -r ~/camera_info:=/camera/camera_info'
        )
        lane_cmd = (
            f'ros2 run amr_robot lane_node --ros-args '
            f'--params-file "${{CFG_DIR}}/lane_vision.yaml" '
            f'-p track_lanes:={track_lanes} -p bev_y_half_m:={bev_y_half}'
        )
        pub_lane_cmd = f'ros2 topic pub -r 2 /task/active_lane std_msgs/msg/Int8 "{{data: {lane_val}}}"'
        preview_group = (
            f'WS_ABS=$(eval echo {ws_raw}) && CFG_DIR="${{WS_ABS}}/src/amr_robot/config" && '
            f"trap 'kill 0' INT TERM EXIT; {cam_cmd} & {pub_lane_cmd} >/dev/null 2>&1 & {lane_cmd}"
        )

        if is_remote:
            host = self._pi_host()
            dds_env = _build_remote_dds_exports(host)
            remote_sh = (
                f'{_REMOTE_KILL_CMD}; '
                f'{dds_env} && '
                f'source /opt/ros/jazzy/setup.bash && '
                f'if [ -f ~/camera_ws/install/setup.bash ]; then source ~/camera_ws/install/setup.bash; fi && '
                f'source {ws_raw}/install/setup.bash && '
                f'{preview_group}'
            )
            cmd = [
                'ssh', '-tt', '-o', 'ConnectTimeout=5',
                '-o', 'StrictHostKeyChecking=accept-new',
                '-o', 'ServerAliveInterval=3', '-o', 'ServerAliveCountMax=2',
                host, f'bash -lc {shlex.quote(remote_sh)}',
            ]
        else:
            local_sh = (
                f'source /opt/ros/jazzy/setup.bash && '
                f'source "{self.repo_root}/ros2_ws/install/setup.bash" && '
                f'{preview_group}'
            )
            cmd = ['bash', '-lc', local_sh]

        self._append_log('[Preview] Starting Pre-Run Camera Check on Pi (camera_node + lane_node ONLY; motors OFF)...')
        try:
            self.active_proc = subprocess.Popen(
                cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                text=True, bufsize=1, preexec_fn=os.setsid,
            )
        except Exception as exc:
            self._append_log(f'[ERROR] Preview launch failed: {exc}')
            self.active_proc = None
            self.ros_node.set_video_enabled(False)
            self.gb_bev.setVisible(False)
            return

        self._proc_kind = 'preview'
        self._sync_controls()
        self.btn_preview.setText('■   Stop preview')
        self.btn_preview.setObjectName('btnPreviewActive')
        self.btn_preview.style().unpolish(self.btn_preview)
        self.btn_preview.style().polish(self.btn_preview)
        threading.Thread(target=self._stream_proc, args=(self.active_proc,), daemon=True).start()

    def _stop_preview_and_cleanup(self, launch_after: bool = False) -> None:
        self._pending_launch_after_preview = launch_after
        self._sync_controls()
        self.ros_node.set_video_enabled(False)
        self.lbl_video.setPixmap(QPixmap())
        self.gb_bev.setVisible(False)
        proc = self.active_proc
        if proc is not None and proc.poll() is None:
            self._append_log('[Run] Stopping preview or bridge and releasing hardware…')
            kill_cmd = _REMOTE_PREVIEW_KILL_CMD if self._proc_kind == 'preview' else _REMOTE_KILL_CMD
            host = self._pi_host() if self.cmb_exec.currentIndex() == 0 else None

            def _kill():
                try:
                    os.killpg(os.getpgid(proc.pid), signal.SIGINT)
                    proc.wait(timeout=2.5)
                except Exception:
                    try:
                        os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
                    except Exception:
                        pass
                if host:
                    subprocess.run(
                        ['ssh', '-o', 'ConnectTimeout=3', '-o', 'BatchMode=yes',
                         '-o', 'StrictHostKeyChecking=accept-new', host, kill_cmd],
                        capture_output=True, text=True,
                    )
            threading.Thread(target=_kill, daemon=True).start()

    def trigger_estop(self) -> None:
        self._cancel_pending_launch()
        self.ros_node.publish_estop(True)
        self._append_log('[E-STOP] Stop requested. Any pending launch has been cancelled.')
        if self._zero_dds():
            host = self._pi_host()
            def _remote_estop():
                sh = (
                    'export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST && unset ROS_STATIC_PEERS && '
                    'source /opt/ros/jazzy/setup.bash && '
                    'ros2 topic pub --once /estop std_msgs/msg/Bool "{data: true}" >/dev/null 2>&1 || true'
                )
                subprocess.run(['ssh', '-o', 'ConnectTimeout=3', '-o', 'BatchMode=yes',
                                '-o', 'StrictHostKeyChecking=accept-new', host, f'bash -lc {shlex.quote(sh)}'],
                               capture_output=True, text=True)
            threading.Thread(target=_remote_estop, daemon=True).start()

    def release_estop(self) -> None:
        self.ros_node.publish_estop(False)
        self._append_log('[E-STOP] Released (/estop=false).')

    def _clear_scorecard(self) -> None:
        self.tbl_runs.setRowCount(0)
        self._run_counter = 0
        self.history.setTabText(1, 'Scorecard (0)')

    # ------------------------------------------------------------------
    # Remote Pi Execution & Safety Teardown
    # ------------------------------------------------------------------
    def test_ssh_connection(self) -> None:
        self.history.setCurrentIndex(0)
        host = self._pi_host()
        self._append_log(f'[SSH] Testing {host}...')
        def _t():
            r = subprocess.run(
                ['ssh', '-o', 'ConnectTimeout=4', '-o', 'BatchMode=yes',
                 '-o', 'StrictHostKeyChecking=accept-new', host,
                 'hostname && ip -brief addr show wlan0 && ls /dev/ttyUSB* 2>/dev/null || true'],
                capture_output=True, text=True,
            )
            if r.returncode == 0:
                self.log_signal.emit('[SSH] OK: ' + ' | '.join(line.strip() for line in r.stdout.splitlines() if line.strip()))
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

    def kill_remote_ros(self) -> None:
        self._cancel_pending_launch()
        self.ros_node.publish_estop(True)
        host = self._pi_host()
        self._append_log(f'[Pi] Sending clean SIGINT + SIGKILL fallback to any ROS 2 nodes on {host}...')
        def _k():
            r = subprocess.run(['ssh', '-o', 'ConnectTimeout=4', '-o', 'BatchMode=yes',
                                '-o', 'StrictHostKeyChecking=accept-new', host, _REMOTE_KILL_CMD],
                               capture_output=True, text=True)
            self.log_signal.emit('[Pi] Remote ROS cleanup complete (all clear).' if r.returncode == 0 else f'[Pi] Cleanup error: {r.stderr.strip()}')
        threading.Thread(target=_k, daemon=True).start()

    def launch_run(self) -> None:
        # Safety: ALWAYS disarm manual teleop first so control_node sees strictly 1 /cmd_vel publisher!
        if self.chk_arm_teleop.isChecked():
            self.chk_arm_teleop.setChecked(False)

        if self.active_proc is not None:
            # Let the queued completion signal finish cleanup before reusing active_proc.
            if self._proc_kind in ('preview', 'bridge'):
                self._append_log(f'[Run] Stopping active {self._proc_kind} first, then auto-launching race...')
                self._stop_preview_and_cleanup(launch_after=True)
                return
            self._append_log('[Run] A run is already active — press STOP RUN first.')
            return

        self.ros_node.set_two_lanes(self.cmb_task.currentIndex() == 1)

        # Live BEV video during motion ONLY if user explicitly checked it (and not in Zero Wi-Fi DDS mode)
        want_live_vid = self.chk_live_video.isChecked() and not self._zero_dds()
        if want_live_vid:
            self.gb_bev.setVisible(True)
            self.lbl_video.setPixmap(QPixmap())
            self.lbl_video.setText('Waiting for live BEV camera stream...')
            self.ros_node.set_video_enabled(True)
        else:
            self.ros_node.set_video_enabled(False)
            self.gb_bev.setVisible(False)

        self.ros_node.publish_estop(False)
        self.ros_node.reset_run_stats()

        if self.chk_record_csv.isChecked():
            ts = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
            task_tag = 't2' if self.cmb_task.currentIndex() == 1 else 't1'
            mode_tag = self.cmb_mode.currentText()
            self._active_csv_path = os.path.join(self.repo_root, 'logs', f'run_{task_tag}_{mode_tag}_{ts}.csv')
            self.ros_node.set_csv_recording(True, self._active_csv_path)
        else:
            self._active_csv_path = None
            self.ros_node.set_csv_recording(False, None)

        enable_sw = 'true' if self.cmb_task.currentIndex() == 1 else 'false'
        lane_val = int(self.cmb_lane.currentData())
        ros_cmd = (
            f'ros2 launch amr_robot real.launch.py '
            f'mode:={self.cmb_mode.currentText()} '
            f'enable_lane_switch:={enable_sw} '
            f'target_distance_m:={self.spn_dist.value():.2f} '
            f'active_lane:={lane_val} '
            f'obstacle_detect_dist_m:={self.spn_det.value():.2f} '
            f'obstacle_clear_dist_m:={self.spn_clr.value():.2f} '
            f'v_cruise:={self.spn_v_cruise.value():.2f} '
            f'v_switch:={self.spn_v_switch.value():.2f}'
        )

        is_remote = self.cmb_exec.currentIndex() == 0
        zero_dds = self._zero_dds()
        if is_remote:
            host = self._pi_host()
            ws = self.txt_pi_ws.text().strip()
            if zero_dds:
                dds_env = 'export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST && unset ROS_STATIC_PEERS'
                self._append_log('[Run] Race Mode: Pi running LOCALHOST-ONLY (zero Wi-Fi DDS traffic; FSM/timer via SSH).')
            else:
                dds_env = _build_remote_dds_exports(host)
            remote_sh = (
                f'{_REMOTE_KILL_CMD}; '
                f'{dds_env} && '
                f'source /opt/ros/jazzy/setup.bash && '
                f'if [ -f ~/camera_ws/install/setup.bash ]; then source ~/camera_ws/install/setup.bash; fi && '
                f'source {ws}/install/setup.bash && '
                f'exec {ros_cmd}'
            )
            cmd = [
                'ssh', '-tt', '-o', 'ConnectTimeout=5',
                '-o', 'StrictHostKeyChecking=accept-new',
                '-o', 'ServerAliveInterval=3', '-o', 'ServerAliveCountMax=2',
                host, f'bash -lc {shlex.quote(remote_sh)}',
            ]
        else:
            local_sh = (
                f'source /opt/ros/jazzy/setup.bash && '
                f'source "{self.repo_root}/ros2_ws/install/setup.bash" && exec {ros_cmd}'
            )
            cmd = ['bash', '-lc', local_sh]

        self._append_log('>>> ' + ('[Pi] ' if is_remote else '[Local] ') + ros_cmd)
        try:
            self.active_proc = subprocess.Popen(
                cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                text=True, bufsize=1, preexec_fn=os.setsid,
            )
        except Exception as exc:
            self.ros_node.set_video_enabled(False)
            self.ros_node.set_csv_recording(False)
            self.gb_bev.hide()
            self._append_log(f'[ERROR] Launch failed: {exc}')
            self.active_proc = None
            return

        self._proc_kind = 'run'
        self._sync_controls()
        threading.Thread(target=self._stream_proc, args=(self.active_proc, zero_dds), daemon=True).start()

    def _stream_proc(self, proc: subprocess.Popen, parse_console: bool = False) -> None:
        if proc.stdout is not None:
            for line in proc.stdout:
                txt = line.rstrip('\r\n')
                if txt:
                    if parse_console:
                        self.ros_node.apply_console_event(txt)
                    self.log_signal.emit(txt)
        rc = proc.wait()
        self.proc_done_signal.emit(rc)

    def _on_proc_done(self, rc: int) -> None:
        was_kind = self._proc_kind
        self.active_proc = None
        self._proc_kind = 'none'
        if was_kind == 'bridge':
            self.chk_arm_teleop.setChecked(False)
        self._sync_controls()
        self.ros_node.set_video_enabled(False)
        self.gb_bev.hide()
        self.btn_preview.setText('Camera check  ·  Motors off')
        self.btn_preview.setObjectName('btnPreview')
        self.btn_preview.style().unpolish(self.btn_preview)
        self.btn_preview.style().polish(self.btn_preview)
        self.btn_bridge.setText('Start manual bridge')
        self.btn_bridge.setObjectName('btnPreview')
        self.btn_bridge.style().unpolish(self.btn_bridge)
        self.btn_bridge.style().polish(self.btn_bridge)

        if was_kind in ('preview', 'bridge'):
            self._append_log(f'[{was_kind.title()}] Stopped (code={rc}).')
            if self._pending_launch_after_preview:
                self._append_log('[Run] Waiting 1.2 s for hardware release before starting race...')
                self._launch_timer.start(1200)
            return

        saved = self.ros_node.flush_csv()
        if saved:
            self._append_log(f'[CSV] Telemetry saved -> {saved}')
        self._append_log(f'[Run] Process exited (code={rc}).')

    def _launch_pending_run(self) -> None:
        if self._pending_launch_after_preview:
            self._pending_launch_after_preview = False
            self.launch_run()
            self._sync_controls()

    def _cancel_pending_launch(self) -> None:
        if not self._pending_launch_after_preview:
            return
        self._launch_timer.stop()
        self._pending_launch_after_preview = False
        self._sync_controls()

    def stop_active_process(self, sync: bool = False) -> None:
        self._cancel_pending_launch()
        self.ros_node.publish_estop(True)
        self.ros_node.set_video_enabled(False)
        self.gb_bev.setVisible(False)
        saved = self.ros_node.flush_csv()
        if saved:
            self._append_log(f'[CSV] Telemetry saved -> {saved}')
        proc = self.active_proc
        if proc is not None and proc.poll() is None:
            self._append_log('[Run] Stopping active process (SIGINT + remote cleanup)...')
            host = self._pi_host() if self.cmb_exec.currentIndex() == 0 else None

            def _kill():
                try:
                    os.killpg(os.getpgid(proc.pid), signal.SIGINT)
                    proc.wait(timeout=2.5)
                except Exception:
                    try:
                        os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
                    except Exception:
                        pass
                if host:
                    subprocess.run(
                        ['ssh', '-o', 'ConnectTimeout=3', '-o', 'BatchMode=yes',
                         '-o', 'StrictHostKeyChecking=accept-new', host, _REMOTE_KILL_CMD],
                        capture_output=True, text=True,
                    )
            if sync:
                _kill()
            else:
                threading.Thread(target=_kill, daemon=True).start()

    def _append_log(self, msg: str) -> None:
        self.txt_log.appendPlainText(msg)

    def _set_styled_label(self, key: str, lbl: QLabel, text: str, style: str) -> None:
        prev = self._last_ui_styles.get(key)
        if prev is not None and prev == (text, style):
            return
        self._last_ui_styles[key] = (text, style)
        lbl.setText(text)
        if prev is None or prev[1] != style:
            lbl.setStyleSheet(style)

    # ------------------------------------------------------------------
    # Live UI Refresh (~15 Hz)
    # ------------------------------------------------------------------
    def _display_lane_y(self, snapshot: dict) -> float:
        if snapshot['state'] != 'IDLE' or snapshot['connected'] or snapshot['trail']:
            return snapshot['plot_y']
        if self.cmb_task.currentIndex() == 0:
            return 0.0
        return 0.20 if self.cmb_lane.currentData() == -1 else -0.20

    def _refresh_ui(self) -> None:
        s = self.ros_node.snapshot()

        proc_alive = self.active_proc is not None and self.active_proc.poll() is None
        if s['estop_latched']:
            status, color = 'E-STOP', '#ff8696'
        elif self._pending_launch_after_preview:
            status, color = 'Pending', '#fbbf24'
        elif self._proc_kind == 'preview' and proc_alive:
            status, color = 'Preview', '#38bdf8'
        elif self._proc_kind == 'bridge' and proc_alive:
            status, color = 'Bridge', '#fbbf24'
        elif self._proc_kind == 'run' and proc_alive and self._zero_dds():
            status, color = 'SSH run', '#51dfaf'
        elif self._proc_kind == 'run' and proc_alive and not s['connected']:
            status, color = 'No DDS', '#fbbf24'
        elif s['connected']:
            status, color = 'DDS', '#51dfaf'
        else:
            status, color = 'Idle', '#a3b5ca'
        self._set_styled_label('conn', self.lbl_conn, f'●  {status}', f'color:{color}; font-weight:bold;')

        # Teleop subscriber badge
        if self.chk_arm_teleop.isChecked():
            ns = self.ros_node.teleop_sub_count()
            if ns > 0:
                self._set_styled_label('tsubs', self.lbl_teleop_subs, f'{ns} sub (OK)', 'color:#22c55e; font-size:8.5pt; font-weight:bold;')
            else:
                self._set_styled_label('tsubs', self.lbl_teleop_subs, '0 subs (wait)', 'color:#f59e0b; font-size:8.5pt;')
        else:
            self._set_styled_label('tsubs', self.lbl_teleop_subs, 'disarmed', 'color:#64748b; font-size:8.5pt;')

        # FSM Banner
        st = s['state']
        color = {
            'WAIT_SENSORS': '#7cc9fa', 'LANE_FOLLOW': '#51dfaf', 'LANE_SETTLE': '#65deff',
            'SWITCH_INITIATE': '#fbbf24', 'SWITCH_TRANSITION': '#fbbf24',
            'FINISH_COAST': '#a6a2ff', 'FINISHED': '#51dfaf',
            'SAFE_STOP': '#ff8696', 'EMERGENCY_STOP': '#ff8696',
        }.get(st, '#e4edf7')
        self._set_styled_label('fsm', self.lbl_fsm, st.replace('_', ' ').title(), f'color:{color};')
        self.lbl_timer.setText(f"{s['run_time']:05.2f} s")

        # Progress bar (uses corridor-anchored track progress plot_x)
        target_m = max(0.5, self.spn_dist.value())
        max_cm = int(round(target_m * 100.0))
        if self.prog_track.maximum() != max_cm:
            self.prog_track.setMaximum(max_cm)
        disp_x = s['reported_s_m'] if s['reported_s_m'] is not None else max(s['plot_x'], s['ekf_x'])
        cur_cm = max(0, min(max_cm, int(round(disp_x * 100.0))))
        pct = 100.0 * cur_cm / max(1, max_cm)
        self.prog_track.setValue(cur_cm)
        self.lbl_progress.setText(f'{disp_x:.2f} / {target_m:.2f} m')
        self.lbl_percent.setText(f'{pct:.1f}%')

        # Metric Cards
        al = s['active_lane']
        dl = s['detected_lane']
        if al == 1:
            lane_str = 'RIGHT (+1)'
        elif al == -1:
            lane_str = 'LEFT (-1)'
        else:
            det_str = 'R(+1)' if dl == 1 else ('L(-1)' if dl == -1 else 'scanning...')
            lane_str = f'AUTO → {det_str}'
        if st == 'IDLE' and not s['connected']:
            lane_str = {0: 'Auto', 1: 'Right (+1)', -1: 'Left (−1)'}[self.cmb_lane.currentData()]
        self.cards['lane'].setText(lane_str)
        self.cards['vel'].setText(f"{s['ekf_v']:.2f} m/s  {s['ekf_w']:+.2f} rad/s")
        self.cards['ey'].setText(f"{s['e_y']*100:+.1f} / {s['ey_rmse']*100:.2f} cm")
        self.cards['epsi'].setText(f"{math.degrees(s['e_psi']):+.1f}°  /  {s['conf']*100:.0f}%")

        # Display spike-rejected obstacle_node distance when active (eliminates raw VL53L0X jitter);
        # fall back to 7-sample median of /tof/range if obstacle_node is not running.
        tof_disp = s['obs_dist_m'] if s['obs_active'] else s['tof_med_m']
        if math.isfinite(tof_disp) and (tof_disp < 1.19 or s['obs_detected']):
            distance = f'{tof_disp:.2f} m' + (' · Obstacle' if s['obs_detected'] else '')
        elif math.isfinite(tof_disp) or math.isinf(tof_disp):
            distance = 'Clear (>1.2 m)'
        else:
            distance = '—'
        self._set_styled_label('tof', self.cards['tof'], distance, 'color:#ff8696;' if s['obs_detected'] else '')

        min_tof_s = f"{s['min_tof_switch']:.2f} m" if math.isfinite(s['min_tof_switch']) else '-- m'
        self.cards['sw'].setText(f"{s['switch_count']}  /  {min_tof_s}")

        # Live approaching obstacle marker when ToF currently sees an obstacle
        live_obs = None
        if s['obs_detected'] and math.isfinite(s['obs_dist_m']) and 0.05 < s['obs_dist_m'] < 1.8:
            live_obs = (s['plot_x'] + s['obs_dist_m'], s['plot_y'])

        if s['goto_active']:
            limit = s['goto_wmax']
            request = f'Limit {limit:.2f}' if limit is not None else 'Limit unconfirmed'
        else:
            request = f"Cmd {s['teleop_w']:+.2f}"
        src_tag = 'EKF' if s['ekf_active'] else 'ENC'
        measured = f"{src_tag} {s['ekf_w']:+.2f}" if s['odom_fresh'] else 'No odometry'
        self.lbl_turn_rate.setText(f'{request} rad/s   ·   {measured}' + (' rad/s' if s['odom_fresh'] else ''))

        self.lbl_goto_status.setText(f"Go-To: {s['goto_status']}")
        self.lbl_man_pose.setText(
            f"Pose [{src_tag}]: X={s['man_x']:+.2f}m  Y={s['man_y']:+.2f}m  θ={math.degrees(s['man_yaw']):+.0f}°"
        )
        if not self.chk_tof_guard.isChecked():
            self._set_styled_label('tofg', self.lbl_tof_guard, 'OFF', 'color:#64748b; font-size:8.5pt;')
        elif s['tof_guard_tripped']:
            self._set_styled_label('tofg', self.lbl_tof_guard, 'BLOCKED!', 'color:#ef4444; font-size:8.5pt; font-weight:bold;')
        else:
            self._set_styled_label('tofg', self.lbl_tof_guard, 'ARMED', 'color:#22c55e; font-size:8.5pt; font-weight:bold;')

        # Switch 2D visualization between Lanes Track Map (Autonomy) and Free-Space ToF Wall Map (Manual)
        if self._manual_map_active:
            self.manual_map_canvas.update_state(
                x=s['man_x'],
                y=s['man_y'],
                yaw=s['man_yaw'],
                v=s['ekf_v'],
                w=s['ekf_w'],
                ekf_active=s['ekf_active'],
                tof_m=tof_disp,
                tof_guard_enabled=self.chk_tof_guard.isChecked(),
                tof_guard_dist_m=self.spn_tof_guard.value(),
                tof_guard_tripped=s['tof_guard_tripped'],
                trail=s['manual_trail'],
                wall_points=s['manual_wall_points'],
                wall_segments=s['manual_wall_segments'],
                goto_goal=s['goto_plot_goal'],
            )
        else:
            # 2D Track Canvas (corridor-anchored track coordinates -> never flies off-screen!)
            self.track_canvas.update_state(
                track_length_m=target_m,
                two_lanes=(self.cmb_task.currentIndex() == 1),
                start_lane=s['start_lane'] if s['start_lane'] in (-1, 1) else (al if al in (-1, 1) else 1),
                x=s['plot_x'],
                y=self._display_lane_y(s),
                yaw=s['plot_yaw'],
                trail=s['trail'],
                obs_markers=s['obs_markers'],
                live_obs=live_obs,
                goto_goal=s['goto_plot_goal'],
            )

        # Pre-Run or Live BEV preview image
        show_vid = self._proc_kind == 'preview' or (self._proc_kind == 'run' and self.chk_live_video.isChecked())
        if show_vid and s['rgb'] is not None:
            rgb = np.ascontiguousarray(s['rgb'])
            h, w, ch = rgb.shape
            qimg = QImage(rgb.data, w, h, ch * w, QImage.Format_RGB888).copy()
            pix = QPixmap.fromImage(qimg).scaled(self.lbl_video.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation)
            self.lbl_video.setPixmap(pix)

        # Record completed run to scorecard + flush CSV
        if s['finished'] and not s['run_recorded']:
            with self.ros_node.lock:
                self.ros_node.run_recorded = True
            self._run_counter += 1
            row = self.tbl_runs.rowCount()
            self.tbl_runs.insertRow(row)
            t_lbl = 'Task 2' if self.cmb_task.currentIndex() == 1 else 'Task 1'
            st_lane = 'R (+1)' if s['start_lane'] == 1 else ('L (-1)' if s['start_lane'] == -1 else '--')
            verdict = 'PASS' if st == 'FINISHED' else st
            end_dist = s['reported_s_m'] if s['reported_s_m'] is not None else max(s['plot_x'], s['ekf_x'])
            vals = [
                str(self._run_counter),
                t_lbl,
                self.cmb_mode.currentText(),
                st_lane,
                f"{s['run_time']:.2f}",
                f"{end_dist:.2f} m",
                str(s['switch_count']),
                f"{s['ey_rmse']*100:.2f} cm",
                f"{s['max_abs_ey']*100:.2f} cm",
                verdict,
            ]
            for ci, txt in enumerate(vals):
                it = QTableWidgetItem(txt)
                it.setTextAlignment(Qt.AlignCenter)
                if ci == 9:
                    it.setForeground(QColor('#22c55e') if verdict == 'PASS' else QColor('#ef4444'))
                self.tbl_runs.setItem(row, ci, it)
            self.history.setTabText(1, f'Scorecard ({self._run_counter})')
            self.tbl_runs.scrollToBottom()
            saved = self.ros_node.flush_csv()
            if saved:
                self._append_log(f'[CSV] Run #{self._run_counter} telemetry saved -> {saved}')

    def closeEvent(self, event) -> None:
        self.ros_node.set_teleop_armed(False)
        self.stop_active_process(sync=True)
        super().closeEvent(event)


def main(args=None) -> None:
    pi_host = _load_saved_pi_host()
    cli = list(sys.argv[1:] if args is None else args)
    for i, tok in enumerate(cli):
        if tok == '--pi' and i + 1 < len(cli):
            pi_host = cli[i + 1].strip()
            _save_pi_host(pi_host)
            break
    _ensure_local_static_peers(pi_host)
    rclpy.init(args=args)
    ros_node = RunMonitorNode()

    stop_evt = threading.Event()

    def _spin() -> None:
        try:
            while rclpy.ok() and not stop_evt.is_set():
                rclpy.spin_once(ros_node, timeout_sec=0.02)
        except (KeyboardInterrupt, ExternalShutdownException, RCLError):
            pass

    t = threading.Thread(target=_spin, daemon=True)
    t.start()

    app = QApplication(sys.argv)
    app.setStyle('Fusion')
    win = RunMonitorWindow(ros_node)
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
