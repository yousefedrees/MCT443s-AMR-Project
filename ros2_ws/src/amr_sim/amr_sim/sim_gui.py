#!/usr/bin/env python3
"""MCT443s AMR Simulation Mission Control & Viva Demo Studio (PyQt5 + ROS 2 Jazzy).

Launch via:
    ros2 run amr_sim sim_gui
or from repo root:
    ./launch_sim_gui.sh

Features:
  - One-click presets (Task 1/2 Safe & GA25-370 Fast, Disturbance Recovery, Empty World)
  - Full launch argument controls (task, mode, EKF, RViz2, env markers, headless, spawn pose, camera tilt)
  - Clean Launch / Stop / Restart process-group lifecycle management
  - Live /perception/debug_image (Raw OV5647 + Metric BEV overlay) directly inside the GUI
  - Live 2D Top-Down Track & Trajectory Canvas (EKF path vs. Raw Wheel Odom path + robot footprint + obstacles)
  - Color-coded 9-State FSM banner, live competition timer, telemetry gauges, topic Hz monitors
  - Live mid-run disturbance injection (+3.5 cm, -6 deg via Gazebo set_pose) for viva demonstrations
  - Automatic Session Run History table (Section 7.3 3-run tracker)
  - Live OpenCV lane_node parameter hot-tuner (max_tape_gray, adaptive_c)
  - One-click rqt_graph, colcon test runner, and Arabic Guide PDF opener
"""

from __future__ import annotations

from collections import deque
import math
import os
import re
import signal
import subprocess
import sys
import threading
import time
from typing import Optional

from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import numpy as np
from PyQt5.QtCore import QPointF, QRectF, Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QBrush, QColor, QFont, QImage, QPainter, QPainterPath, QPen, QPixmap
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
    QMainWindow,
    QPlainTextEdit,
    QProgressBar,
    QPushButton,
    QScrollArea,
    QSpinBox,
    QSplitter,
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
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, Range
from std_msgs.msg import Int8, String

from amr_interfaces.msg import LaneState, ObstacleState


def _quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _find_repo_root() -> str:
    candidates = [
        os.path.expanduser('~/MCT443s-AMR-Project'),
        os.getcwd(),
    ]
    for p in candidates:
        if os.path.isdir(os.path.join(p, 'ros2_ws', 'src', 'amr_sim')):
            return p
    return os.path.expanduser('~/MCT443s-AMR-Project')


# ---------------------------------------------------------------------------
# Lightweight Gazebo Ground-Truth Pose Reader (for exact Disturbance Visualization)
# ---------------------------------------------------------------------------
class GzGroundTruthReader:
    """Streams mct443s_amr true world pose from Gazebo dynamic_pose/info."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._stop_evt = threading.Event()
        self._proc: Optional[subprocess.Popen] = None
        self._thread: Optional[threading.Thread] = None
        self.pose: Optional[tuple[float, float, float]] = None
        self.path: list[tuple[float, float]] = []

    def start(self, world_name: str) -> None:
        self.stop()
        self._stop_evt.clear()
        with self._lock:
            self.pose = None
            self.path = []
        self._thread = threading.Thread(target=self._run, args=(world_name,), daemon=True)
        self._thread.start()

    def clear_path(self) -> None:
        with self._lock:
            self.path = []

    def stop(self) -> None:
        self._stop_evt.set()
        proc = self._proc
        self._proc = None
        if proc is not None and proc.poll() is None:
            try:
                proc.terminate()
                proc.wait(timeout=1.0)
            except Exception:
                try:
                    proc.kill()
                except Exception:
                    pass

    def _run(self, world_name: str) -> None:
        topic = f'/world/{world_name}/dynamic_pose/info'
        val_re = re.compile(r'^\s*([xyzw]):\s*([-+0-9.eE]+)')
        while not self._stop_evt.is_set():
            try:
                self._proc = subprocess.Popen(
                    ['gz', 'topic', '-e', '-t', topic],
                    stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, bufsize=1,
                )
            except Exception:
                return
            in_robot = in_pos = in_ori = False
            brace_depth = 0
            pos = {'x': 0.0, 'y': 0.0}
            ori = {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0}
            if self._proc.stdout is not None:
                for line in self._proc.stdout:
                    if self._stop_evt.is_set():
                        break
                    s = line.strip()
                    if s.startswith('pose {'):
                        in_robot = in_pos = in_ori = False
                        pos = {'x': 0.0, 'y': 0.0}
                        ori = {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0}
                        brace_depth = 1
                        continue
                    if brace_depth > 0:
                        if 'name: "mct443s_amr"' in s and brace_depth == 1:
                            in_robot = True
                        elif s.startswith('position {'):
                            in_pos = True
                            brace_depth += 1
                            continue
                        elif s.startswith('orientation {'):
                            in_ori = True
                            brace_depth += 1
                            continue
                        elif '{' in s:
                            brace_depth += s.count('{')
                        if '}' in s:
                            brace_depth -= s.count('}')
                            if brace_depth == 1:
                                in_pos = in_ori = False
                            elif brace_depth <= 0:
                                if in_robot:
                                    yaw = _quat_to_yaw(ori['x'], ori['y'], ori['z'], ori['w'])
                                    px, py = pos['x'], pos['y']
                                    with self._lock:
                                        self.pose = (px, py, yaw)
                                        if not self.path or math.hypot(px - self.path[-1][0], py - self.path[-1][1]) >= 0.025:
                                            self.path.append((px, py))
                                            if len(self.path) > 1500:
                                                self.path.pop(0)
                                in_robot = in_pos = in_ori = False
                                brace_depth = 0
                            continue
                        if in_robot and (in_pos or in_ori):
                            m = val_re.match(s)
                            if m:
                                k, v = m.group(1), float(m.group(2))
                                if in_pos and k in pos:
                                    pos[k] = v
                                elif in_ori and k in ori:
                                    ori[k] = v
            if not self._stop_evt.is_set():
                time.sleep(0.5)

    def get(self) -> tuple[Optional[tuple[float, float, float]], list[tuple[float, float]]]:
        with self._lock:
            return self.pose, list(self.path)


# ---------------------------------------------------------------------------
# Thread-safe ROS 2 Telemetry Subscriber Node
# ---------------------------------------------------------------------------
class GuiTelemetryNode(Node):
    """Collects live ROS 2 simulation telemetry and debug images in a background thread."""

    def __init__(self) -> None:
        super().__init__('amr_sim_gui_monitor')
        self.lock = threading.Lock()
        self.bridge = CvBridge()
        self._dbg_sub = None
        self.spawn_x: float = 0.0
        self.spawn_y: float = 0.0
        self.spawn_yaw: float = 0.0
        self.ekf_enabled: bool = True
        self.reset_telemetry()

    def set_ekf_enabled(self, enabled: bool) -> None:
        with self.lock:
            self.ekf_enabled = bool(enabled)

        qos_be = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=2,
        )
        self.create_subscription(Clock, '/clock', self._clock_cb, qos_be)
        self.create_subscription(String, '/control/state', self._state_cb, 10)
        self.create_subscription(Int8, '/task/active_lane', self._lane_id_cb, 10)
        self.create_subscription(LaneState, '/perception/lane_state', self._lane_cb, 10)
        self.create_subscription(ObstacleState, '/perception/obstacle_state', self._obs_cb, 10)
        self.create_subscription(Odometry, '/odometry/filtered', self._ekf_cb, 10)
        self.create_subscription(Odometry, '/wheel/odom_raw', self._raw_cb, 10)
        self.create_subscription(Twist, '/cmd_vel', self._cmd_cb, 10)
        self.create_subscription(Range, '/tof/range', self._tof_cb, qos_be)
        self.set_debug_image_enabled(True)

    def set_debug_image_enabled(self, enabled: bool) -> None:
        qos_be = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        if enabled and self._dbg_sub is None:
            self._dbg_sub = self.create_subscription(
                Image, '/perception/debug_image', self._dbg_img_cb, qos_be
            )
        elif not enabled and self._dbg_sub is not None:
            self.destroy_subscription(self._dbg_sub)
            self._dbg_sub = None
            with self.lock:
                self.latest_rgb = None

    def reset_telemetry(self) -> None:
        with self.lock:
            self.sim_time: float = 0.0
            self.move_start_sim: Optional[float] = None
            self.finish_sim: Optional[float] = None
            self.state: str = 'IDLE'
            self.active_lane: int = 1
            self.e_y: float = 0.0
            self.e_psi: float = 0.0
            self.conf: float = 0.0
            self.max_abs_ey_follow: float = 0.0
            self.obs_detected: bool = False
            self.obs_dist: float = float('nan')
            self.ekf_x: float = 0.0
            self.ekf_y: float = 0.0
            self.ekf_yaw: float = 0.0
            self.ekf_v: float = 0.0
            self.ekf_w: float = 0.0
            self.raw_x: float = 0.0
            self.raw_y: float = 0.0
            self.cmd_v: float = 0.0
            self.cmd_w: float = 0.0
            self.ekf_path: list[tuple[float, float]] = []
            self.raw_path: list[tuple[float, float]] = []
            self.latest_rgb: Optional[np.ndarray] = None
            self.last_rx_wall: float = 0.0
            self.run_recorded: bool = False
            self.hz_stamps: dict[str, deque[float]] = {
                k: deque(maxlen=60) for k in ('lane', 'obs', 'ekf', 'cmd', 'tof')
            }

    def _mark_hz(self, key: str) -> None:
        now = time.monotonic()
        self.hz_stamps[key].append(now)
        self.last_rx_wall = now

    def _clock_cb(self, msg: Clock) -> None:
        t = float(msg.clock.sec) + float(msg.clock.nanosec) * 1e-9
        with self.lock:
            if t < self.sim_time - 0.5:
                # Simulation restarted -> auto reset paths & timer
                self.move_start_sim = None
                self.finish_sim = None
                self.ekf_path.clear()
                self.raw_path.clear()
                self.max_abs_ey_follow = 0.0
                self.run_recorded = False
            self.sim_time = t

    def _state_cb(self, msg: String) -> None:
        with self.lock:
            self.state = msg.data
            if msg.data == 'FINISHED' and self.finish_sim is None and self.sim_time > 0.0:
                self.finish_sim = self.sim_time

    def _lane_id_cb(self, msg: Int8) -> None:
        with self.lock:
            self.active_lane = 1 if int(msg.data) >= 0 else -1

    def _lane_cb(self, msg: LaneState) -> None:
        with self.lock:
            self.e_y = float(msg.e_y)
            self.e_psi = float(msg.e_psi)
            self.conf = float(msg.confidence)
            if self.state == 'LANE_FOLLOW' and self.conf >= 0.30:
                self.max_abs_ey_follow = max(self.max_abs_ey_follow, abs(self.e_y))
            self._mark_hz('lane')

    def _obs_cb(self, msg: ObstacleState) -> None:
        with self.lock:
            self.obs_detected = bool(msg.detected)
            self.obs_dist = float(msg.dist_m)
            self._mark_hz('obs')

    def set_spawn_origin(self, sx: float, sy: float, syaw: float) -> None:
        with self.lock:
            self.spawn_x = float(sx)
            self.spawn_y = float(sy)
            self.spawn_yaw = float(syaw)

    def _odom_to_world(self, ox: float, oy: float, oyaw: float = 0.0) -> tuple[float, float, float]:
        c = math.cos(self.spawn_yaw)
        s = math.sin(self.spawn_yaw)
        wx = self.spawn_x + c * ox - s * oy
        wy = self.spawn_y + s * ox + c * oy
        wyaw = math.atan2(math.sin(self.spawn_yaw + oyaw), math.cos(self.spawn_yaw + oyaw))
        return wx, wy, wyaw

    def _ekf_cb(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        tw = msg.twist.twist
        ox, oy = float(p.x), float(p.y)
        oyaw = _quat_to_yaw(q.x, q.y, q.z, q.w)
        with self.lock:
            wx, wy, wyaw = self._odom_to_world(ox, oy, oyaw)
            self.ekf_x = wx
            self.ekf_y = wy
            self.ekf_yaw = wyaw
            self.ekf_v = float(tw.linear.x)
            self.ekf_w = float(tw.angular.z)
            if not self.ekf_path or math.hypot(wx - self.ekf_path[-1][0], wy - self.ekf_path[-1][1]) >= 0.03:
                self.ekf_path.append((wx, wy))
                if len(self.ekf_path) > 1500:
                    self.ekf_path.pop(0)
            self._mark_hz('ekf')

    def _raw_cb(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        tw = msg.twist.twist
        ox, oy = float(p.x), float(p.y)
        oyaw = _quat_to_yaw(q.x, q.y, q.z, q.w)
        with self.lock:
            wx, wy, wyaw = self._odom_to_world(ox, oy, oyaw)
            self.raw_x = wx
            self.raw_y = wy
            if not self.raw_path or math.hypot(wx - self.raw_path[-1][0], wy - self.raw_path[-1][1]) >= 0.03:
                self.raw_path.append((wx, wy))
                if len(self.raw_path) > 1500:
                    self.raw_path.pop(0)
            if not self.ekf_enabled:
                self.ekf_x = wx
                self.ekf_y = wy
                self.ekf_yaw = wyaw
                self.ekf_v = float(tw.linear.x)
                self.ekf_w = float(tw.angular.z)
                if not self.ekf_path or math.hypot(wx - self.ekf_path[-1][0], wy - self.ekf_path[-1][1]) >= 0.03:
                    self.ekf_path.append((wx, wy))
                    if len(self.ekf_path) > 1500:
                        self.ekf_path.pop(0)
                self._mark_hz('ekf')

    def _cmd_cb(self, msg: Twist) -> None:
        with self.lock:
            self.cmd_v = float(msg.linear.x)
            self.cmd_w = float(msg.angular.z)
            if self.move_start_sim is None and self.cmd_v > 0.01 and self.sim_time > 0.0:
                self.move_start_sim = self.sim_time
            self._mark_hz('cmd')

    def _tof_cb(self, _msg: Range) -> None:
        with self.lock:
            self._mark_hz('tof')

    def _dbg_img_cb(self, msg: Image) -> None:
        try:
            rgb = self.bridge.imgmsg_to_cv2(msg, desired_encoding='rgb8')
            with self.lock:
                self.latest_rgb = np.ascontiguousarray(rgb)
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
            if self.move_start_sim is not None:
                end_t = self.finish_sim if self.finish_sim is not None else self.sim_time
                run_time = max(0.0, end_t - self.move_start_sim)

            return {
                'connected': (now - self.last_rx_wall) < 1.5,
                'sim_time': self.sim_time,
                'run_time': run_time,
                'finished': self.finish_sim is not None,
                'run_recorded': self.run_recorded,
                'state': self.state,
                'active_lane': self.active_lane,
                'e_y': self.e_y,
                'e_psi': self.e_psi,
                'conf': self.conf,
                'max_abs_ey_follow': self.max_abs_ey_follow,
                'obs_detected': self.obs_detected,
                'obs_dist': self.obs_dist,
                'ekf_x': self.ekf_x,
                'ekf_y': self.ekf_y,
                'ekf_yaw': self.ekf_yaw,
                'ekf_v': self.ekf_v,
                'ekf_w': self.ekf_w,
                'cmd_v': self.cmd_v,
                'cmd_w': self.cmd_w,
                'ekf_path': list(self.ekf_path),
                'raw_path': list(self.raw_path),
                'rgb': self.latest_rgb,
                'rates': rates,
            }


# ---------------------------------------------------------------------------
# Live 2D Top-Down Track & Trajectory Canvas (QPainter)
# ---------------------------------------------------------------------------
class ArenaMapWidget(QWidget):
    """Real-time 2D top-down visualization of the 10 m track, obstacles, EKF/raw paths & robot."""

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self.setMinimumHeight(210)
        self.task: str = '2'
        self.gt_path: list[tuple[float, float]] = []
        self.ekf_path: list[tuple[float, float]] = []
        self.raw_path: list[tuple[float, float]] = []
        self.robot_pose: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self.obs_detected: bool = False

    def update_state(
        self,
        task: str,
        gt_path: list[tuple[float, float]],
        ekf_path: list[tuple[float, float]],
        raw_path: list[tuple[float, float]],
        pose: tuple[float, float, float],
        obs_detected: bool,
    ) -> None:
        self.task = task
        self.gt_path = gt_path
        self.ekf_path = ekf_path
        self.raw_path = raw_path
        self.robot_pose = pose
        self.obs_detected = obs_detected
        self.update()

    def paintEvent(self, _event) -> None:
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)

        w, h = self.width(), self.height()
        p.fillRect(0, 0, w, h, QColor('#0f172a'))

        # World bounds mapped to canvas (ROS REP-103: +X right on canvas, +Y up on canvas)
        x_min, x_max = -0.35, 10.45
        y_min, y_max = (-0.42, 0.42) if self.task == '1' else (-0.38, 0.80)
        pad_l, pad_r, pad_t, pad_b = 42, 18, 22, 26
        plot_w = max(10, w - pad_l - pad_r)
        plot_h = max(10, h - pad_t - pad_b)

        def to_px(wx: float, wy: float) -> QPointF:
            sx = pad_l + ((wx - x_min) / (x_max - x_min)) * plot_w
            sy = pad_t + (1.0 - (wy - y_min) / (y_max - y_min)) * plot_h
            return QPointF(sx, sy)

        # Meter grid lines
        grid_pen = QPen(QColor('#1e293b'), 1)
        p.setPen(grid_pen)
        p.setFont(QFont('DejaVu Sans', 8))
        for xm in range(0, 11, 2):
            pt_top = to_px(xm, y_max)
            pt_bot = to_px(xm, y_min)
            p.setPen(grid_pen)
            p.drawLine(pt_top, pt_bot)
            p.setPen(QColor('#94a3b8'))
            p.drawText(QRectF(pt_bot.x() - 18, h - 22, 36, 18), Qt.AlignCenter, f'{xm}m')

        # Lane floor highlight
        y_lane_top = 0.20 if self.task == '1' else 0.60
        tl = to_px(-0.20, y_lane_top)
        br = to_px(10.20, -0.20)
        p.fillRect(QRectF(tl, br), QColor('#1e293b'))

        # Centerlines (dashed)
        cl_pen = QPen(QColor('#475569'), 1, Qt.DashLine)
        p.setPen(cl_pen)
        for yc in ([0.0] if self.task == '1' else [0.0, 0.40]):
            p.drawLine(to_px(0.0, yc), to_px(10.0, yc))

        # Black lane boundary tapes (rendered as crisp dark-slate/white-bordered strips)
        tape_ys = [-0.20, 0.20] if self.task == '1' else [-0.20, 0.20, 0.60]
        tape_pen = QPen(QColor('#e2e8f0'), 2.4)
        p.setPen(tape_pen)
        for yt in tape_ys:
            p.drawLine(to_px(-0.20, yt), to_px(10.20, yt))

        # Start & Finish vertical markers
        p.setPen(QPen(QColor('#22c55e'), 1.6, Qt.DashLine))
        p.drawLine(to_px(0.0, y_min), to_px(0.0, y_max))
        p.setPen(QPen(QColor('#ef4444'), 1.6, Qt.DashLine))
        p.drawLine(to_px(10.0, y_min), to_px(10.0, y_max))

        # Obstacles (Task 2)
        if self.task == '2':
            for ox, oy, lbl in [(4.0, 0.0, 'Obs1'), (8.0, 0.40, 'Obs2')]:
                o_tl = to_px(ox - 0.11, oy + 0.11)
                o_br = to_px(ox + 0.11, oy - 0.11)
                rect = QRectF(o_tl, o_br)
                p.fillRect(rect, QColor('#d97706'))
                p.setPen(QPen(QColor('#fef3c7'), 1.4))
                p.drawRect(rect)
                p.setPen(QColor('#fef3c7'))
                p.drawText(QRectF(rect.x() - 10, rect.y() - 16, rect.width() + 20, 15), Qt.AlignCenter, lbl)

        # Clip dynamic paths & robot footprint inside plot area so teleports never overlap legend
        p.save()
        p.setClipRect(QRectF(pad_l, pad_t, plot_w, plot_h))

        # Raw wheel odometry path (orange dotted — shows 4WD skid drift live)
        if len(self.raw_path) >= 2:
            raw_pp = QPainterPath()
            raw_pp.moveTo(to_px(self.raw_path[0][0], self.raw_path[0][1]))
            for rx, ry in self.raw_path[1:]:
                raw_pp.lineTo(to_px(rx, ry))
            p.setPen(QPen(QColor('#f97316'), 1.6, Qt.DotLine))
            p.drawPath(raw_pp)

        # EKF filtered path (cyan dashed)
        if len(self.ekf_path) >= 2:
            ekf_pp = QPainterPath()
            ekf_pp.moveTo(to_px(self.ekf_path[0][0], self.ekf_path[0][1]))
            for ex, ey in self.ekf_path[1:]:
                ekf_pp.lineTo(to_px(ex, ey))
            p.setPen(QPen(QColor('#22d3ee'), 2.2, Qt.DashLine))
            p.drawPath(ekf_pp)

        # Gazebo Ground-Truth path (bright emerald solid — always exact even during mid-run teleports)
        if len(self.gt_path) >= 2:
            gt_pp = QPainterPath()
            gt_pp.moveTo(to_px(self.gt_path[0][0], self.gt_path[0][1]))
            for gx, gy in self.gt_path[1:]:
                gt_pp.lineTo(to_px(gx, gy))
            p.setPen(QPen(QColor('#34d399'), 2.4))
            p.drawPath(gt_pp)

        # Robot oriented 38.5 x 29.5 cm footprint
        rx, ry, ryaw = self.robot_pose
        c, s = math.cos(ryaw), math.sin(ryaw)
        corners_local = [(0.190, 0.1475), (0.190, -0.1475), (-0.195, -0.1475), (-0.195, 0.1475)]
        poly = QPainterPath()
        for idx, (lx, ly) in enumerate(corners_local):
            wx = rx + c * lx - s * ly
            wy = ry + s * lx + c * ly
            pt = to_px(wx, wy)
            if idx == 0:
                poly.moveTo(pt)
            else:
                poly.lineTo(pt)
        poly.closeSubpath()
        fill_col = QColor('#ef4444') if self.obs_detected else QColor('#10b981')
        p.fillPath(poly, QBrush(fill_col))
        p.setPen(QPen(QColor('#ffffff'), 1.6))
        p.drawPath(poly)
        p.restore()

        # Legend header
        p.setPen(QColor('#e2e8f0'))
        p.setFont(QFont('DejaVu Sans', 8, QFont.Bold))
        p.drawText(10, 15, 'Live 2D Map |')
        p.setPen(QColor('#34d399'))
        p.drawText(98, 15, '━━ True GT')
        p.setPen(QColor('#22d3ee'))
        p.drawText(180, 15, '--- EKF')
        p.setPen(QColor('#f97316'))
        p.drawText(242, 15, '••• Raw Odom')
        p.setPen(QColor('#10b981'))
        p.drawText(344, 15, '■ Robot (29.5×38.5 cm)')


# ---------------------------------------------------------------------------
# Main Mission Control Window
# ---------------------------------------------------------------------------
DARK_QSS = """
QMainWindow, QWidget {
    background-color: #0b1220;
    color: #e2e8f0;
    font-family: "DejaVu Sans", "Noto Sans Arabic", sans-serif;
    font-size: 9.5pt;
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
QGroupBox::title {
    subcontrol-origin: margin;
    left: 10px;
    padding: 0 6px;
}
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
QPushButton#btnLaunch { background-color: #0f766e; border-color: #14b8a6; color: #ffffff; padding: 9px; font-size: 10.5pt; }
QPushButton#btnLaunch:hover { background-color: #0d9488; }
QPushButton#btnStop { background-color: #b91c1c; border-color: #ef4444; color: #ffffff; padding: 9px; font-size: 10.5pt; }
QPushButton#btnStop:hover { background-color: #dc2626; }
QPushButton#btnRestart { background-color: #b45309; border-color: #f59e0b; color: #ffffff; padding: 8px; }
QPushButton#btnRestart:hover { background-color: #d97706; }
QPushButton#btnPreset { background-color: #172554; border-color: #2563eb; text-align: left; padding: 5px 6px; font-size: 8.6pt; }
QPushButton#btnPreset:hover { background-color: #1e3a8a; }
QComboBox, QDoubleSpinBox, QSpinBox {
    background-color: #0f172a;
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
    background-color: #0f172a;
    border: 1px solid #1e293b;
    gridline-color: #1e293b;
    font-size: 8.5pt;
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
    background-color: #0f172a;
    text-align: center;
    color: #f8fafc;
    font-weight: bold;
}
QProgressBar::chunk { background-color: #0ea5e9; border-radius: 4px; }
"""


class SimControlCenter(QMainWindow):
    log_signal = pyqtSignal(str)
    proc_exited_signal = pyqtSignal(int)

    def __init__(self, ros_node: GuiTelemetryNode) -> None:
        super().__init__()
        self.ros_node = ros_node
        self.gz_gt = GzGroundTruthReader()
        self.repo_root = _find_repo_root()
        self.sim_proc: Optional[subprocess.Popen] = None
        self.active_task: str = '2'
        self.active_mode: str = 'fast'
        self._restart_pending: bool = False

        self.setWindowTitle('MCT443s AMR — Simulation Mission Control & Viva Studio')
        self.resize(1480, 880)
        self.setStyleSheet(DARK_QSS)

        self._build_ui()
        self.log_signal.connect(self._append_log)
        self.proc_exited_signal.connect(self._on_sim_exited)

        # 20 Hz UI telemetry & canvas refresh
        self.ui_timer = QTimer(self)
        self.ui_timer.timeout.connect(self._refresh_ui)
        self.ui_timer.start(50)

    def _build_ui(self) -> None:
        root = QWidget()
        self.setCentralWidget(root)
        main_layout = QVBoxLayout(root)
        main_layout.setContentsMargins(8, 8, 8, 8)
        main_layout.setSpacing(6)

        # Top Title Bar
        hdr = QFrame()
        hdr.setStyleSheet('background:#111b2e; border:1px solid #243247; border-radius:8px; padding:4px 10px;')
        hdr_l = QHBoxLayout(hdr)
        title = QLabel('MCT443s 4WD AMR · Simulation Mission Control & Viva Demo Studio')
        title.setStyleSheet('font-size:12.5pt; font-weight:bold; color:#38bdf8; border:none;')
        self.lbl_conn = QLabel('● ROS 2: STANDBY')
        self.lbl_conn.setStyleSheet('font-weight:bold; color:#94a3b8; border:none;')
        hdr_l.addWidget(title)
        hdr_l.addStretch()
        hdr_l.addWidget(self.lbl_conn)
        main_layout.addWidget(hdr)

        # Main 3-Column Horizontal Splitter
        hsplit = QSplitter(Qt.Horizontal)
        main_layout.addWidget(hsplit, stretch=1)

        # ================= LEFT COLUMN: Controls & Presets =================
        left_scroll = QScrollArea()
        left_scroll.setWidgetResizable(True)
        left_scroll.setFrameShape(QFrame.NoFrame)
        left_scroll.setMinimumWidth(340)
        left_scroll.setMaximumWidth(420)
        left_scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        left_w = QWidget()
        left_l = QVBoxLayout(left_w)
        left_l.setContentsMargins(0, 0, 4, 0)
        left_l.setSpacing(6)

        # Quick Presets
        gb_pre = QGroupBox('Quick Viva + Test Presets')
        pre_l = QGridLayout(gb_pre)
        presets = [
            ('T1 · Safe (0.55 m/s)', ('1', 'safe', True, False, 0.0, 0.0, 0.0)),
            ('T1 · Fast (0.80 m/s)', ('1', 'fast', True, False, 0.0, 0.0, 0.0)),
            ('T2 · Safe (0.55/0.36)', ('2', 'safe', True, False, 0.0, 0.0, 0.0)),
            ('T2 · Fast (0.80/0.65)', ('2', 'fast', True, False, 0.0, 0.0, 0.0)),
            ('Viva Demo (T2+RViz)', ('2_40cm', 'fast', True, True, 0.0, 0.0, 0.0)),
            ('Disturb (+3cm, -5°)', ('1', 'safe', True, True, 0.0, 0.03, -5.0)),
        ]
        for idx, (label, cfg) in enumerate(presets):
            b = QPushButton(label)
            b.setObjectName('btnPreset')
            b.clicked.connect(lambda _c, c=cfg: self._apply_preset(*c))
            pre_l.addWidget(b, idx // 2, idx % 2)
        left_l.addWidget(gb_pre)

        # Simulation Configuration
        gb_cfg = QGroupBox('Simulation Launch Settings')
        cfg_f = QFormLayout(gb_cfg)
        self.cmb_task = QComboBox()
        self.cmb_task.addItems([
            '1 — Task 1 (Single Lane 10m)',
            '2 — Task 2 (Two-Lane 22 cm Obs)',
            '2_40cm — Task 2 (Two-Lane 40 cm HW Obs)',
            '2_shifted — Task 2 (Shifted 3.2/7.1 m Obs)',
            'empty — Empty World',
        ])
        self.cmb_task.setCurrentIndex(1)

        self.cmb_mode = QComboBox()
        self.cmb_mode.addItems(['fast', 'safe'])

        self.chk_ekf = QCheckBox('Enable EKF (Wheel + IMU Fusion)')
        self.chk_ekf.setChecked(True)
        self.chk_rviz = QCheckBox('Open RViz2 (sim_demo.rviz)')
        self.chk_rviz.setChecked(False)
        self.chk_viz = QCheckBox('Publish 3D Env Markers (env_viz_node)')
        self.chk_viz.setChecked(True)
        self.chk_headless = QCheckBox('Headless Gazebo (-s, faster trials)')
        self.chk_headless.setChecked(False)
        self.chk_bev = QCheckBox('Stream Live BEV Video in GUI')
        self.chk_bev.setChecked(True)
        self.chk_bev.toggled.connect(self.ros_node.set_debug_image_enabled)

        self.spn_x = QDoubleSpinBox()
        self.spn_x.setRange(-1.0, 9.0)
        self.spn_x.setSingleStep(0.25)
        self.spn_x.setDecimals(2)

        self.spn_y = QDoubleSpinBox()
        self.spn_y.setRange(-0.15, 0.55)
        self.spn_y.setSingleStep(0.01)
        self.spn_y.setDecimals(3)

        self.spn_yaw = QDoubleSpinBox()
        self.spn_yaw.setRange(-45.0, 45.0)
        self.spn_yaw.setSingleStep(1.0)
        self.spn_yaw.setDecimals(1)
        self.spn_yaw.setSuffix(' °')

        self.cmb_tilt = QComboBox()
        self.cmb_tilt.addItems(['30.0', '15.0', '45.0', '0.0', '60.0'])

        cfg_f.addRow('Track World:', self.cmb_task)
        cfg_f.addRow('Speed Mode:', self.cmb_mode)
        cfg_f.addRow('Spawn X [m]:', self.spn_x)
        cfg_f.addRow('Spawn Y [m]:', self.spn_y)
        cfg_f.addRow('Spawn Yaw:', self.spn_yaw)
        cfg_f.addRow('Cam Tilt [°]:', self.cmb_tilt)
        cfg_f.addRow(self.chk_ekf)
        cfg_f.addRow(self.chk_rviz)
        cfg_f.addRow(self.chk_viz)
        cfg_f.addRow(self.chk_headless)
        cfg_f.addRow(self.chk_bev)
        left_l.addWidget(gb_cfg)

        # Primary Lifecycle Buttons
        gb_act = QGroupBox('Simulation Control')
        act_l = QVBoxLayout(gb_act)
        row_ls = QHBoxLayout()
        self.btn_launch = QPushButton('▶ Launch Sim')
        self.btn_launch.setObjectName('btnLaunch')
        self.btn_launch.clicked.connect(self.launch_sim)
        self.btn_stop = QPushButton('■ Stop')
        self.btn_stop.setObjectName('btnStop')
        self.btn_stop.setEnabled(False)
        self.btn_stop.clicked.connect(self.stop_sim)
        row_ls.addWidget(self.btn_launch, 2)
        row_ls.addWidget(self.btn_stop, 1)
        act_l.addLayout(row_ls)

        self.btn_restart = QPushButton('↻ Clean Restart Run')
        self.btn_restart.setObjectName('btnRestart')
        self.btn_restart.clicked.connect(self.restart_sim)
        act_l.addWidget(self.btn_restart)
        left_l.addWidget(gb_act)

        # Interactive Viva & Diagnostic Tools
        gb_tools = QGroupBox('Viva Demo + Diagnostic Tools')
        tools_l = QGridLayout(gb_tools)
        btn_disturb = QPushButton('⚡ Inject Disturbance\n(+3.5 cm, -6°)')
        btn_disturb.clicked.connect(self.inject_disturbance)
        btn_rqt = QPushButton('🕸 Open rqt_graph\n(ROS 2 Nodes)')
        btn_rqt.clicked.connect(self.open_rqt_graph)
        btn_rviz_now = QPushButton('👁 Open RViz2\n(sim_demo.rviz)')
        btn_rviz_now.clicked.connect(self.open_rviz_standalone)
        btn_test = QPushButton('🧪 Run colcon test\n(8 Unit Tests)')
        btn_test.clicked.connect(self.run_unit_tests)
        btn_pdf = QPushButton('📄 Arabic Viva Guide\n(PDF)')
        btn_pdf.clicked.connect(self.open_arabic_guide)
        btn_clear_log = QPushButton('🧹 Clear Trails\n+ Console Log')
        btn_clear_log.clicked.connect(self._clear_trails_and_log)
        tools_l.addWidget(btn_disturb, 0, 0)
        tools_l.addWidget(btn_rqt, 0, 1)
        tools_l.addWidget(btn_rviz_now, 1, 0)
        tools_l.addWidget(btn_test, 1, 1)
        tools_l.addWidget(btn_pdf, 2, 0)
        tools_l.addWidget(btn_clear_log, 2, 1)
        left_l.addWidget(gb_tools)

        # Live OpenCV Vision Parameter Hot-Tuner
        gb_vis = QGroupBox('Live Lane Vision Hot-Tuner (lane_node)')
        vis_f = QFormLayout(gb_vis)
        self.spn_gray = QSpinBox()
        self.spn_gray.setRange(30, 180)
        self.spn_gray.setValue(95)
        self.spn_adapt_c = QDoubleSpinBox()
        self.spn_adapt_c.setRange(4.0, 40.0)
        self.spn_adapt_c.setValue(18.0)
        btn_apply_vis = QPushButton('Apply Vision Params Live')
        btn_apply_vis.clicked.connect(self.apply_vision_params)
        vis_f.addRow('max_tape_gray:', self.spn_gray)
        vis_f.addRow('adaptive_c:', self.spn_adapt_c)
        vis_f.addRow(btn_apply_vis)
        left_l.addWidget(gb_vis)

        left_l.addStretch()
        left_scroll.setWidget(left_w)
        hsplit.addWidget(left_scroll)

        # ================= CENTER COLUMN: Live BEV + 2D Map + Log =================
        center_vsplit = QSplitter(Qt.Vertical)

        # Live Camera + BEV Debug Image
        gb_cam = QGroupBox('Live Camera + Metric BEV Overlay (/perception/debug_image)')
        cam_l = QVBoxLayout(gb_cam)
        self.lbl_video = QLabel('Launch a simulation to view live OV5647 + Bird\'s-Eye View perception feed')
        self.lbl_video.setAlignment(Qt.AlignCenter)
        self.lbl_video.setMinimumHeight(230)
        self.lbl_video.setStyleSheet('background:#070d19; border:1px solid #1e293b; border-radius:6px; color:#64748b;')
        cam_l.addWidget(self.lbl_video)
        center_vsplit.addWidget(gb_cam)

        # Live 2D Track Canvas
        gb_map = QGroupBox('Real-Time 2D Arena Map (EKF vs. Raw Wheel Odometry)')
        map_l = QVBoxLayout(gb_map)
        self.arena_map = ArenaMapWidget()
        map_l.addWidget(self.arena_map)
        self.prog_track = QProgressBar()
        self.prog_track.setRange(0, 1000)
        self.prog_track.setFormat('Track Progress: %v / 1000 cm (0.00 m / 10.00 m)')
        map_l.addWidget(self.prog_track)
        center_vsplit.addWidget(gb_map)

        # Process Console Log
        gb_log = QGroupBox('Simulation + Test Console Output')
        log_l = QVBoxLayout(gb_log)
        self.txt_log = QPlainTextEdit()
        self.txt_log.setReadOnly(True)
        self.txt_log.setMaximumBlockCount(600)
        log_l.addWidget(self.txt_log)
        center_vsplit.addWidget(gb_log)

        center_vsplit.setSizes([280, 270, 190])
        hsplit.addWidget(center_vsplit)

        # ================= RIGHT COLUMN: Telemetry & Run Scorecard =================
        right_w = QWidget()
        right_w.setMinimumWidth(345)
        right_w.setMaximumWidth(420)
        right_l = QVBoxLayout(right_w)
        right_l.setContentsMargins(4, 0, 0, 0)
        right_l.setSpacing(6)

        # FSM Banner
        self.lbl_fsm = QLabel('IDLE')
        self.lbl_fsm.setAlignment(Qt.AlignCenter)
        self.lbl_fsm.setMinimumHeight(46)
        self.lbl_fsm.setStyleSheet(
            'background:#1e293b; color:#e2e8f0; border:2px solid #475569; '
            'border-radius:8px; font-size:13pt; font-weight:bold;'
        )
        right_l.addWidget(self.lbl_fsm)

        # Competition Timer & Key Telemetry Grid
        gb_tel = QGroupBox('Live Telemetry + Competition Timer')
        tel_g = QGridLayout(gb_tel)
        self.cards: dict[str, QLabel] = {}
        card_defs = [
            ('run_time', 'Sim Run Time', '0.00 s'),
            ('active_lane', 'Active Lane', 'RIGHT (+1)'),
            ('speed', 'Speed v (cmd / EKF)', '0.00 / 0.00 m/s'),
            ('yaw_rate', 'Yaw Rate ω', '0.00 rad/s'),
            ('ey', 'Lane Offset e_y', '+0.0 cm'),
            ('epsi', 'Heading Err e_psi', '+0.0°'),
            ('conf', 'Vision Confidence', '0%'),
            ('tof', 'ToF Range / Alert', '-- m'),
            ('ekf_xy', 'EKF Pose (x, y)', '0.00, 0.00 m'),
            ('ekf_yaw', 'EKF Heading ψ', '0.0°'),
        ]
        for idx, (key, title_txt, init_val) in enumerate(card_defs):
            box = QFrame()
            box.setStyleSheet('background:#0f172a; border:1px solid #1e293b; border-radius:6px; padding:4px;')
            bl = QVBoxLayout(box)
            bl.setContentsMargins(6, 4, 6, 4)
            bl.setSpacing(1)
            t_lbl = QLabel(title_txt)
            t_lbl.setStyleSheet('font-size:7.8pt; color:#94a3b8; border:none;')
            v_lbl = QLabel(init_val)
            v_lbl.setStyleSheet('font-size:10pt; font-weight:bold; color:#f8fafc; border:none;')
            bl.addWidget(t_lbl)
            bl.addWidget(v_lbl)
            tel_g.addWidget(box, idx // 2, idx % 2)
            self.cards[key] = v_lbl
        right_l.addWidget(gb_tel)

        # Topic Rates Bar
        gb_hz = QGroupBox('Live ROS 2 Topic Rates (Hz)')
        hz_l = QGridLayout(gb_hz)
        self.hz_labels: dict[str, QLabel] = {}
        for idx, (k, name) in enumerate([
            ('lane', 'Lane'), ('obs', 'Obs'), ('ekf', 'EKF'), ('cmd', 'Cmd'), ('tof', 'ToF')
        ]):
            lbl = QLabel(f'{name}: --')
            lbl.setAlignment(Qt.AlignCenter)
            lbl.setStyleSheet('background:#0f172a; border:1px solid #1e293b; border-radius:5px; padding:4px; font-size:8.2pt;')
            hz_l.addWidget(lbl, 0, idx)
            self.hz_labels[k] = lbl
        right_l.addWidget(gb_hz)

        # Session Run History Table (Section 7.3 3-Run Scorecard)
        gb_hist = QGroupBox('Session Run Scorecard (Sec. 7.3)')
        hist_l = QVBoxLayout(gb_hist)
        self.tbl_runs = QTableWidget(0, 5)
        self.tbl_runs.setHorizontalHeaderLabels(['Task', 'Mode', 'Time', 'End X', 'Max |ey|'])
        self.tbl_runs.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.tbl_runs.verticalHeader().setVisible(False)
        hist_l.addWidget(self.tbl_runs)
        btn_clr_runs = QPushButton('Clear Scorecard')
        btn_clr_runs.clicked.connect(lambda: self.tbl_runs.setRowCount(0))
        hist_l.addWidget(btn_clr_runs)
        right_l.addWidget(gb_hist, stretch=1)

        hsplit.addWidget(right_w)
        hsplit.setSizes([355, 765, 360])

    # ------------------------------------------------------------------
    # Actions & Process Management
    # ------------------------------------------------------------------
    def _selected_task_code(self) -> str:
        txt = self.cmb_task.currentText()
        if txt.startswith('2_40cm'):
            return '2_40cm'
        if txt.startswith('2_shifted'):
            return '2_shifted'
        if txt.startswith('1'):
            return '1'
        if txt.startswith('2'):
            return '2'
        return 'empty'

    def _apply_preset(
        self, task: str, mode: str, ekf: bool, rviz: bool, sx: float, sy: float, syaw_deg: float
    ) -> None:
        self.cmb_task.setCurrentIndex({'1': 0, '2': 1, '2_40cm': 2, '2_shifted': 3, 'empty': 4}[task])
        self.cmb_mode.setCurrentText(mode)
        self.chk_ekf.setChecked(ekf)
        self.chk_rviz.setChecked(rviz)
        self.chk_viz.setChecked(True)
        self.chk_headless.setChecked(False)
        self.spn_x.setValue(sx)
        self.spn_y.setValue(sy)
        self.spn_yaw.setValue(syaw_deg)
        self.cmb_tilt.setCurrentText('30.0')
        self._append_log(f'[Preset] Loaded task={task}, mode={mode}, rviz={rviz}, spawn=({sx}, {sy}, {syaw_deg}°)')
        if self.sim_proc is not None:
            self.restart_sim()
        else:
            self.launch_sim()

    def launch_sim(self) -> None:
        if self.sim_proc is not None and self.sim_proc.poll() is None:
            self._append_log('[GUI] Simulation is already running. Use Stop or Restart.')
            return

        self.active_task = self._selected_task_code()
        self.active_mode = self.cmb_mode.currentText()
        yaw_rad = math.radians(self.spn_yaw.value())

        cmd = [
            'ros2', 'launch', 'amr_sim', 'sim.launch.py',
            f'task:={self.active_task}',
            f'mode:={self.active_mode}',
            f'enable_ekf:={"true" if self.chk_ekf.isChecked() else "false"}',
            f'enable_viz:={"true" if self.chk_viz.isChecked() else "false"}',
            f'rviz:={"true" if self.chk_rviz.isChecked() else "false"}',
            f'headless:={"true" if self.chk_headless.isChecked() else "false"}',
            f'camera_tilt_deg:={self.cmb_tilt.currentText()}',
            f'spawn_x:={self.spn_x.value():.3f}',
            f'spawn_y:={self.spn_y.value():.3f}',
            f'spawn_yaw:={yaw_rad:.4f}',
        ]

        self.ros_node.set_spawn_origin(self.spn_x.value(), self.spn_y.value(), yaw_rad)
        self.ros_node.set_ekf_enabled(self.chk_ekf.isChecked())
        self.ros_node.reset_telemetry()
        world_name = 'task1_lane_world' if self.active_task == '1' else (
            'task2_obstacles_world' if self.active_task == '2' else 'empty_world'
        )
        self.gz_gt.start(world_name)
        self._append_log('>>> ' + ' '.join(cmd))

        try:
            self.sim_proc = subprocess.Popen(
                cmd,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                bufsize=1,
                preexec_fn=os.setsid,
            )
        except Exception as exc:
            self._append_log(f'[ERROR] Failed to launch simulation: {exc}')
            self.sim_proc = None
            return

        self.btn_launch.setEnabled(False)
        self.btn_stop.setEnabled(True)

        threading.Thread(target=self._stream_proc_output, args=(self.sim_proc,), daemon=True).start()

    def _stream_proc_output(self, proc: subprocess.Popen) -> None:
        if proc.stdout is not None:
            for line in proc.stdout:
                self.log_signal.emit(line.rstrip('\n'))
        rc = proc.wait()
        self.proc_exited_signal.emit(rc)

    def stop_sim(self) -> None:
        self._restart_pending = False
        self._terminate_sim_process()

    def restart_sim(self) -> None:
        if self.sim_proc is not None and self.sim_proc.poll() is None:
            self._restart_pending = True
            self._terminate_sim_process()
        else:
            self.launch_sim()

    def _terminate_sim_process(self) -> None:
        self.gz_gt.stop()
        proc = self.sim_proc
        if proc is None or proc.poll() is not None:
            self.sim_proc = None
            self.btn_launch.setEnabled(True)
            self.btn_stop.setEnabled(False)
            return

        self._append_log('[GUI] Stopping simulation cleanly (SIGINT)...')
        def _killer():
            try:
                pgid = os.getpgid(proc.pid)
                os.killpg(pgid, signal.SIGINT)
                try:
                    proc.wait(timeout=4.0)
                except subprocess.TimeoutExpired:
                    os.killpg(pgid, signal.SIGTERM)
                    try:
                        proc.wait(timeout=2.0)
                    except subprocess.TimeoutExpired:
                        os.killpg(pgid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            except Exception:
                pass
            # Clean any orphaned gz sim server
            subprocess.run(['pkill', '-f', 'gz sim'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

        threading.Thread(target=_killer, daemon=True).start()

    def _on_sim_exited(self, rc: int) -> None:
        self.sim_proc = None
        self.btn_launch.setEnabled(True)
        self.btn_stop.setEnabled(False)
        self._append_log(f'[GUI] Simulation exited (code={rc}).')
        if self._restart_pending:
            self._restart_pending = False
            QTimer.singleShot(800, self.launch_sim)

    def inject_disturbance(self) -> None:
        snap = self.ros_node.snapshot()
        gt_pose, _ = self.gz_gt.get()
        cur_x, cur_y, cur_yaw = gt_pose if gt_pose is not None else (snap['ekf_x'], snap['ekf_y'], snap['ekf_yaw'])
        world = 'task1_lane_world' if self.active_task == '1' else (
            'task2_obstacles_world' if self.active_task == '2' else 'empty_world'
        )
        lane_center = 0.0 if (self.active_task == '1' or snap['active_lane'] >= 0) else 0.40
        sign = -1.0 if (cur_y - lane_center) > 0.015 else 1.0
        new_x = cur_x
        # Perturb +/-3.5 cm laterally & -/+6 deg yaw while keeping robot inside the active lane
        new_y = cur_y + sign * 0.035
        new_yaw = cur_yaw - sign * math.radians(6.0)
        qz = math.sin(0.5 * new_yaw)
        qw = math.cos(0.5 * new_yaw)
        req = (
            f'name: "mct443s_amr", position: {{x: {new_x:.3f}, y: {new_y:.3f}, z: 0.005}}, '
            f'orientation: {{x: 0.0, y: 0.0, z: {qz:.5f}, w: {qw:.5f}}}'
        )
        cmd = [
            'gz', 'service', '-s', f'/world/{world}/set_pose',
            '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
            '--timeout', '2000', '--req', req,
        ]
        self._append_log(f'[Disturbance] Perturbing robot to y={new_y:+.3f} m, yaw={math.degrees(new_yaw):+.1f}°')
        threading.Thread(
            target=lambda: subprocess.run(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL),
            daemon=True,
        ).start()

    def open_rqt_graph(self) -> None:
        self._append_log('[Tool] Launching rqt_graph...')
        subprocess.Popen(['rqt_graph'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    def open_rviz_standalone(self) -> None:
        rviz_cfg = os.path.join(self.repo_root, 'ros2_ws', 'src', 'amr_sim', 'rviz', 'sim_demo.rviz')
        self._append_log(f'[Tool] Launching RViz2 with {rviz_cfg}...')
        subprocess.Popen(
            ['rviz2', '-d', rviz_cfg, '--ros-args', '-p', 'use_sim_time:=true'],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        )

    def run_unit_tests(self) -> None:
        ws = os.path.join(self.repo_root, 'ros2_ws')
        self._append_log('[Test] Running colcon test across amr_interfaces, amr_robot, amr_sim...')
        def _runner():
            p = subprocess.Popen(
                ['bash', '-lc', f'cd "{ws}" && colcon test && colcon test-result --all'],
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
            )
            if p.stdout:
                for ln in p.stdout:
                    self.log_signal.emit('[TEST] ' + ln.rstrip('\n'))
            p.wait()
        threading.Thread(target=_runner, daemon=True).start()

    def open_arabic_guide(self) -> None:
        pdf = os.path.join(self.repo_root, 'docs', 'MCT443s_AMR_Complete_Guide_Arabic.pdf')
        if os.path.isfile(pdf):
            self._append_log(f'[Docs] Opening {pdf}')
            subprocess.Popen(['xdg-open', pdf], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        else:
            self._append_log(f'[Docs] PDF not found at {pdf}')

    def apply_vision_params(self) -> None:
        gray = self.spn_gray.value()
        ac = self.spn_adapt_c.value()
        self._append_log(f'[Vision] Applying live params to /lane_node: max_tape_gray={gray}, adaptive_c={ac:.1f}')
        def _apply():
            for pname, pval in [('max_tape_gray', str(gray)), ('adaptive_c', f'{ac:.2f}')]:
                res = subprocess.run(
                    ['ros2', 'param', 'set', '/lane_node', pname, pval],
                    capture_output=True, text=True,
                )
                msg = (res.stdout or res.stderr).strip()
                if msg:
                    self.log_signal.emit(f'[Vision] {pname}: {msg}')
        threading.Thread(target=_apply, daemon=True).start()

    def _clear_trails_and_log(self) -> None:
        self.ros_node.reset_telemetry()
        self.gz_gt.clear_path()
        self.txt_log.clear()

    def _append_log(self, text: str) -> None:
        self.txt_log.appendPlainText(text)

    # ------------------------------------------------------------------
    # 20 Hz Telemetry & Graphics Refresh
    # ------------------------------------------------------------------
    def _refresh_ui(self) -> None:
        s = self.ros_node.snapshot()

        if s['connected']:
            self.lbl_conn.setText(f"● ROS 2 LIVE  |  Sim Clock: {s['sim_time']:.2f} s")
            self.lbl_conn.setStyleSheet('font-weight:bold; color:#34d399; border:none;')
        else:
            self.lbl_conn.setText('● ROS 2: STANDBY')
            self.lbl_conn.setStyleSheet('font-weight:bold; color:#94a3b8; border:none;')

        # Color-coded FSM Banner
        st = s['state'] if s['connected'] else 'IDLE'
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
            'border-radius:8px; font-size:12.5pt; font-weight:bold;'
        )

        # Telemetry cards
        self.cards['run_time'].setText(f"{s['run_time']:.2f} s")
        lane_txt = 'RIGHT (+1)' if s['active_lane'] >= 0 else 'LEFT (-1)'
        self.cards['active_lane'].setText(lane_txt)
        self.cards['speed'].setText(f"{s['cmd_v']:.2f}/{s['ekf_v']:.2f} m/s")
        self.cards['yaw_rate'].setText(f"{s['cmd_w']:+.2f} rad/s")
        self.cards['ey'].setText(f"{s['e_y'] * 100.0:+.2f} cm")
        self.cards['epsi'].setText(f"{math.degrees(s['e_psi']):+.1f}°")
        self.cards['conf'].setText(f"{s['conf'] * 100.0:.0f}%")
        if math.isfinite(s['obs_dist']):
            obs_tag = ' OBS!' if s['obs_detected'] else ' OK'
            self.cards['tof'].setText(f"{s['obs_dist']:.2f}m{obs_tag}")
            self.cards['tof'].setStyleSheet(
                f"font-size:10pt; font-weight:bold; color:{'#f87171' if s['obs_detected'] else '#34d399'}; border:none;"
            )
        else:
            self.cards['tof'].setText('-- m')
        self.cards['ekf_xy'].setText(f"{s['ekf_x']:.2f}, {s['ekf_y']:+.2f}m")
        self.cards['ekf_yaw'].setText(f"{math.degrees(s['ekf_yaw']):+.1f}°")

        # Topic Hz labels
        names = {'lane': 'Lane', 'obs': 'Obs', 'ekf': 'EKF', 'cmd': 'Cmd', 'tof': 'ToF'}
        for k, nm in names.items():
            hz = s['rates'].get(k, 0.0)
            self.hz_labels[k].setText(f'{nm}\n{hz:.0f} Hz' if hz > 0.5 else f'{nm}\n--')
            col = '#34d399' if hz > 5.0 else '#64748b'
            self.hz_labels[k].setStyleSheet(
                f'background:#0f172a; border:1px solid #1e293b; border-radius:5px; padding:3px; font-size:8pt; color:{col}; font-weight:bold;'
            )

        # Progress bar
        cm = max(0, min(1000, int(round(s['ekf_x'] * 100.0))))
        self.prog_track.setValue(cm)
        self.prog_track.setFormat(f"Track Progress: {s['ekf_x']:.2f} m / 10.00 m ({cm / 10.0:.1f}%)")

        # 2D Arena Map (prefer exact Gazebo ground-truth pose for footprint, plus spawn-aligned EKF/raw paths)
        gt_pose, gt_path = self.gz_gt.get()
        display_pose = gt_pose if gt_pose is not None else (s['ekf_x'], s['ekf_y'], s['ekf_yaw'])
        self.arena_map.update_state(
            self.active_task,
            gt_path,
            s['ekf_path'],
            s['raw_path'],
            display_pose,
            s['obs_detected'],
        )

        # Live BEV video frame
        rgb = s['rgb']
        if rgb is not None and self.chk_bev.isChecked():
            h, w, ch = rgb.shape
            qimg = QImage(rgb.data, w, h, ch * w, QImage.Format_RGB888)
            pix = QPixmap.fromImage(qimg).scaled(
                self.lbl_video.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation
            )
            self.lbl_video.setPixmap(pix)

        # Auto-log finished run into Scorecard
        if s['finished'] and not s['run_recorded']:
            with self.ros_node.lock:
                self.ros_node.run_recorded = True
            row = self.tbl_runs.rowCount()
            self.tbl_runs.insertRow(row)
            vals = [
                f'Task {self.active_task}',
                self.active_mode,
                f"{s['run_time']:.3f}",
                f"{s['ekf_x']:.3f} m",
                f"{s['max_abs_ey_follow'] * 100.0:.2f} cm",
            ]
            for col_i, txt in enumerate(vals):
                item = QTableWidgetItem(txt)
                item.setTextAlignment(Qt.AlignCenter)
                self.tbl_runs.setItem(row, col_i, item)
            self._append_log(
                f"[Scorecard] FINISHED Task {self.active_task} ({self.active_mode}) "
                f"in {s['run_time']:.3f} s | X={s['ekf_x']:.3f} m | Max |e_y|={s['max_abs_ey_follow']*100:.2f} cm"
            )

    def closeEvent(self, event) -> None:
        self._terminate_sim_process()
        super().closeEvent(event)


def main(args=None) -> None:
    rclpy.init(args=args)
    ros_node = GuiTelemetryNode()

    stop_evt = threading.Event()
    def _spin_ros():
        try:
            while rclpy.ok() and not stop_evt.is_set():
                rclpy.spin_once(ros_node, timeout_sec=0.02)
        except (KeyboardInterrupt, ExternalShutdownException, RCLError):
            pass

    spin_thread = threading.Thread(target=_spin_ros, daemon=True)
    spin_thread.start()

    app = QApplication(sys.argv)
    win = SimControlCenter(ros_node)
    win.show()

    rc = 0
    try:
        rc = app.exec_()
    finally:
        stop_evt.set()
        spin_thread.join(timeout=1.0)
        ros_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(rc)


if __name__ == '__main__':
    main()
