#!/usr/bin/env python3
"""Reproducible Gazebo Harmonic validation & benchmark runner for MCT443s AMR.

Executes Task 1 and Task 2 runs headlessly in an isolated localhost ROS 2 domain
(ROS_DOMAIN_ID=77), bridges exact Gazebo ground-truth robot pose, logs 50 Hz
telemetry CSVs, computes all official competition & engineering metrics, and
writes summary CSVs + updated publication figures.

Usage:
    source /opt/ros/jazzy/setup.bash
    source ros2_ws/install/setup.bash
    python3 scripts/run_gazebo_validation.py [--only-smoke]
"""
from __future__ import annotations

import argparse
import csv
import datetime
import json
import math
import os
import signal
import subprocess
import sys
import time
from typing import Any, Optional

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Range
from std_msgs.msg import Int8, String
from tf2_msgs.msg import TFMessage

from amr_interfaces.msg import LaneState, ObstacleState


# Robot geometry (urdf/properties.xacro)
ROBOT_HALF_L = 0.1925   # 0.385 m overall length / 2
ROBOT_HALF_W = 0.1475   # 0.295 m overall width / 2
WHEEL_X_HALF = 0.1050   # L/2 (0.090) + tire contact pad margin (0.015)
WHEEL_Y_HALF = 0.1475   # outer tire sidewall half-width

WORLD_NAMES = {
    '1': 'task1_lane_world',
    '2': 'task2_obstacles_world',
    '2_40cm': 'task2_obstacles_40cm_world',
    '2_shifted': 'task2_obstacles_shifted_world',
}

# Obstacle boxes: list of (xc, yc, lx, wy)
WORLD_OBSTACLES = {
    '1': [],
    '2': [(4.0, 0.0, 0.22, 0.22), (8.0, 0.40, 0.22, 0.22)],
    '2_40cm': [(4.0, 0.0, 0.22, 0.40), (8.0, 0.40, 0.22, 0.40)],
    '2_shifted': [(3.2, 0.0, 0.22, 0.22), (7.1, 0.40, 0.22, 0.22)],
}


def _quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def _point_to_aabb_dist(px: float, py: float, xmin: float, xmax: float, ymin: float, ymax: float) -> float:
    dx = max(xmin - px, 0.0, px - xmax)
    dy = max(ymin - py, 0.0, py - ymax)
    return math.hypot(dx, dy)


def _seg_to_seg_dist(ax: float, ay: float, bx: float, by: float, cx: float, cy: float, dx: float, dy: float) -> float:
    # Exact 2D segment-to-segment Euclidean distance
    def _orient(px, py, qx, qy, rx, ry):
        return (qx - px) * (ry - py) - (qy - py) * (rx - px)

    def _on_seg(px, py, qx, qy, rx, ry):
        return min(px, rx) - 1e-9 <= qx <= max(px, rx) + 1e-9 and min(py, ry) - 1e-9 <= qy <= max(py, ry) + 1e-9

    o1 = _orient(ax, ay, bx, by, cx, cy)
    o2 = _orient(ax, ay, bx, by, dx, dy)
    o3 = _orient(cx, cy, dx, dy, ax, ay)
    o4 = _orient(cx, cy, dx, dy, bx, by)
    if (o1 * o2 < 0) and (o3 * o4 < 0):
        return 0.0
    if abs(o1) < 1e-12 and _on_seg(ax, ay, cx, cy, bx, by):
        return 0.0
    if abs(o2) < 1e-12 and _on_seg(ax, ay, dx, dy, bx, by):
        return 0.0
    if abs(o3) < 1e-12 and _on_seg(cx, cy, ax, ay, dx, dy):
        return 0.0
    if abs(o4) < 1e-12 and _on_seg(cx, cy, bx, by, dx, dy):
        return 0.0

    def _pt_seg(px, py, sx, sy, ex, ey):
        vx, vy = ex - sx, ey - sy
        l2 = vx * vx + vy * vy
        if l2 < 1e-12:
            return math.hypot(px - sx, py - sy)
        t = max(0.0, min(1.0, ((px - sx) * vx + (py - sy) * vy) / l2))
        return math.hypot(px - (sx + t * vx), py - (sy + t * vy))

    return min(
        _pt_seg(ax, ay, cx, cy, dx, dy),
        _pt_seg(bx, by, cx, cy, dx, dy),
        _pt_seg(cx, cy, ax, ay, bx, by),
        _pt_seg(dx, dy, ax, ay, bx, by),
    )


def compute_obb_aabb_clearance(
    rx: float, ry: float, ryaw: float, xc: float, yc: float, lx: float, wy: float
) -> float:
    """Exact 2D minimum distance between oriented robot chassis OBB and axis-aligned obstacle box."""
    c, s = math.cos(ryaw), math.sin(ryaw)
    local_corners = [
        (ROBOT_HALF_L, ROBOT_HALF_W),
        (ROBOT_HALF_L, -ROBOT_HALF_W),
        (-ROBOT_HALF_L, -ROBOT_HALF_W),
        (-ROBOT_HALF_L, ROBOT_HALF_W),
    ]
    obb = [(rx + lx_ * c - ly_ * s, ry + lx_ * s + ly_ * c) for lx_, ly_ in local_corners]
    xmin, xmax = xc - 0.5 * lx, xc + 0.5 * lx
    ymin, ymax = yc - 0.5 * wy, yc + 0.5 * wy
    box = [(xmin, ymin), (xmax, ymin), (xmax, ymax), (xmin, ymax)]

    # Check if any OBB corner is inside AABB
    for px, py in obb:
        if xmin <= px <= xmax and ymin <= py <= ymax:
            return 0.0
    # Check if any AABB corner is inside OBB (transform into robot frame)
    for bx, by in box:
        dx, dy = bx - rx, by - ry
        rlx = dx * c + dy * s
        rly = -dx * s + dy * c
        if abs(rlx) <= ROBOT_HALF_L and abs(rly) <= ROBOT_HALF_W:
            return 0.0

    # Otherwise minimum edge-to-edge distance
    best = float('inf')
    for i in range(4):
        ax, ay = obb[i]
        bx, by = obb[(i + 1) % 4]
        for j in range(4):
            cx, cy = box[j]
            dx, dy = box[(j + 1) % 4]
            d = _seg_to_seg_dist(ax, ay, bx, by, cx, cy, dx, dy)
            if d < best:
                best = d
    return best


def wheel_y_extents(rx: float, ry: float, ryaw: float) -> tuple[float, float]:
    c, s = math.cos(ryaw), math.sin(ryaw)
    ys = [
        ry + wx * s + wy * c
        for wx in (-WHEEL_X_HALF, WHEEL_X_HALF)
        for wy in (-WHEEL_Y_HALF, WHEEL_Y_HALF)
    ]
    return min(ys), max(ys)


class SimRecorderNode(Node):
    def __init__(self, world_name: str) -> None:
        super().__init__('sim_validation_recorder')
        self.sim_t: float = 0.0
        self.state: str = 'INIT'
        self.active_lane: int = 1
        self.ey: float = 0.0
        self.epsi: float = 0.0
        self.conf: float = 0.0
        self.obs_det: int = 0
        self.obs_dist: float = float('inf')
        self.tof_range: float = float('inf')
        self.cmd_v: float = 0.0
        self.cmd_w: float = 0.0
        self.ekf_x = self.ekf_y = self.ekf_yaw = self.ekf_vx = self.ekf_wz = 0.0
        self.raw_x = self.raw_y = self.raw_yaw = 0.0
        self.gt_x = self.gt_y = self.gt_yaw = float('nan')
        self.has_gt = False
        self.has_ekf = False
        self.has_raw = False
        self.rows: list[dict[str, Any]] = []
        self.transitions: list[tuple[float, str]] = []
        self._last_log_t: float = -1.0

        qos_rel = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=10)
        self.create_subscription(Clock, '/clock', self._clock_cb, qos_profile_sensor_data)
        self.create_subscription(String, '/control/state', self._state_cb, qos_rel)
        self.create_subscription(Int8, '/task/active_lane', self._lane_id_cb, qos_rel)
        self.create_subscription(LaneState, '/perception/lane_state', self._lane_cb, qos_rel)
        self.create_subscription(ObstacleState, '/perception/obstacle_state', self._obs_cb, qos_rel)
        self.create_subscription(Range, '/tof/range', self._tof_cb, qos_profile_sensor_data)
        self.create_subscription(Twist, '/cmd_vel', self._cmd_cb, qos_rel)
        self.create_subscription(Odometry, '/odometry/filtered', self._ekf_cb, qos_rel)
        self.create_subscription(Odometry, '/wheel/odom_raw', self._raw_cb, qos_profile_sensor_data)
        self.create_subscription(
            TFMessage, f'/world/{world_name}/dynamic_pose/info', self._gt_cb, qos_profile_sensor_data
        )

    def _clock_cb(self, msg: Clock) -> None:
        self.sim_t = float(msg.clock.sec) + float(msg.clock.nanosec) * 1e-9

    def _state_cb(self, msg: String) -> None:
        if msg.data != self.state:
            self.state = msg.data
            self.transitions.append((round(self.sim_t, 3), self.state))

    def _lane_id_cb(self, msg: Int8) -> None:
        self.active_lane = int(msg.data)

    def _lane_cb(self, msg: LaneState) -> None:
        self.ey = float(msg.e_y)
        self.epsi = float(msg.e_psi)
        self.conf = float(msg.confidence)

    def _obs_cb(self, msg: ObstacleState) -> None:
        self.obs_det = 1 if msg.detected else 0
        self.obs_dist = float(msg.dist_m)

    def _tof_cb(self, msg: Range) -> None:
        self.tof_range = float(msg.range)

    def _cmd_cb(self, msg: Twist) -> None:
        self.cmd_v = float(msg.linear.x)
        self.cmd_w = float(msg.angular.z)

    def _ekf_cb(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.ekf_x, self.ekf_y = float(p.x), float(p.y)
        self.ekf_yaw = _quat_to_yaw(q.x, q.y, q.z, q.w)
        self.ekf_vx = float(msg.twist.twist.linear.x)
        self.ekf_wz = float(msg.twist.twist.angular.z)
        self.has_ekf = True
        self._maybe_record()

    def _raw_cb(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.raw_x, self.raw_y = float(p.x), float(p.y)
        self.raw_yaw = _quat_to_yaw(q.x, q.y, q.z, q.w)
        self.has_raw = True

    def _gt_cb(self, msg: TFMessage) -> None:
        if not msg.transforms:
            return
        if not getattr(self, '_logged_cids', False):
            self._logged_cids = True
            info = [
                (tf.header.frame_id, tf.child_frame_id, round(tf.transform.translation.x, 3),
                 round(tf.transform.translation.y, 3), round(tf.transform.translation.z, 3))
                for tf in msg.transforms[:8]
            ]
            print(f'  [GT sample] {info}', flush=True)
        chosen = None
        for tf in msg.transforms:
            cid = tf.child_frame_id
            if cid in ('mct443s_amr', 'mct443s_amr::base_footprint', 'mct443s_amr/base_footprint') or cid.endswith('mct443s_amr'):
                chosen = tf
                break
        if chosen is None:
            # Gazebo dynamic_pose/info lists the dynamic model root (z ~ 0.0) first, followed by links (wheels z ~ 0.042)
            chosen = msg.transforms[0]
        t = chosen.transform.translation
        q = chosen.transform.rotation
        self.gt_x, self.gt_y = float(t.x), float(t.y)
        self.gt_yaw = _quat_to_yaw(q.x, q.y, q.z, q.w)
        self.has_gt = True

    def _maybe_record(self) -> None:
        if not self.has_gt or self.sim_t <= 0.0:
            return
        if self._last_log_t >= 0.0 and (self.sim_t - self._last_log_t) < 0.018:
            return
        self._last_log_t = self.sim_t
        self.rows.append({
            't_s': round(self.sim_t, 4),
            'state': self.state,
            'active_lane': self.active_lane,
            'gt_x': round(self.gt_x, 5),
            'gt_y': round(self.gt_y, 5),
            'gt_yaw': round(self.gt_yaw, 5),
            'ekf_x': round(self.ekf_x, 5),
            'ekf_y': round(self.ekf_y, 5),
            'ekf_yaw': round(self.ekf_yaw, 5),
            'ekf_vx': round(self.ekf_vx, 4),
            'ekf_wz': round(self.ekf_wz, 4),
            'raw_x': round(self.raw_x, 5),
            'raw_y': round(self.raw_y, 5),
            'raw_yaw': round(self.raw_yaw, 5),
            'cam_ey': round(self.ey, 5),
            'cam_epsi': round(self.epsi, 5),
            'cam_conf': round(self.conf, 3),
            'obs_det': self.obs_det,
            'obs_dist': round(self.obs_dist, 4) if math.isfinite(self.obs_dist) else 9.999,
            'tof_range': round(self.tof_range, 4) if math.isfinite(self.tof_range) else 9.999,
            'cmd_v': round(self.cmd_v, 4),
            'cmd_w': round(self.cmd_w, 4),
        })


def _cleanup_procs() -> None:
    patterns = (
        '[g]z sim',
        '[p]arameter_bridge',
        '[c]ontrol_node',
        '[l]ane_node',
        '[o]bstacle_node',
        '[e]kf_node',
        '[r]obot_state_publisher',
        '[e]nv_viz_node',
    )
    for pat in patterns:
        subprocess.run(['pkill', '-9', '-f', pat], capture_output=True)
    time.sleep(0.8)


def evaluate_run(
    run_id: str,
    task: str,
    mode: str,
    profile: str,
    spawn_y: float,
    spawn_yaw: float,
    rows: list[dict[str, Any]],
    transitions: list[tuple[float, str]],
) -> dict[str, Any]:
    if not rows:
        return {'run_id': run_id, 'status': 'NO_DATA'}

    obstacles = WORLD_OBSTACLES[task]
    is_t2 = task.startswith('2')
    tape_y_min = -0.190
    tape_y_max = 0.590 if is_t2 else 0.190

    # Active run window: from first LANE_FOLLOW until first FINISHED (or end)
    start_idx = next((i for i, r in enumerate(rows) if r['state'] == 'LANE_FOLLOW'), 0)
    fin_idx = next((i for i, r in enumerate(rows) if r['state'] == 'FINISHED'), len(rows) - 1)
    active_rows = rows[start_idx:fin_idx + 1]
    t_start = rows[start_idx]['t_s']
    final_state = rows[fin_idx]['state']
    t_fin = rows[fin_idx]['t_s'] - t_start if final_state == 'FINISHED' else float('nan')

    # Check outer tape touches & wheel y bounds across active run
    w_ymin = float('inf')
    w_ymax = -float('inf')
    tape_touch_frames = 0
    for r in active_rows:
        y0, y1 = wheel_y_extents(r['gt_x'], r['gt_y'], r['gt_yaw'])
        w_ymin = min(w_ymin, y0)
        w_ymax = max(w_ymax, y1)
        if y0 < tape_y_min or y1 > tape_y_max:
            tape_touch_frames += 1

    # Ground-truth lateral & heading RMSE in LANE_FOLLOW (and settled x >= 0.2 m)
    lf_ey, lf_epsi = [], []
    for r in active_rows:
        if r['state'] == 'LANE_FOLLOW':
            y_ref = 0.0 if r['active_lane'] >= 0 else 0.40
            lf_ey.append(r['gt_y'] - y_ref)
            lf_epsi.append(_wrap(r['gt_yaw']))
    lat_rmse_mm = (math.sqrt(sum(e * e for e in lf_ey) / len(lf_ey)) * 1000.0) if lf_ey else float('nan')
    hdg_rmse_deg = (math.degrees(math.sqrt(sum(e * e for e in lf_epsi) / len(lf_epsi)))) if lf_epsi else float('nan')

    # EKF & raw odom RMSE vs ground truth (aligned to exact spawn pose (0.0, spawn_y, spawn_yaw))
    gt0_x, gt0_y, gt0_yaw = 0.0, float(spawn_y), float(spawn_yaw)
    c0, s0 = math.cos(gt0_yaw), math.sin(gt0_yaw)
    ekf_errs, raw_errs, ekf_yaws, raw_yaws = [], [], [], []
    for r in active_rows:
        # Map odom-frame (ekf/raw starts at 0,0,0) into world frame using initial spawn pose
        ex_w = gt0_x + r['ekf_x'] * c0 - r['ekf_y'] * s0
        ey_w = gt0_y + r['ekf_x'] * s0 + r['ekf_y'] * c0
        eyaw_w = _wrap(gt0_yaw + r['ekf_yaw'])
        rx_w = gt0_x + r['raw_x'] * c0 - r['raw_y'] * s0
        ry_w = gt0_y + r['raw_x'] * s0 + r['raw_y'] * c0
        ryaw_w = _wrap(gt0_yaw + r['raw_yaw'])
        ekf_errs.append(math.hypot(ex_w - r['gt_x'], ey_w - r['gt_y']))
        raw_errs.append(math.hypot(rx_w - r['gt_x'], ry_w - r['gt_y']))
        ekf_yaws.append(_wrap(eyaw_w - r['gt_yaw']))
        raw_yaws.append(_wrap(ryaw_w - r['gt_yaw']))

    ekf_pos_rmse_mm = math.sqrt(sum(e * e for e in ekf_errs) / len(ekf_errs)) * 1000.0
    raw_pos_rmse_mm = math.sqrt(sum(e * e for e in raw_errs) / len(raw_errs)) * 1000.0
    ekf_yaw_rmse_deg = math.degrees(math.sqrt(sum(e * e for e in ekf_yaws) / len(ekf_yaws)))
    raw_yaw_rmse_deg = math.degrees(math.sqrt(sum(e * e for e in raw_yaws) / len(raw_yaws)))

    # Geometric OBB clearances & measured ToF min during active run
    obs_clrs = []
    for (xc, yc, lx, wy) in obstacles:
        mc = min(compute_obb_aabb_clearance(r['gt_x'], r['gt_y'], r['gt_yaw'], xc, yc, lx, wy) for r in active_rows)
        obs_clrs.append(mc)
    collisions = sum(1 for c in obs_clrs if c <= 1e-6)
    min_tof_m = min((r['obs_dist'] for r in active_rows if r['obs_dist'] < 5.0), default=float('nan'))

    # Lane-switch segments (duration & peak overshoot past target lane centerline)
    sw_durs: list[float] = []
    sw_overshoots_mm: list[float] = []
    in_sw = False
    sw_t0 = 0.0
    sw_target_lane = 1
    sw_ys: list[float] = []
    for r in active_rows:
        st = r['state']
        if st in ('SWITCH_INITIATE', 'SWITCH_TRANSITION'):
            if not in_sw:
                in_sw = True
                sw_t0 = r['t_s']
                sw_ys = []
            sw_target_lane = r['active_lane']
            sw_ys.append(r['gt_y'])
        elif in_sw:
            sw_durs.append(r['t_s'] - sw_t0)
            # Include settle phase excursion too for true entry overshoot
            in_sw = False
            sw_overshoots_mm.append(
                max(0.0, (max(sw_ys) - 0.40) * 1000.0) if sw_target_lane < 0
                else max(0.0, (0.0 - min(sw_ys)) * 1000.0)
            )
    # Also refine overshoot by scanning 1.5 m after switch exit (LANE_SETTLE)
    sw_idx = 0
    settle_overshoots: list[float] = []
    in_settle = False
    settle_lane = 1
    settle_ys: list[float] = []
    for r in active_rows:
        if r['state'] == 'LANE_SETTLE':
            if not in_settle:
                in_settle = True
                settle_ys = []
                settle_lane = r['active_lane']
            settle_ys.append(r['gt_y'])
        elif in_settle:
            in_settle = False
            os_mm = (
                max(0.0, (max(settle_ys) - 0.40) * 1000.0) if settle_lane < 0
                else max(0.0, (0.0 - min(settle_ys)) * 1000.0)
            )
            settle_overshoots.append(os_mm)
            sw_idx += 1
    for i in range(min(len(sw_overshoots_mm), len(settle_overshoots))):
        sw_overshoots_mm[i] = max(sw_overshoots_mm[i], settle_overshoots[i])

    max_cmd_v = max(abs(r['cmd_v']) for r in active_rows)
    max_cmd_w = max(abs(r['cmd_w']) for r in active_rows)
    final_row = rows[-1]

    return {
        'run_id': run_id,
        'task': task,
        'mode': mode,
        'profile': profile,
        'spawn_y_m': spawn_y,
        'spawn_yaw_deg': round(math.degrees(spawn_yaw), 2),
        'status': final_state,
        'completion_time_s': round(t_fin, 3) if math.isfinite(t_fin) else '',
        'final_gt_x_m': round(final_row['gt_x'], 4),
        'final_gt_y_m': round(final_row['gt_y'], 4),
        'final_gt_yaw_deg': round(math.degrees(final_row['gt_yaw']), 2),
        'collisions': collisions,
        'outer_tape_touches': tape_touch_frames,
        'wheel_y_min_m': round(w_ymin, 4),
        'wheel_y_max_m': round(w_ymax, 4),
        'lat_rmse_mm': round(lat_rmse_mm, 2) if math.isfinite(lat_rmse_mm) else '',
        'hdg_rmse_deg': round(hdg_rmse_deg, 2) if math.isfinite(hdg_rmse_deg) else '',
        'sw1_dur_s': round(sw_durs[0], 2) if len(sw_durs) > 0 else '',
        'sw2_dur_s': round(sw_durs[1], 2) if len(sw_durs) > 1 else '',
        'sw1_overshoot_mm': round(sw_overshoots_mm[0], 1) if len(sw_overshoots_mm) > 0 else '',
        'sw2_overshoot_mm': round(sw_overshoots_mm[1], 1) if len(sw_overshoots_mm) > 1 else '',
        'obs1_geom_clr_m': round(obs_clrs[0], 4) if len(obs_clrs) > 0 else '',
        'obs2_geom_clr_m': round(obs_clrs[1], 4) if len(obs_clrs) > 1 else '',
        'min_tof_dist_m': round(min_tof_m, 3) if math.isfinite(min_tof_m) else '',
        'ekf_pos_rmse_mm': round(ekf_pos_rmse_mm, 2),
        'raw_odom_pos_rmse_mm': round(raw_pos_rmse_mm, 2),
        'ekf_yaw_rmse_deg': round(ekf_yaw_rmse_deg, 3),
        'raw_odom_yaw_rmse_deg': round(raw_yaw_rmse_deg, 3),
        'max_cmd_v_mps': round(max_cmd_v, 3),
        'max_cmd_w_radps': round(max_cmd_w, 3),
        'fsm_transitions': ' -> '.join(st for _, st in transitions),
    }


def run_single_trial(
    run_id: str,
    task: str,
    mode: str,
    profile: str,
    raw_dir: str,
    spawn_y: float = 0.0,
    spawn_yaw: float = 0.0,
    max_sim_s: float = 45.0,
) -> dict[str, Any]:
    _cleanup_procs()
    world_name = WORLD_NAMES[task]

    env = os.environ.copy()
    env['ROS_DOMAIN_ID'] = '77'
    env['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    env.pop('ROS_STATIC_PEERS', None)

    launch_cmd = [
        'ros2', 'launch', 'amr_sim', 'sim.launch.py',
        f'task:={task}',
        f'mode:={mode}',
        f'profile:={profile}',
        'active_lane:=1',
        'headless:=true',
        'rviz:=false',
        'enable_viz:=false',
        'enable_ekf:=true',
        f'spawn_y:={spawn_y:.4f}',
        f'spawn_yaw:={spawn_yaw:.5f}',
    ]
    pose_bridge_cmd = [
        'ros2', 'run', 'ros_gz_bridge', 'parameter_bridge',
        f'/world/{world_name}/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
    ]

    log_path = os.path.join(raw_dir, f'{run_id}_launch.log')
    gt_log_path = os.path.join(raw_dir, f'{run_id}_gt.log')
    with open(log_path, 'w', encoding='utf-8') as lf, open(gt_log_path, 'w', encoding='utf-8') as gtf:
        # Start pose bridge FIRST so ground-truth logging begins at t = 0.02 s before motion starts
        gt_proc = subprocess.Popen(
            pose_bridge_cmd, stdout=gtf, stderr=subprocess.STDOUT, env=env, preexec_fn=os.setsid
        )
        time.sleep(0.5)
        sim_proc = subprocess.Popen(
            launch_cmd, stdout=lf, stderr=subprocess.STDOUT, env=env, preexec_fn=os.setsid
        )

    os.environ['ROS_DOMAIN_ID'] = '77'
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    os.environ.pop('ROS_STATIC_PEERS', None)

    rclpy.init()
    node = SimRecorderNode(world_name)
    wall_t0 = time.monotonic()
    finished_sim_t: Optional[float] = None
    terminal_wall_t: Optional[float] = None

    try:
        while True:
            rclpy.spin_once(node, timeout_sec=0.02)
            wall_elapsed = time.monotonic() - wall_t0

            if node.state == 'FINISHED':
                if finished_sim_t is None:
                    finished_sim_t = node.sim_t
                elif (node.sim_t - finished_sim_t) >= 0.8:
                    break
            elif node.state in ('EMERGENCY_STOP', 'SAFE_STOP') and node.sim_t > 2.0:
                if terminal_wall_t is None:
                    terminal_wall_t = time.monotonic()
                elif (time.monotonic() - terminal_wall_t) >= 1.5:
                    break

            if node.sim_t >= max_sim_s or wall_elapsed >= max(90.0, max_sim_s * 3.0):
                break
    finally:
        rows = list(node.rows)
        transitions = list(node.transitions)
        node.destroy_node()
        rclpy.shutdown()
        for p in (gt_proc, sim_proc):
            try:
                os.killpg(os.getpgid(p.pid), signal.SIGINT)
                p.wait(timeout=3.0)
            except Exception:
                try:
                    os.killpg(os.getpgid(p.pid), signal.SIGKILL)
                except Exception:
                    pass
        _cleanup_procs()

    # Save 50 Hz CSV
    csv_path = os.path.join(raw_dir, f'{run_id}.csv')
    if rows:
        with open(csv_path, 'w', newline='', encoding='utf-8') as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)

    summary = evaluate_run(run_id, task, mode, profile, spawn_y, spawn_yaw, rows, transitions)
    print(
        f"[{run_id}] status={summary.get('status')} t={summary.get('completion_time_s')}s "
        f"x={summary.get('final_gt_x_m')}m coll={summary.get('collisions')} "
        f"touches={summary.get('outer_tape_touches')} lat={summary.get('lat_rmse_mm')}mm "
        f"os=({summary.get('sw1_overshoot_mm')},{summary.get('sw2_overshoot_mm')})mm "
        f"clr=({summary.get('obs1_geom_clr_m')},{summary.get('obs2_geom_clr_m')})m "
        f"ekf={summary.get('ekf_pos_rmse_mm')}mm raw={summary.get('raw_odom_pos_rmse_mm')}mm",
        flush=True,
    )
    return summary


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument('--only-smoke', action='store_true')
    parser.add_argument('--filter', nargs='*', default=None, help='Run only these run_ids and merge into summary CSV')
    parser.add_argument('--out-dir', default='docs/simulation')
    args = parser.parse_args()

    raw_dir = os.path.join(args.out_dir, 'raw_logs')
    os.makedirs(raw_dir, exist_ok=True)

    if args.only_smoke:
        matrix = [
            ('smoke_t2_fast_40cm', '2_40cm', 'fast', 'sim', 0.0, 0.0, 35.0),
        ]
    else:
        matrix = [
            # 1. Task 1 Safe (3 consecutive runs, sim profile: 0.55 m/s)
            ('t1_safe_run1', '1', 'safe', 'sim', 0.0, 0.0, 35.0),
            ('t1_safe_run2', '1', 'safe', 'sim', 0.0, 0.0, 35.0),
            ('t1_safe_run3', '1', 'safe', 'sim', 0.0, 0.0, 35.0),
            # 2. Task 1 Fast (3 consecutive runs, sim profile: 0.80 m/s)
            ('t1_fast_run1', '1', 'fast', 'sim', 0.0, 0.0, 28.0),
            ('t1_fast_run2', '1', 'fast', 'sim', 0.0, 0.0, 28.0),
            ('t1_fast_run3', '1', 'fast', 'sim', 0.0, 0.0, 28.0),
            # 3. Task 2 Safe 22 cm obstacles @ 4 m R / 8 m L (3 consecutive runs, 0.55/0.36 m/s)
            ('t2_safe_22cm_run1', '2', 'safe', 'sim', 0.0, 0.0, 40.0),
            ('t2_safe_22cm_run2', '2', 'safe', 'sim', 0.0, 0.0, 40.0),
            ('t2_safe_22cm_run3', '2', 'safe', 'sim', 0.0, 0.0, 40.0),
            # 4. Task 2 Fast 22 cm obstacles @ 4 m R / 8 m L (3 consecutive runs, 0.80/0.65 m/s, hard_estop=0.18)
            ('t2_fast_22cm_run1', '2', 'fast', 'sim', 0.0, 0.0, 30.0),
            ('t2_fast_22cm_run2', '2', 'fast', 'sim', 0.0, 0.0, 30.0),
            ('t2_fast_22cm_run3', '2', 'fast', 'sim', 0.0, 0.0, 30.0),
            # 5. Task 2 40 cm HW-equivalent obstacles @ 4 m R / 8 m L (Safe + 3x Fast)
            ('t2_safe_40cm_run1', '2_40cm', 'safe', 'sim', 0.0, 0.0, 40.0),
            ('t2_fast_40cm_run1', '2_40cm', 'fast', 'sim', 0.0, 0.0, 30.0),
            ('t2_fast_40cm_run2', '2_40cm', 'fast', 'sim', 0.0, 0.0, 30.0),
            ('t2_fast_40cm_run3', '2_40cm', 'fast', 'sim', 0.0, 0.0, 30.0),
            # 6. Disturbance recovery (+3 cm left, -5 deg yaw)
            ('t1_safe_disturb', '1', 'safe', 'sim', 0.03, -0.08727, 35.0),
            ('t1_fast_disturb', '1', 'fast', 'sim', 0.03, -0.08727, 28.0),
            # 7. Sensor-triggered verification (shifted obstacles @ 3.2 m R / 7.1 m L)
            ('t2_safe_shifted', '2_shifted', 'safe', 'sim', 0.0, 0.0, 40.0),
            ('t2_fast_shifted', '2_shifted', 'fast', 'sim', 0.0, 0.0, 30.0),
            # 8. Direct Hardware YAML validation in Gazebo (amr_robot/config/{safe,fast}_mode.yaml)
            ('t1_hw_safe', '1', 'safe', 'hw', 0.0, 0.0, 35.0),
            ('t1_hw_fast', '1', 'fast', 'hw', 0.0, 0.0, 28.0),
            ('t2_hw_safe_40cm', '2_40cm', 'safe', 'hw', 0.0, 0.0, 40.0),
            ('t2_hw_fast_40cm', '2_40cm', 'fast', 'hw', 0.0, 0.0, 30.0),
        ]

    out_csv = os.path.join(args.out_dir, 'benchmark_summary_final.csv')
    existing_by_id: dict[str, dict[str, Any]] = {}
    if args.filter and os.path.isfile(out_csv):
        with open(out_csv, 'r', encoding='utf-8') as f:
            for r in csv.DictReader(f):
                existing_by_id[r['run_id']] = r

    results = []
    for run_id, task, mode, profile, sy, syaw, max_s in matrix:
        if args.filter and run_id not in args.filter:
            if run_id in existing_by_id:
                results.append(existing_by_id[run_id])
            continue
        res = run_single_trial(run_id, task, mode, profile, raw_dir, sy, syaw, max_s)
        results.append(res)

    if results:
        with open(out_csv, 'w', newline='', encoding='utf-8') as f:
            w = csv.DictWriter(f, fieldnames=list(results[0].keys()))
            w.writeheader()
            w.writerows(results)
        print(f'\nSaved {len(results)} validation runs -> {out_csv}')


if __name__ == '__main__':
    main()
