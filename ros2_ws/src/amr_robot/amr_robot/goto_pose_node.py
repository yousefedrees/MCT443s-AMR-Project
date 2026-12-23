#!/usr/bin/env python3
"""On-Pi closed-loop Go-To-(x, y, theta) pose controller for manual free-driving tests.

Runs directly on the Raspberry Pi (localhost DDS to EKF, ToF/obstacle_node, and esp32_bridge_node)
so closed-loop motion control and directional ToF emergency stops are 100% immune to Wi-Fi latency
or power-save drops.

Only launched inside the Manual Test Bridge (never during autonomous Task 1 / Task 2 runs).
Only publishes /cmd_vel while a Go-To goal is active, then emits zero-Twist brake frames and stops
publishing so W/A/S/D teleop never conflicts with it.
"""
from __future__ import annotations

import argparse
from collections import deque
import json
import math
import sys
import time
from typing import Optional

import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.utilities import remove_ros_args

from amr_interfaces.msg import ObstacleState
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Range
from std_msgs.msg import Bool, String


MIN_TURN_RADPS = 0.15
MIN_GOTO_TURN_RADPS = 0.35
MAX_TURN_RADPS = 3.50


def clamp_turn_rate(rate: float) -> float:
    return max(MIN_TURN_RADPS, min(MAX_TURN_RADPS, float(rate)))


def clamp_goto_turn_rate(rate: float) -> float:
    return max(MIN_GOTO_TURN_RADPS, min(MAX_TURN_RADPS, float(rate)))


def _wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


class GoToPoseController:
    """Pure-Python 3-phase (ALIGN -> DRIVE -> SETTLE -> FINAL_YAW) pose controller with ToF & watchdog safety."""

    def __init__(
        self,
        pos_tol_m: float = 0.04,
        yaw_tol_deg: float = 3.5,
        align_enter_deg: float = 22.0,
        align_exit_deg: float = 10.0,
        realign_deg: float = 55.0,
        accel_limit_m_s2: float = 0.85,
        settle_pause_s: float = 0.20,
        odom_timeout_s: float = 0.80,
    ) -> None:
        self.pos_tol_m = float(pos_tol_m)
        self.yaw_tol_rad = math.radians(float(yaw_tol_deg))
        self.align_enter_rad = math.radians(float(align_enter_deg))
        self.align_exit_rad = math.radians(float(align_exit_deg))
        self.realign_rad = math.radians(float(realign_deg))
        self.accel_limit_m_s2 = float(accel_limit_m_s2)
        self.settle_pause_s = float(settle_pause_s)
        self.odom_timeout_s = float(odom_timeout_s)

        # Latest pose & velocity (from EKF or wheel odom fallback)
        self.x: float = 0.0
        self.y: float = 0.0
        self.yaw: float = 0.0
        self.v: float = 0.0
        self.w: float = 0.0
        self.last_ekf_t: float = 0.0
        self.last_odom_t: float = 0.0

        # User-zeroed manual origin frame
        self.origin_x: float = 0.0
        self.origin_y: float = 0.0
        self.origin_yaw: float = 0.0

        # Obstacle / ToF guard state
        self.tof_guard_enabled: bool = True
        self.tof_guard_dist_m: float = 0.35
        self.tof_guard_tripped: bool = False
        self.obs_dist_m: float = float('inf')
        self.last_obs_t: float = 0.0
        self.tof_recent: deque[float] = deque(maxlen=7)

        # Safety latch
        self.estop_latched: bool = False

        # Active goal state
        self.active: bool = False
        self.phase: str = 'IDLE'
        self.status: str = 'Idle'
        self.goal_x: float = 0.0
        self.goal_y: float = 0.0
        self.goal_yaw: float = 0.0
        self.plot_goal: Optional[tuple[float, float, float]] = None
        self.match_theta: bool = True
        self.v_max: float = 0.40
        self.w_max: float = 0.90
        self.start_t: float = 0.0
        self.timeout_s: float = 25.0
        self.last_step_t: float = 0.0
        self.prev_v_cmd: float = 0.0
        self.settle_until_t: float = 0.0
        self.yaw_settled_ticks: int = 0

    def update_odom(self, x: float, y: float, yaw: float, v: float, w: float, now: float, is_ekf: bool) -> None:
        if not is_ekf and self.last_ekf_t > 0.0 and (now - self.last_ekf_t) < 0.5:
            return
        self.x = float(x)
        self.y = float(y)
        self.yaw = _wrap_angle(float(yaw))
        self.v = float(v)
        self.w = float(w)
        if is_ekf:
            self.last_ekf_t = now
        self.last_odom_t = now

    def update_obstacle(self, dist_m: float, now: float) -> None:
        self.obs_dist_m = float(dist_m)
        self.last_obs_t = now

    def update_tof_raw(self, range_m: float) -> None:
        r = float(range_m)
        self.tof_recent.append(r if (math.isfinite(r) and r > 0.05) else float('inf'))

    def set_estop(self, active: bool) -> None:
        self.estop_latched = bool(active)
        if self.estop_latched and self.active:
            self.cancel('E-STOP active')

    def set_tof_guard(self, enabled: bool, dist_m: float = 0.35) -> None:
        self.tof_guard_enabled = bool(enabled)
        self.tof_guard_dist_m = max(0.10, min(1.20, float(dist_m)))
        if not enabled:
            self.tof_guard_tripped = False

    def zero_origin(self) -> None:
        self.origin_x = self.x
        self.origin_y = self.y
        self.origin_yaw = self.yaw

    def manual_pose(self) -> tuple[float, float, float]:
        dx = self.x - self.origin_x
        dy = self.y - self.origin_y
        c, s = math.cos(-self.origin_yaw), math.sin(-self.origin_yaw)
        mx = dx * c - dy * s
        my = dx * s + dy * c
        myaw = _wrap_angle(self.yaw - self.origin_yaw)
        return mx, my, myaw

    def tof_blocked(self, now: float) -> tuple[bool, float]:
        if not self.tof_guard_enabled:
            return False, float('inf')
        thresh = self.tof_guard_dist_m
        if self.last_obs_t > 0.0 and (now - self.last_obs_t) < 0.5:
            if math.isfinite(self.obs_dist_m) and 0.05 < self.obs_dist_m <= thresh:
                return True, self.obs_dist_m
            return False, float('inf')
        if len(self.tof_recent) >= 5:
            hits = [d for d in self.tof_recent if math.isfinite(d) and 0.05 < d <= thresh]
            if len(hits) >= 5:
                hits.sort()
                return True, hits[len(hits) // 2]
        return False, float('inf')

    def start_goal(
        self,
        x_m: float,
        y_m: float,
        theta_deg: float,
        match_theta: bool,
        relative: bool,
        v_max: float,
        w_max: float,
        now: float,
    ) -> tuple[bool, str]:
        if self.estop_latched:
            return False, 'Release E-STOP first!'
        if self.last_odom_t <= 0.0 or (now - self.last_odom_t) > self.odom_timeout_s:
            return False, 'No live EKF/wheel odometry yet!'

        theta_rad = math.radians(float(theta_deg))
        if relative:
            c, s = math.cos(self.yaw), math.sin(self.yaw)
            gx = self.x + float(x_m) * c - float(y_m) * s
            gy = self.y + float(x_m) * s + float(y_m) * c
            gyaw = _wrap_angle(self.yaw + theta_rad)
        else:
            co, so = math.cos(self.origin_yaw), math.sin(self.origin_yaw)
            gx = self.origin_x + float(x_m) * co - float(y_m) * so
            gy = self.origin_y + float(x_m) * so + float(y_m) * co
            gyaw = _wrap_angle(self.origin_yaw + theta_rad)

        # Store goal expressed in the manual-origin frame for GUI display
        dx_o = gx - self.origin_x
        dy_o = gy - self.origin_y
        c_inv, s_inv = math.cos(-self.origin_yaw), math.sin(-self.origin_yaw)
        pgx = dx_o * c_inv - dy_o * s_inv
        pgy = dx_o * s_inv + dy_o * c_inv
        pgyaw = _wrap_angle(gyaw - self.origin_yaw)

        dist = math.hypot(gx - self.x, gy - self.y)
        self.goal_x = gx
        self.goal_y = gy
        self.goal_yaw = gyaw
        self.plot_goal = (pgx, pgy, pgyaw)
        self.match_theta = bool(match_theta)
        self.v_max = max(0.12, min(0.74, float(v_max)))
        self.w_max = clamp_goto_turn_rate(w_max)
        self.start_t = now
        self.last_step_t = now
        self.timeout_s = max(25.0, (dist / max(0.15, self.v_max)) * 2.5 + 15.0)
        self.prev_v_cmd = 0.0
        self.settle_until_t = 0.0
        self.yaw_settled_ticks = 0
        self.tof_guard_tripped = False

        if dist <= self.pos_tol_m:
            if self.match_theta:
                self.phase = 'FINAL_YAW'
            else:
                self.active = False
                self.phase = 'IDLE'
                self.status = 'Already at goal'
                self.plot_goal = None
                return True, 'Already within 4 cm of goal.'
        else:
            alpha = _wrap_angle(math.atan2(gy - self.y, gx - self.x) - self.yaw)
            self.phase = 'ALIGN' if abs(alpha) > self.align_enter_rad else 'DRIVE'

        self.active = True
        self.status = f'{self.phase} (d={dist:.2f}m)'
        mode_lbl = 'rel' if relative else 'origin'
        return True, (
            f'On-Pi Goal: ({x_m:.2f}, {y_m:+.2f}) m, θ={theta_deg:+.0f}° '
            f'[{mode_lbl}, match_θ={self.match_theta}]'
        )

    def cancel(self, reason: str = 'Cancelled') -> None:
        self.active = False
        self.phase = 'IDLE'
        self.status = str(reason)
        self.plot_goal = None
        self.prev_v_cmd = 0.0
        self.yaw_settled_ticks = 0

    def step(self, now: float) -> tuple[float, float, bool]:
        """Advance controller by one tick. Returns (v_cmd, w_cmd, is_still_active)."""
        if not self.active:
            return 0.0, 0.0, False

        dt = max(0.01, min(0.20, now - self.last_step_t)) if self.last_step_t > 0.0 else 0.05
        self.last_step_t = now

        if self.estop_latched:
            self.cancel('E-STOP active')
            return 0.0, 0.0, False

        if (now - self.start_t) > self.timeout_s:
            self.cancel(f'Timeout ({self.timeout_s:.0f}s)')
            return 0.0, 0.0, False

        if self.last_odom_t > 0.0 and (now - self.last_odom_t) > self.odom_timeout_s:
            self.cancel('Odom stale — stopped!')
            return 0.0, 0.0, False

        dx = self.goal_x - self.x
        dy = self.goal_y - self.y
        dist = math.hypot(dx, dy)
        v_max = self.v_max
        w_max = self.w_max

        def _turn_cmd(err_rad: float, min_breakaway: float = 0.42) -> float:
            w = max(-w_max, min(w_max, 1.8 * err_rad))
            if abs(err_rad) > math.radians(4.0) and abs(w) < min_breakaway:
                w = math.copysign(min(w_max, min_breakaway), err_rad)
            return w

        if self.phase in ('ALIGN', 'DRIVE'):
            if dist <= self.pos_tol_m:
                self.prev_v_cmd = 0.0
                if self.match_theta:
                    self.phase = 'SETTLE'
                    self.settle_until_t = now + self.settle_pause_s
                    self.status = 'SETTLE before θ turn'
                    return 0.0, 0.0, True
                self.cancel('Reached (x, y)!')
                return 0.0, 0.0, False

            alpha = _wrap_angle(math.atan2(dy, dx) - self.yaw)
            if self.phase == 'ALIGN':
                self.prev_v_cmd = 0.0
                if abs(alpha) <= self.align_exit_rad:
                    self.phase = 'DRIVE'
                else:
                    self.status = f'ALIGN ({math.degrees(alpha):+.0f}° | d={dist:.2f}m)'
                    return 0.0, _turn_cmd(alpha), True

            if self.phase == 'DRIVE':
                blocked, b_dist = self.tof_blocked(now)
                if blocked:
                    self.tof_guard_tripped = True
                    self.cancel(f'ToF STOP ({b_dist:.2f}m)')
                    return 0.0, 0.0, False
                if abs(alpha) > self.realign_rad and dist > 0.12:
                    self.phase = 'ALIGN'
                    self.prev_v_cmd = 0.0
                    self.status = f'ALIGN ({math.degrees(alpha):+.0f}° | d={dist:.2f}m)'
                    return 0.0, _turn_cmd(alpha), True
                v_des = max(0.12, min(v_max, 0.95 * dist)) * max(0.25, math.cos(alpha))
                # Ramp up smoothly to prevent wheel slip at launch; allow instant deceleration
                max_up = self.prev_v_cmd + self.accel_limit_m_s2 * dt
                v_cmd = min(v_des, max_up) if v_des > self.prev_v_cmd else v_des
                self.prev_v_cmd = v_cmd
                w_cmd = max(-w_max, min(w_max, 2.0 * alpha))
                self.status = f'DRIVE (d={dist:.2f}m | {math.degrees(alpha):+.0f}°)'
                return v_cmd, w_cmd, True

        if self.phase == 'SETTLE':
            if now < self.settle_until_t:
                return 0.0, 0.0, True
            self.phase = 'FINAL_YAW'
            self.yaw_settled_ticks = 0

        if self.phase == 'FINAL_YAW':
            yaw_err = _wrap_angle(self.goal_yaw - self.yaw)
            if abs(yaw_err) <= self.yaw_tol_rad:
                self.yaw_settled_ticks += 1
                if self.yaw_settled_ticks >= 2:
                    self.cancel('Reached (x, y, θ)!')
                    return 0.0, 0.0, False
                self.status = f'FINAL θ ({math.degrees(yaw_err):+.1f}°)'
                return 0.0, 0.0, True
            self.yaw_settled_ticks = 0
            self.status = f'FINAL θ ({math.degrees(yaw_err):+.0f}°)'
            return 0.0, _turn_cmd(yaw_err), True

        self.cancel('Idle')
        return 0.0, 0.0, False


class GoToPoseNode(Node):
    """ROS 2 wrapper for GoToPoseController (persistent server or --oneshot CLI runner)."""

    def __init__(self, oneshot_cfg: Optional[dict] = None) -> None:
        super().__init__('goto_pose_node')
        self.ctrl = GoToPoseController()
        self._goal_id = None
        self.oneshot_cfg = oneshot_cfg
        self._oneshot_started = False
        self._oneshot_done = False
        self._oneshot_settle_until: Optional[float] = None
        self._oneshot_start_wait = time.monotonic()
        self._last_log_t = 0.0
        self._was_active = False
        self._brake_ticks = 0

        qos_best = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        qos_rel = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.status_pub = self.create_publisher(String, '/manual/goto_status', qos_best)

        self.create_subscription(Odometry, '/odometry/filtered', self._ekf_cb, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/wheel/odom_raw', self._wheel_cb, qos_profile_sensor_data)
        self.create_subscription(ObstacleState, '/perception/obstacle_state', self._obs_cb, qos_best)
        self.create_subscription(Range, '/tof/range', self._tof_cb, qos_profile_sensor_data)
        self.create_subscription(Bool, '/estop', self._estop_cb, qos_rel)
        self.create_subscription(String, '/manual/goto_cmd', self._cmd_cb, qos_rel)

        self.create_timer(0.05, self._tick_20hz)
        self.create_timer(0.10, self._publish_status)
        self.get_logger().info('[goto_pose] On-Pi Go-To Pose server ready (listening on /manual/goto_cmd)')

    def _ekf_cb(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        tw = msg.twist.twist
        self.ctrl.update_odom(
            p.x, p.y, _quat_to_yaw(q.x, q.y, q.z, q.w),
            tw.linear.x, tw.angular.z, time.monotonic(), is_ekf=True,
        )

    def _wheel_cb(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        tw = msg.twist.twist
        self.ctrl.update_odom(
            p.x, p.y, _quat_to_yaw(q.x, q.y, q.z, q.w),
            tw.linear.x, tw.angular.z, time.monotonic(), is_ekf=False,
        )

    def _obs_cb(self, msg: ObstacleState) -> None:
        self.ctrl.update_obstacle(float(msg.dist_m), time.monotonic())

    def _tof_cb(self, msg: Range) -> None:
        self.ctrl.update_tof_raw(float(msg.range))

    def _estop_cb(self, msg: Bool) -> None:
        was = self.ctrl.active
        self.ctrl.set_estop(bool(msg.data))
        if was and not self.ctrl.active:
            self._brake_ticks = 3
            self.get_logger().warning('[goto_pose] Stopped due to /estop')
            self._publish_status()

    def _cmd_cb(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except Exception as exc:
            self.get_logger().warning(f'[goto_pose] Invalid JSON command: {exc}')
            return
        cmd = str(data.get('cmd', '')).strip().lower()
        now = time.monotonic()

        if cmd == 'zero_origin':
            self.ctrl.zero_origin()
            self.get_logger().info('[goto_pose] Zeroed local manual origin to (0, 0, 0 deg)')
            self._publish_status()
            return

        if cmd == 'set_turn_limit':
            # A delayed edit must never affect a subsequent goal or a CLI run.
            if self.ctrl.active and self._goal_id and data.get('goal_id') == self._goal_id:
                rate = data.get('w_max')
                if isinstance(rate, (int, float)) and math.isfinite(rate):
                    self.ctrl.w_max = clamp_goto_turn_rate(rate)
                    self._publish_status()
            return

        if cmd == 'set_tof_guard':
            self.ctrl.set_tof_guard(bool(data.get('enabled', True)), float(data.get('dist_m', 0.35)))
            self._publish_status()
            return

        if cmd == 'cancel':
            reason = str(data.get('reason', 'Cancelled'))
            was = self.ctrl.active
            self.ctrl.cancel(reason)
            if was:
                self._brake_ticks = 3
                self.get_logger().info(f'[goto_pose] {reason}')
            self._publish_status()
            return

        if cmd == 'go':
            if 'tof_guard' in data:
                self.ctrl.set_tof_guard(
                    bool(data.get('tof_guard', True)),
                    float(data.get('tof_dist_m', self.ctrl.tof_guard_dist_m)),
                )
            ok, text = self.ctrl.start_goal(
                x_m=float(data.get('x', 0.0)),
                y_m=float(data.get('y', 0.0)),
                theta_deg=float(data.get('theta_deg', 0.0)),
                match_theta=bool(data.get('match_theta', True)),
                relative=bool(data.get('relative', True)),
                v_max=float(data.get('v_max', 0.40)),
                w_max=float(data.get('w_max', 0.90)),
                now=now,
            )
            if ok:
                self._goal_id = data.get('goal_id')
            self._last_log_t = now
            self.get_logger().info(f'[goto_pose] {"START" if ok else "REJECT"}: {text}')
            self._publish_status()

    def _publish_status(self) -> None:
        now = time.monotonic()
        mx, my, myaw = self.ctrl.manual_pose()
        ekf_active = self.ctrl.last_ekf_t > 0.0 and (now - self.ctrl.last_ekf_t) < 0.6
        payload = {
            'active': self.ctrl.active,
            'w_max': self.ctrl.w_max,
            'phase': self.ctrl.phase,
            'status': self.ctrl.status,
            'x': round(mx, 4),
            'y': round(my, 4),
            'yaw_rad': round(myaw, 5),
            'yaw_deg': round(math.degrees(myaw), 2),
            'v': round(self.ctrl.v, 3),
            'w': round(self.ctrl.w, 3),
            'tof_tripped': self.ctrl.tof_guard_tripped,
            'ekf_active': ekf_active,
            'goal': list(self.ctrl.plot_goal) if self.ctrl.plot_goal is not None else None,
        }
        msg = String()
        msg.data = json.dumps(payload, separators=(',', ':'))
        self.status_pub.publish(msg)

    def _tick_20hz(self) -> None:
        now = time.monotonic()

        # Optional CLI --oneshot launcher
        if self.oneshot_cfg is not None:
            if not self._oneshot_started:
                has_ekf = self.ctrl.last_ekf_t > 0.0 and (now - self.ctrl.last_ekf_t) < 0.6
                has_obs = self.ctrl.last_obs_t > 0.0 and (now - self.ctrl.last_obs_t) < 1.0
                waited = now - self._oneshot_start_wait
                if has_ekf and (has_obs or waited > 3.0) and waited >= 0.6:
                    self.ctrl.zero_origin()
                    self.ctrl.set_tof_guard(
                        bool(self.oneshot_cfg['tof_guard']),
                        float(self.oneshot_cfg['tof_dist_m']),
                    )
                    ok, text = self.ctrl.start_goal(
                        x_m=float(self.oneshot_cfg['x']),
                        y_m=float(self.oneshot_cfg['y']),
                        theta_deg=float(self.oneshot_cfg['theta_deg']),
                        match_theta=bool(self.oneshot_cfg['match_theta']),
                        relative=True,
                        v_max=float(self.oneshot_cfg['v_max']),
                        w_max=float(self.oneshot_cfg['w_max']),
                        now=now,
                    )
                    self._oneshot_started = True
                    self._last_log_t = now
                    print(
                        f'ONESHOT READY in {waited:.1f}s | ekf={has_ekf} obs={has_obs} '
                        f'w0={self.ctrl.w:+.4f} obs_d={self.ctrl.obs_dist_m:.2f}m',
                        flush=True,
                    )
                    print(f'START: {ok} {text}', flush=True)
                    if not ok:
                        self._oneshot_done = True
                elif waited > 15.0:
                    print('ERROR: Timed out waiting for local EKF on Pi!', flush=True)
                    self._oneshot_done = True
                return

            if self._oneshot_settle_until is not None:
                if self._brake_ticks > 0:
                    self.cmd_vel_pub.publish(Twist())
                    self._brake_ticks -= 1
                if now >= self._oneshot_settle_until:
                    mx, my, myaw = self.ctrl.manual_pose()
                    print(
                        f'FINAL SETTLED POSE: X={mx:+.3f}m, Y={my:+.3f}m, '
                        f'theta={math.degrees(myaw):+.1f}deg | status={self.ctrl.status}',
                        flush=True,
                    )
                    self._oneshot_done = True
                return

        if self.ctrl.active:
            v_cmd, w_cmd, still_active = self.ctrl.step(now)
            tw = Twist()
            tw.linear.x = float(v_cmd)
            tw.angular.z = float(w_cmd)
            self.cmd_vel_pub.publish(tw)
            self._was_active = True

            if (now - self._last_log_t) >= 0.5 or not still_active:
                mx, my, myaw = self.ctrl.manual_pose()
                elapsed = now - self.ctrl.start_t
                obs_str = f'{self.ctrl.obs_dist_m:.2f}m' if math.isfinite(self.ctrl.obs_dist_m) else 'Clear'
                line = (
                    f'[{elapsed:5.2f}s] Pose=({mx:+.3f}m, {my:+.3f}m, {math.degrees(myaw):+6.1f}deg) '
                    f'v={self.ctrl.v:+.2f} w={self.ctrl.w:+.2f} Obs={obs_str} | {self.ctrl.status}'
                )
                if self.oneshot_cfg is not None:
                    print(line, flush=True)
                else:
                    self.get_logger().info(f'[goto_pose] {line}')
                self._last_log_t = now

            if not still_active:
                self._brake_ticks = 3
                self._was_active = False
                self._publish_status()
                if self.oneshot_cfg is not None:
                    self._oneshot_settle_until = now + 0.8
        elif self._brake_ticks > 0:
            self.cmd_vel_pub.publish(Twist())
            self._brake_ticks -= 1
        elif self._was_active:
            self.cmd_vel_pub.publish(Twist())
            self._was_active = False


def main(args=None) -> None:
    raw_args = remove_ros_args(args=sys.argv if args is None else args)[1:]
    parser = argparse.ArgumentParser(description='On-Pi Go-To-(x, y, theta) pose controller node.')
    parser.add_argument('--oneshot', action='store_true', help='Execute one goal on Pi and exit.')
    parser.add_argument('--goal-x', type=float, default=0.0)
    parser.add_argument('--goal-y', type=float, default=0.0)
    parser.add_argument('--goal-theta-deg', type=float, default=0.0)
    parser.add_argument('--no-match-theta', action='store_true')
    parser.add_argument('--v-max', type=float, default=0.50)
    parser.add_argument('--w-max', type=float, default=0.90)
    parser.add_argument('--tof-dist', type=float, default=0.35)
    parser.add_argument('--no-tof-guard', action='store_true')
    parsed = parser.parse_args(raw_args)

    oneshot_cfg = None
    if parsed.oneshot:
        oneshot_cfg = {
            'x': parsed.goal_x,
            'y': parsed.goal_y,
            'theta_deg': parsed.goal_theta_deg,
            'match_theta': not parsed.no_match_theta,
            'v_max': parsed.v_max,
            'w_max': parsed.w_max,
            'tof_dist_m': parsed.tof_dist,
            'tof_guard': not parsed.no_tof_guard,
        }

    rclpy.init(args=args)
    node = GoToPoseNode(oneshot_cfg=oneshot_cfg)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)
            if node._oneshot_done:
                break
    except (KeyboardInterrupt, ExternalShutdownException, RCLError):
        pass
    finally:
        try:
            for _ in range(3):
                node.cmd_vel_pub.publish(Twist())
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
