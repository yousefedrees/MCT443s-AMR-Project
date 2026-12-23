"""Offline Simulator (`--demo`) for the Avengers: Doomsday 3D AMR GUI.

Reproduces our exact 4WD MCT443s AMR behavior without the Raspberry Pi:
  - Task 1 (10.02 m single lane) & Task 2 (10.02 m two-lane road, 4 m & 8 m obstacles)
  - Safe (0.55/0.36 m/s) & Fast (0.80/0.65 m/s) presets + custom v_cruise/v_switch
  - Auto / Right (+1) / Left (-1) starting lane detection
  - Realistic ToF detection, S-curve lane-switch transitions, and Doctor Doom laser triggers
  - Pre-Run Camera Check with live generated BEV lane camera JPEG frames
  - Manual Drive + Gated W/A/S/D teleop (up to 3.50 rad/s!) + 3-phase Go-To Pose + virtual walls
"""

from __future__ import annotations

import base64
import math
import random
import threading
import time
from typing import Any, Callable, Optional

import cv2
import numpy as np

from .twin import LANE_WIDTH_M, TOF_FRONT_OFFSET_M


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


class DemoBackend:
    """Drop-in offline replacement for the SSH Raspberry Pi backend."""

    def __init__(self, on_message: Callable[[dict[str, Any]], None], speedup: float = 1.0) -> None:
        self._emit = on_message
        self.speedup = max(0.25, float(speedup))
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._lock = threading.Lock()

        self.proc_kind = 'idle'
        self.estop = False
        self.armed = False
        self.video_enabled = False
        self.teleop_v = 0.0
        self.teleop_w = 0.0
        self.goto_cmd: Optional[dict[str, Any]] = None

        self._mx = 0.0
        self._my = 0.0
        self._mth = 0.0
        self._ox = 0.0
        self._oy = 0.0
        self._oth = 0.0
        self._tof_guard_on = True
        self._tof_guard_m = 0.35

    def connect(self, host: str = 'demo@latveria') -> dict[str, Any]:
        self._emit({'t': 'hello', 'workspace': 'DEMO (Latverian Simulator)', 'host': host})
        self._emit({'t': 'log', 'lines': [
            '[DOOMSDAY-DEMO] Connected to simulated 4WD MCT443s AMR (r=0.042m, b=0.257m, L=0.180m).',
            '[DOOMSDAY-DEMO] Select Task 1 or Task 2, pick your Avengers obstacles, and click LAUNCH MISSION!',
        ]})
        return {'ok': True}

    def close(self) -> None:
        self.stop()

    def stop(self, kill_all: bool = False) -> dict[str, Any]:
        self._stop.set()
        if self._thread and self._thread is not threading.current_thread():
            self._thread.join(timeout=2.5)
        self._thread = None
        self.proc_kind = 'idle'
        self.armed = False
        self.teleop_v = 0.0
        self.teleop_w = 0.0
        self._emit({'t': 'proc', 'kind': 'idle', 'running': False})
        return {'ok': True}

    def set_estop(self, active: bool) -> None:
        with self._lock:
            self.estop = bool(active)
            if active:
                self.teleop_v = 0.0
                self.teleop_w = 0.0
                self.goto_cmd = None
        if active:
            self._emit({'t': 'data', 'state': 'EMERGENCY_STOP'})
            self._emit({'t': 'log', 'lines': ['[E-STOP] Latched — motors halted!']})
        else:
            self._emit({'t': 'log', 'lines': ['[E-STOP] Released.']})

    def set_video(self, enabled: bool) -> None:
        self.video_enabled = bool(enabled)

    def set_armed(self, armed: bool) -> None:
        with self._lock:
            self.armed = bool(armed)
            if not armed:
                self.teleop_v = 0.0
                self.teleop_w = 0.0
                self.goto_cmd = None

    def set_teleop(self, v: float, w: float) -> None:
        with self._lock:
            if self.armed and not self.estop:
                self.teleop_v = float(v)
                self.teleop_w = float(w)
                if abs(v) > 1e-3 or abs(w) > 1e-3:
                    self.goto_cmd = None

    def send_goto(self, payload: dict[str, Any]) -> None:
        cmd = payload.get('cmd')
        with self._lock:
            if cmd == 'cancel':
                self.goto_cmd = None
                self._emit({'t': 'data', 'goto': {'active': False, 'status': payload.get('reason', 'Cancelled'), 'goal': None}})
            elif cmd == 'zero_origin':
                self._ox, self._oy, self._oth = self._mx, self._my, self._mth
                self._emit({'t': 'log', 'lines': ['[Manual] Origin zeroed at current robot pose.']})
            elif cmd == 'set_tof_guard':
                self._tof_guard_on = bool(payload.get('enabled', True))
                self._tof_guard_m = float(payload.get('dist_m', 0.35))
            elif cmd == 'go':
                if not self.armed or self.estop:
                    return
                self.goto_cmd = dict(payload)

    def start_race(self, cfg: dict[str, Any]) -> dict[str, Any]:
        self.stop()
        self.estop = False
        self._stop.clear()
        self.proc_kind = 'race'
        self.video_enabled = bool(cfg.get('live_video', False))
        self._thread = threading.Thread(target=self._run_race, args=(dict(cfg),), daemon=True)
        self._thread.start()
        return {'ok': True}

    def start_camera(self, cfg: dict[str, Any]) -> dict[str, Any]:
        self.stop()
        self._stop.clear()
        self.proc_kind = 'camera'
        self.video_enabled = True
        self._thread = threading.Thread(target=self._run_camera, args=(dict(cfg),), daemon=True)
        self._thread.start()
        return {'ok': True}

    def start_manual(self, cfg: dict[str, Any]) -> dict[str, Any]:
        self.stop()
        self.estop = False
        self._stop.clear()
        self.proc_kind = 'manual'
        self._mx = self._my = self._mth = 0.0
        self._ox = self._oy = self._oth = 0.0
        self._tof_guard_m = float(cfg.get('tof_guard_m', 0.35))
        self._thread = threading.Thread(target=self._run_manual, daemon=True)
        self._thread.start()
        return {'ok': True}

    def _render_bev_frame(self, two_lanes: bool, active_lane: int, e_y: float, e_psi: float, state: str, tof_m: Optional[float]) -> str:
        """Draw a synthetic 320x240 Bird's-Eye-View camera frame matching lane_node's debug view."""
        img = np.full((240, 320, 3), (22, 28, 26), dtype=np.uint8)
        cx = 160
        px_per_m = 210.0

        # Subtle grid
        for gx in range(0, 320, 32):
            cv2.line(img, (gx, 0), (gx, 240), (32, 42, 38), 1)
        for gy in range(0, 240, 32):
            cv2.line(img, (0, gy), (320, gy), (32, 42, 38), 1)

        # Tape lines in robot frame
        if two_lanes:
            lane_c = -0.20 if active_lane == 1 else 0.20
            tape_ys = [-0.40 - lane_c, 0.0 - lane_c, +0.40 - lane_c]
        else:
            tape_ys = [-0.20, +0.20]

        for idx, ty in enumerate(tape_ys):
            y_bot = ty - e_y
            y_top = y_bot - 0.85 * math.tan(e_psi)
            x1 = int(cx - y_bot * px_per_m)
            x2 = int(cx - y_top * px_per_m)
            is_center = two_lanes and idx == 1
            col = (80, 240, 150) if is_center else (200, 235, 220)
            cv2.line(img, (x1, 240), (x2, 10), col, 5 if not is_center else 3)

        # Target centerline & robot heading arrow
        tx1 = int(cx + e_y * px_per_m)
        tx2 = int(cx + (e_y + 0.85 * math.tan(e_psi)) * px_per_m)
        cv2.line(img, (tx1, 240), (tx2, 20), (50, 255, 110), 2)
        cv2.arrowedLine(img, (cx, 230), (cx, 170), (0, 220, 255), 2, tipLength=0.25)

        cv2.putText(img, f'DOOM-BEV | {state}', (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (110, 255, 150), 1, cv2.LINE_AA)
        cv2.putText(img, f'ey={e_y*100:+.1f}cm  epsi={math.degrees(e_psi):+.1f}deg', (8, 40),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (210, 235, 220), 1, cv2.LINE_AA)
        if tof_m is not None:
            cv2.putText(img, f'ToF={tof_m:.2f}m', (220, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (90, 220, 255), 1, cv2.LINE_AA)

        ok, buf = cv2.imencode('.jpg', img, [int(cv2.IMWRITE_JPEG_QUALITY), 72])
        return base64.b64encode(buf.tobytes()).decode('ascii') if ok else ''

    def _run_camera(self, cfg: dict[str, Any]) -> None:
        two_lanes = int(cfg.get('task', 2)) == 2
        lane = int(cfg.get('active_lane', 1)) or 1
        self._emit({'t': 'proc', 'kind': 'camera', 'running': True})
        self._emit({'t': 'log', 'lines': ['[DEMO] Pre-Run Camera Check active (motors OFF). Streaming BEV preview...']})
        t0 = time.monotonic()
        while not self._stop.is_set():
            dt = time.monotonic() - t0
            ey = 0.008 * math.sin(dt * 1.4)
            ep = 0.015 * math.cos(dt * 0.9)
            self._emit({'t': 'data', 'state': 'CAMERA_CHECK', 'active_lane': lane, 'detected_lane': lane,
                        'lane': {'e_y': round(ey, 4), 'e_psi': round(ep, 4), 'conf': 0.96}})
            jpg = self._render_bev_frame(two_lanes, lane, ey, ep, 'CAMERA_CHECK', None)
            if jpg:
                self._emit({'t': 'frame', 'jpg': jpg})
            self._stop.wait(0.16)
        self._emit({'t': 'proc', 'kind': 'idle', 'running': False})

    def _run_race(self, cfg: dict[str, Any]) -> None:
        task = int(cfg.get('task', 2))
        two_lanes = task == 2
        mode = str(cfg.get('mode', 'fast'))
        target_d = float(cfg.get('target_distance_m', 10.02))
        cfg_lane = int(cfg.get('active_lane', 0 if two_lanes else 1))
        v_cruise = float(cfg.get('v_cruise', 0.80 if mode == 'fast' else 0.55))
        v_switch = float(cfg.get('v_switch', 0.65 if mode == 'fast' else 0.36))
        det_d = float(cfg.get('obstacle_detect_dist_m', 1.20 if two_lanes else 0.60))

        self._emit({'t': 'proc', 'kind': 'race', 'running': True})
        self._emit({'t': 'log', 'lines': [
            f'[DEMO] Launching real.launch.py mode:={mode} enable_lane_switch:={str(two_lanes).lower()} '
            f'target_distance_m:={target_d:.2f} v_cruise:={v_cruise:.2f} v_switch:={v_switch:.2f}',
            '[esp32_bridge] Serial OK -> 4WD skid-steer ready (r=0.042m, b=0.257m)',
            '[ekf_filter_node] IMU + 4WD encoder fusion locked',
        ]})

        start_lane = cfg_lane if cfg_lane in (-1, 1) else 1
        if cfg_lane == 0 and two_lanes:
            self._emit({'t': 'data', 'state': 'SAFE_STOP', 'active_lane': 0, 'detected_lane': 0})
            self._emit({'t': 'log', 'lines': ['[lane_node] Auto-detecting starting lane...']})
            if self._stop.wait(0.7 / self.speedup):
                return
            self._emit({'t': 'data', 'detected_lane': start_lane, 'active_lane': start_lane})
            self._emit({'t': 'log', 'lines': [f'[control_node] Auto-lane LOCKED -> {"RIGHT (+1)" if start_lane == 1 else "LEFT (-1)"}']})
        else:
            self._emit({'t': 'data', 'active_lane': start_lane, 'detected_lane': start_lane})

        if self._stop.wait(0.45 / self.speedup):
            return

        # Obstacles in Task 2: 4.0 m in start lane, 8.0 m in opposite lane
        obs_list = [(4.0, start_lane), (8.0, -start_lane)] if two_lanes else []
        obs_cleared = [False, False]

        active_lane = start_lane
        y = (-0.20 if start_lane == 1 else +0.20) if two_lanes else 0.0
        y += 0.014  # slight initial offset
        x = 0.0
        th = math.radians(1.8)
        state = 'LANE_FOLLOW'
        self._emit({'t': 'log', 'lines': ['[control_node] State -> LANE_FOLLOW (GO!)']})

        dt = 0.05
        step = 0
        t_wall0 = time.monotonic()
        last_log = 0.0
        last_vid = 0.0
        sw_t = 0.0
        sw_start_y = y
        sw_target_y = y

        while not self._stop.is_set():
            if self.estop:
                self._emit({'t': 'data', 'state': 'EMERGENCY_STOP',
                            'odom': {'x': x, 'y': y, 'th': th, 'v': 0.0, 'w': 0.0}})
                break

            step += 1
            sim_t = step * dt
            lane_center = ((-0.20 if active_lane == 1 else +0.20) if two_lanes else 0.0)

            # Virtual ToF sensor along robot forward beam
            tof_m = 2.0
            for idx, (ox, olane) in enumerate(obs_list):
                if obs_cleared[idx]:
                    continue
                oy = -0.20 if olane == 1 else +0.20
                gap = ox - (x + TOF_FRONT_OFFSET_M)
                if 0.05 < gap < 1.80 and abs(y - oy) < 0.22:
                    tof_m = min(tof_m, gap + random.gauss(0.0, 0.005))

            obs_det = two_lanes and tof_m <= det_d

            if state == 'LANE_FOLLOW':
                if obs_det:
                    # Trigger Doom laser + switch to opposite lane!
                    for idx, (ox, olane) in enumerate(obs_list):
                        if not obs_cleared[idx] and abs(ox - (x + TOF_FRONT_OFFSET_M + tof_m)) < 0.6:
                            obs_cleared[idx] = True
                    old_lane = active_lane
                    active_lane = -active_lane
                    sw_start_y = y
                    sw_target_y = -0.20 if active_lane == 1 else +0.20
                    sw_t = 0.0
                    state = 'SWITCH_TRANSITION'
                    self._emit({'t': 'log', 'lines': [
                        f'[obstacle_node] TARGET LOCKED at ToF={tof_m:.2f}m! Firing Doom Arcane Beam!',
                        f'[control_node] State -> SWITCH_TRANSITION ({"R->L" if old_lane == 1 else "L->R"}) at x={x:.2f}m',
                    ]})

            if state == 'SWITCH_TRANSITION':
                sw_dur = 1.35 if mode == 'fast' else 1.85
                sw_t += dt
                u = min(1.0, sw_t / sw_dur)
                # Smooth quintic S-curve lateral trajectory
                s_curve = u * u * u * (10.0 + u * (-15.0 + 6.0 * u))
                ds_dt = (30.0 * u * u * (1.0 - u) * (1.0 - u)) / sw_dur
                target_y = sw_start_y + (sw_target_y - sw_start_y) * s_curve
                vy_des = (sw_target_y - sw_start_y) * ds_dt
                v = v_switch
                th_des = math.atan2(vy_des, max(0.25, v))
                w = max(-2.2, min(2.2, 5.2 * _wrap(th_des - th) + 4.5 * (target_y - y)))
                if u >= 1.0:
                    state = 'LANE_SETTLE'
                    sw_t = 0.0
                    self._emit({'t': 'log', 'lines': [f'[control_node] State -> LANE_SETTLE (x={x:.2f}m)']})
            elif state == 'LANE_SETTLE':
                sw_t += dt
                ey = lane_center - y
                v = v_cruise * 0.92
                w = max(-2.0, min(2.0, 5.5 * ey - 2.6 * th))
                if sw_t >= 0.35 and abs(ey) < 0.025:
                    state = 'LANE_FOLLOW'
                    self._emit({'t': 'log', 'lines': [f'[control_node] State -> LANE_FOLLOW (settled in {"RIGHT" if active_lane == 1 else "LEFT"})']})
            else:
                # LANE_FOLLOW
                ey = lane_center - y
                v = min(v_cruise, 0.25 + 1.4 * sim_t)
                if target_d - x < 0.45:
                    v = max(0.22, v_cruise * (target_d - x) / 0.45)
                w = max(-2.0, min(2.0, 5.2 * ey - 2.5 * th + random.gauss(0.0, 0.015)))

            x += v * math.cos(th) * dt
            y += v * math.sin(th) * dt
            th = _wrap(th + w * dt)

            ey_meas = lane_center - y + random.gauss(0.0, 0.002)
            epsi_meas = -th + random.gauss(0.0, 0.003)
            conf = 0.25 if state == 'SWITCH_TRANSITION' else 0.96

            if x >= target_d:
                state = 'FINISHED'
                v = w = 0.0

            pkt = {
                't': 'data',
                'state': state,
                'active_lane': active_lane,
                'detected_lane': active_lane,
                'odom': {'x': round(x, 4), 'y': round(y, 4), 'th': round(th, 4), 'v': round(v, 3), 'w': round(w, 3)},
                'lane': {'e_y': round(ey_meas, 4), 'e_psi': round(epsi_meas, 4), 'conf': conf},
                'obs': {'detected': obs_det, 'distance': round(tof_m, 3) if tof_m < 1.9 else None},
                'tof': round(tof_m, 3) if tof_m < 1.9 else None,
            }
            self._emit(pkt)

            if self.video_enabled and (sim_t - last_vid) >= 0.18:
                last_vid = sim_t
                jpg = self._render_bev_frame(two_lanes, active_lane, ey_meas, epsi_meas, state, tof_m if tof_m < 1.9 else None)
                if jpg:
                    self._emit({'t': 'frame', 'jpg': jpg})

            if sim_t - last_log >= 1.2 or state == 'FINISHED':
                last_log = sim_t
                self._emit({'t': 'log', 'lines': [
                    f'[control_node] [{state}] s={x:5.2f}m  v={v:.2f}m/s  w={w:+.2f}rad/s  '
                    f'ey={ey_meas*100:+.1f}cm  ToF={tof_m:.2f}m'
                ]})

            if state == 'FINISHED':
                self._emit({'t': 'log', 'lines': [
                    f'[control_node] FINISHED! {x:.2f} m completed in {sim_t:.2f} s — DOOM PREVAILS!'
                ]})
                self._stop.wait(1.0)
                break

            target_wall = t_wall0 + (sim_t / self.speedup)
            self._stop.wait(max(0.0, target_wall - time.monotonic()))

        self.proc_kind = 'idle'
        self._emit({'t': 'proc', 'kind': 'idle', 'running': False})

    def _run_manual(self) -> None:
        self._emit({'t': 'proc', 'kind': 'manual', 'running': True})
        self._emit({'t': 'log', 'lines': [
            '[DEMO] Manual Bridge active! Toggle ARM to drive with W/A/S/D, arrows, D-pad, or Go-To Pose.',
        ]})
        dt = 0.05
        # Demo arena obstacles around manual area for ToF scanning
        virtual_walls = [(1.8, 0.0), (1.8, 0.3), (1.8, -0.3), (0.9, 0.9), (-1.2, 0.4)]
        while not self._stop.is_set():
            with self._lock:
                estop = self.estop
                armed = self.armed
                v, w = self.teleop_v, self.teleop_w
                gcmd = self.goto_cmd

            goto_info = {'active': False, 'status': 'Idle', 'goal': None}
            if not estop and armed and gcmd is not None:
                gx = float(gcmd.get('x', 0.0))
                gy = float(gcmd.get('y', 0.0))
                gth = math.radians(float(gcmd.get('theta_deg', 0.0)))
                match_th = bool(gcmd.get('match_theta', True))
                v_max = float(gcmd.get('v_max', 0.35))
                w_max = float(gcmd.get('w_max', 1.80))

                # Convert origin-frame goal into sim world
                co, so = math.cos(self._oth), math.sin(self._oth)
                if gcmd.get('relative'):
                    if '_abs' not in gcmd:
                        c, s = math.cos(self._mth), math.sin(self._mth)
                        gcmd['_abs'] = (self._mx + gx * c - gy * s, self._my + gx * s + gy * c, _wrap(self._mth + gth))
                    wx, wy, wth = gcmd['_abs']
                else:
                    wx = self._ox + gx * co - gy * so
                    wy = self._oy + gx * so + gy * co
                    wth = _wrap(self._oth + gth)

                dx, dy = wx - self._mx, wy - self._my
                dist = math.hypot(dx, dy)
                if dist > 0.04:
                    alpha = _wrap(math.atan2(dy, dx) - self._mth)
                    if abs(alpha) > math.radians(20.0):
                        v = 0.0
                        w = max(-w_max, min(w_max, 2.2 * alpha))
                        goto_info = {'active': True, 'status': f'ALIGN ({math.degrees(alpha):+.0f}°)', 'goal': [gx, gy]}
                    else:
                        v = max(0.14, min(v_max, 1.1 * dist)) * max(0.25, math.cos(alpha))
                        w = max(-w_max, min(w_max, 2.5 * alpha))
                        goto_info = {'active': True, 'status': f'DRIVE (d={dist:.2f}m)', 'goal': [gx, gy]}
                elif match_th and abs(_wrap(wth - self._mth)) > math.radians(4.0):
                    err = _wrap(wth - self._mth)
                    v = 0.0
                    w = max(-w_max, min(w_max, 2.2 * err))
                    goto_info = {'active': True, 'status': f'ROTATE θ ({math.degrees(err):+.0f}°)', 'goal': [gx, gy]}
                else:
                    v = w = 0.0
                    with self._lock:
                        self.goto_cmd = None
                    goto_info = {'active': False, 'status': 'Reached goal!', 'goal': None}
                    self._emit({'t': 'log', 'lines': ['[goto_pose_node] Reached target pose!']})
            elif estop or not armed:
                v = w = 0.0
            elif v > 0.0 and self._tof_guard_on:
                # Check virtual obstacle proximity before allowing forward motion
                ux0, uy0 = math.cos(self._mth), math.sin(self._mth)
                for wx, wy in virtual_walls:
                    rx, ry = wx - (self._mx + TOF_FRONT_OFFSET_M * ux0), wy - (self._my + TOF_FRONT_OFFSET_M * uy0)
                    along = rx * ux0 + ry * uy0
                    perp = abs(-rx * uy0 + ry * ux0)
                    if 0.05 < along <= self._tof_guard_m and perp < 0.20:
                        v = 0.0
                        break

            self._mx += v * math.cos(self._mth) * dt
            self._my += v * math.sin(self._mth) * dt
            self._mth = _wrap(self._mth + w * dt)

            # Virtual ToF scan
            tof_m = None
            ux, uy = math.cos(self._mth), math.sin(self._mth)
            for wx, wy in virtual_walls:
                rx, ry = wx - (self._mx + TOF_FRONT_OFFSET_M * ux), wy - (self._my + TOF_FRONT_OFFSET_M * uy)
                along = rx * ux + ry * uy
                perp = abs(-rx * uy + ry * ux)
                if 0.08 < along < 1.15 and perp < 0.20:
                    tof_m = along if tof_m is None else min(tof_m, along)

            self._emit({
                't': 'data',
                'state': 'EMERGENCY_STOP' if estop else ('MANUAL_ARMED' if armed else 'MANUAL_IDLE'),
                'odom': {'x': round(self._mx, 4), 'y': round(self._my, 4), 'th': round(self._mth, 4),
                         'v': round(v, 3), 'w': round(w, 3)},
                'tof': round(tof_m, 3) if tof_m is not None else None,
                'obs': {'detected': tof_m is not None and tof_m <= self._tof_guard_m,
                        'distance': round(tof_m, 3) if tof_m is not None else None},
                'goto': goto_info,
            })
            self._stop.wait(dt)

        self.proc_kind = 'idle'
        self._emit({'t': 'proc', 'kind': 'idle', 'running': False})
