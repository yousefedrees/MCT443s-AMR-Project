"""4WD MCT443s AMR Digital Twin State & Corridor-Anchored Pose Tracker.

Converts raw ROS 2 telemetry (from `doomsday_pi_agent.py` or `demo.py`) into clean,
drift-free 3D digital-twin snapshots for the Avengers: Doomsday Three.js viewport,
live telemetry HUD, measuring ruler, scorecard, and Doctor Doom laser elimination events.

Coordinate convention (matches amr_robot & run_gui.py):
  +X : Forward down the 10 m track (0.0 -> target_distance_m)
  +Y : Left
       - Task 1 (single lane): center y = 0.00 m, width = 0.40 m
       - Task 2 (two lanes):   Right lane (+1) center y = -0.20 m
                               Left  lane (-1) center y = +0.20 m
  yaw: Counter-clockwise (+CCW) in radians
"""

from __future__ import annotations

from collections import deque
import math
import time
from typing import Any, Optional

LANE_WIDTH_M = 0.40
TRACK_DEFAULT_M = 10.02
TOF_FRONT_OFFSET_M = 0.1925
TOF_MAP_MIN_M = 0.06
TOF_MAP_MAX_M = 0.92  # Stay well below VL53L0X ~1.15 m floor-reflection cone


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def _finite(v: Any) -> Optional[float]:
    try:
        x = float(v)
        return x if math.isfinite(x) else None
    except (TypeError, ValueError):
        return None


def _lane_center_y(lane: int, two_lanes: bool) -> float:
    if not two_lanes:
        return 0.0
    if lane == 1:
        return -LANE_WIDTH_M * 0.5  # Right lane (-0.20 m)
    if lane == -1:
        return +LANE_WIDTH_M * 0.5  # Left lane (+0.20 m)
    return 0.0


class WallMap:
    """Glitch-filtered spatially-hashed 2D ToF wall accumulator for Manual Drive."""

    def __init__(self, cell_m: float = 0.06, max_points: int = 400) -> None:
        self.cell_m = cell_m
        self.max_points = max_points
        self.grid: dict[tuple[int, int], list[float]] = {}
        self.version = 0

    def clear(self) -> None:
        self.grid.clear()
        self.version += 1

    def update(self, mx: float, my: float, myaw: float, dist_m: Optional[float]) -> None:
        ux, uy = math.cos(myaw), math.sin(myaw)
        sx = mx + TOF_FRONT_OFFSET_M * ux
        sy = my + TOF_FRONT_OFFSET_M * uy
        has_hit = dist_m is not None and (TOF_MAP_MIN_M < dist_m < TOF_MAP_MAX_M)
        clear_limit = (dist_m - 0.14) if has_hit else 0.90

        # Ray-clear stale/phantom hits along the clear central beam core
        if clear_limit > 0.10 and self.grid:
            to_del = []
            for key, pt in self.grid.items():
                dx, dy = pt[0] - sx, pt[1] - sy
                along = dx * ux + dy * uy
                if 0.08 < along < clear_limit:
                    perp = abs(-dx * uy + dy * ux)
                    if perp < 0.06:
                        pt[2] -= 1.0
                        if pt[2] <= 0.0:
                            to_del.append(key)
            if to_del:
                for k in to_del:
                    self.grid.pop(k, None)
                self.version += 1

        if not has_hit:
            return
        wx = sx + dist_m * ux
        wy = sy + dist_m * uy
        key = (int(math.floor(wx / self.cell_m)), int(math.floor(wy / self.cell_m)))
        pt = self.grid.get(key)
        if pt is not None:
            pt[0] += 0.25 * (wx - pt[0])
            pt[1] += 0.25 * (wy - pt[1])
            pt[2] = min(15.0, pt[2] + 1.0)
        else:
            self.grid[key] = [wx, wy, 1.0]
            if len(self.grid) > self.max_points:
                self.grid.pop(next(iter(self.grid)), None)
            self.version += 1

    def points_list(self) -> list[list[float]]:
        # Require >= 4 consistent filtered hits to reject VL53L0X floor/IR ghosts
        return [[round(p[0], 3), round(p[1], 3)] for p in self.grid.values() if p[2] >= 4.0]


class DigitalTwin:
    """Fuses incoming Pi/Demo telemetry into a crisp 3D + HUD state dict."""

    def __init__(self) -> None:
        self.task: int = 2
        self.mode: str = 'fast'
        self.target_distance_m: float = TRACK_DEFAULT_M
        self.configured_lane: int = 0  # 0=Auto, +1=Right, -1=Left
        self.v_cruise: float = 0.80
        self.v_switch: float = 0.65
        self.det_dist_m: float = 1.20
        self.clr_dist_m: float = 1.40

        self.proc_kind: str = 'idle'  # idle | race | camera | manual
        self.running: bool = False
        self.estop: bool = False
        self.manual_armed: bool = False

        self.wall_map = WallMap()
        self.laser_seq: int = 0  # Monotonic across runs so every re-run triggers 3D laser + audio!
        self.reset_run()

    def configure(self, cfg: dict[str, Any]) -> None:
        self.task = int(cfg.get('task', self.task))
        self.mode = str(cfg.get('mode', self.mode))
        self.target_distance_m = float(cfg.get('target_distance_m', self.target_distance_m))
        self.configured_lane = int(cfg.get('active_lane', self.configured_lane))
        self.v_cruise = float(cfg.get('v_cruise', self.v_cruise))
        self.v_switch = float(cfg.get('v_switch', self.v_switch))
        self.det_dist_m = float(cfg.get('obstacle_detect_dist_m', self.det_dist_m))
        self.clr_dist_m = float(cfg.get('obstacle_clear_dist_m', self.clr_dist_m))

    def reset_run(self) -> None:
        two_lanes = self.task == 2
        init_lane = self.configured_lane if self.configured_lane in (-1, 1) else (1 if two_lanes else 1)

        self.state: str = 'IDLE'
        self.active_lane: int = init_lane if self.configured_lane != 0 else 0
        self.detected_lane: int = 0
        self.start_lane: Optional[int] = None

        self.ekf_x: float = 0.0
        self.ekf_y: float = 0.0
        self.ekf_yaw: float = 0.0
        self.ekf_v: float = 0.0
        self.ekf_w: float = 0.0
        self._prev_ekf_xy: Optional[tuple[float, float]] = None
        self._corridor_yaw: Optional[float] = None
        self._origin_x: float = 0.0
        self._origin_y: float = 0.0
        self._origin_yaw: float = 0.0
        self._plot_lane_init: bool = False

        self.plot_x: float = 0.0
        self.plot_y: float = _lane_center_y(init_lane, two_lanes)
        self.plot_yaw: float = 0.0

        self.e_y: float = 0.0
        self.e_psi: float = 0.0
        self.conf: float = 0.0
        self.tof_m: Optional[float] = None
        self.obs_det: bool = False
        self.obs_dist: Optional[float] = None

        self.move_start_wall: Optional[float] = None
        self.finish_wall: Optional[float] = None
        self.run_finished_reported: bool = False
        self.switch_count: int = 0
        self.min_tof_switch: Optional[float] = None
        self.ey_sq_sum: float = 0.0
        self.ey_count: int = 0
        self.max_abs_ey: float = 0.0

        self.goto_status: str = 'Idle'
        self.goto_active: bool = False
        self.goto_goal: Optional[list[float]] = None

        self.trail: deque[list[float]] = deque(maxlen=900)
        self.wall_map.clear()

        # Pre-seed standard Task 2 obstacles at 4.0 m & 8.0 m ONLY outside Manual Drive mode
        self.obstacles: list[dict[str, Any]] = []
        if two_lanes and self.proc_kind != 'manual':
            first_lane = init_lane if init_lane in (-1, 1) else 1
            second_lane = -first_lane
            self.obstacles = [
                {
                    'id': 'obs_1',
                    'slot': 0,
                    'x': 4.0,
                    'y': _lane_center_y(first_lane, True),
                    'lane': first_lane,
                    'status': 'alive',  # alive | targeted | vaporized
                    'detected_at': None,
                },
                {
                    'id': 'obs_2',
                    'slot': 1,
                    'x': 8.0,
                    'y': _lane_center_y(second_lane, True),
                    'lane': second_lane,
                    'status': 'alive',
                    'detected_at': None,
                },
            ]
        self.laser_event: Optional[dict[str, Any]] = None
        self.last_rx_wall: float = 0.0

    def zero_manual_origin(self) -> None:
        self._origin_x = self.ekf_x
        self._origin_y = self.ekf_y
        self._origin_yaw = self.ekf_yaw
        self.plot_x = 0.0
        self.plot_y = 0.0
        self.plot_yaw = 0.0
        self._corridor_yaw = self.ekf_yaw
        self.trail.clear()
        self.wall_map.clear()

    def _realign_obstacles_to_start_lane(self, start_lane: int) -> None:
        if self.task != 2 or start_lane not in (-1, 1):
            return
        if len(self.obstacles) >= 2 and self.obstacles[0]['status'] == 'alive':
            self.obstacles[0]['lane'] = start_lane
            self.obstacles[0]['y'] = _lane_center_y(start_lane, True)
            self.obstacles[1]['lane'] = -start_lane
            self.obstacles[1]['y'] = _lane_center_y(-start_lane, True)

    def trigger_laser_at(self, obs_id: Optional[str] = None, ox: Optional[float] = None, oy: Optional[float] = None) -> dict[str, Any]:
        """Emit a Doctor Doom laser firing event targeting an obstacle (or point ahead)."""
        target = None
        if obs_id is not None:
            for ob in self.obstacles:
                if ob['id'] == obs_id:
                    target = ob
                    break
        if target is None and ox is not None and oy is not None:
            # Find nearest alive obstacle within 1.8 m, or create an ad-hoc obstacle marker
            best = None
            best_d = 1.8
            for ob in self.obstacles:
                if ob['status'] == 'alive':
                    d = math.hypot(ob['x'] - ox, ob['y'] - oy)
                    if d < best_d:
                        best_d = d
                        best = ob
            if best is not None:
                # Snap obstacle X to actual measured ToF position if robot detected it live
                best['x'] = round(ox, 2)
                best['y'] = round(oy, 2)
                target = best
            else:
                slot = len(self.obstacles)
                target = {
                    'id': f'obs_{slot + 1}',
                    'slot': slot,
                    'x': round(ox, 2),
                    'y': round(oy, 2),
                    'lane': 1 if oy < 0 else -1,
                    'status': 'alive',
                    'detected_at': time.time(),
                }
                self.obstacles.append(target)

        if target is not None:
            target['status'] = 'vaporized'
            target['detected_at'] = time.time()
            tx, ty, tid, slot = target['x'], target['y'], target['id'], target['slot']
        else:
            # Manual demo blast straight ahead of robot
            tx = round(self.plot_x + 1.15 * math.cos(self.plot_yaw), 2)
            ty = round(self.plot_y + 1.15 * math.sin(self.plot_yaw), 2)
            tid = 'manual_blast'
            slot = self.laser_seq

        self.laser_seq += 1
        self.laser_event = {
            'seq': self.laser_seq,
            'target_id': tid,
            'slot': slot,
            'tx': tx,
            'ty': ty,
            'at': round(time.time(), 3),
        }
        return self.laser_event

    def ingest(self, msg: dict[str, Any]) -> Optional[dict[str, Any]]:
        """Apply one `data` packet from `doomsday_pi_agent.py` or `demo.py`.

        Returns a completed run summary dict ONCE when a race reaches FINISHED.
        """
        now = time.monotonic()
        self.last_rx_wall = now
        two_lanes = self.task == 2

        if 'state' in msg:
            s = str(msg['state'])
            prev = self.state
            self.state = s
            if self.move_start_wall is None and s == 'LANE_FOLLOW':
                self.move_start_wall = now
                if self.start_lane is None and self.active_lane in (-1, 1):
                    self.start_lane = self.active_lane
                    self._realign_obstacles_to_start_lane(self.start_lane)

            if s in ('SWITCH_INITIATE', 'SWITCH_TRANSITION') and prev not in ('SWITCH_INITIATE', 'SWITCH_TRANSITION'):
                self.switch_count += 1
                dist_ahead = self.obs_dist if (self.obs_dist and 0.10 < self.obs_dist < 1.8) else (
                    self.tof_m if (self.tof_m and 0.10 < self.tof_m < 1.8) else 0.95
                )
                ox = self.plot_x + TOF_FRONT_OFFSET_M + dist_ahead
                oy = _lane_center_y(self.active_lane, two_lanes) if two_lanes else self.plot_y
                # Note: active_lane may already have flipped to target lane on SWITCH_INITIATE;
                # prefer the lane we are LEAVING (nearest alive obstacle or plot_y).
                if two_lanes:
                    oy = -0.20 if self.plot_y < 0.0 else +0.20
                self.trigger_laser_at(ox=ox, oy=oy)

            if s in ('FINISHED', 'EMERGENCY_STOP') and self.finish_wall is None and self.move_start_wall is not None:
                self.finish_wall = now

        if 'active_lane' in msg:
            val = int(msg['active_lane'])
            self.active_lane = val
            if self.start_lane is None and val in (-1, 1):
                self.start_lane = val
                self._realign_obstacles_to_start_lane(val)
            if not self._plot_lane_init and val in (-1, 1) and self.plot_x < 0.25 and self.proc_kind != 'manual':
                self.plot_y = _lane_center_y(val, two_lanes)
                self._plot_lane_init = True

        if 'detected_lane' in msg:
            self.detected_lane = int(msg['detected_lane'])

        if 'lane' in msg and isinstance(msg['lane'], dict):
            ln = msg['lane']
            ey = _finite(ln.get('e_y'))
            ep = _finite(ln.get('e_psi'))
            cf = _finite(ln.get('conf'))
            if ey is not None:
                self.e_y = ey
            if ep is not None:
                self.e_psi = ep
            if cf is not None:
                self.conf = cf
            if self.state == 'LANE_FOLLOW' and self.plot_x > 0.25 and ey is not None:
                self.ey_sq_sum += ey * ey
                self.ey_count += 1
                self.max_abs_ey = max(self.max_abs_ey, abs(ey))

        if 'obs' in msg and isinstance(msg['obs'], dict):
            ob = msg['obs']
            self.obs_det = bool(ob.get('detected', False))
            self.obs_dist = _finite(ob.get('distance'))
            if self.state in ('SWITCH_INITIATE', 'SWITCH_TRANSITION') and self.obs_dist is not None and 0.05 < self.obs_dist < 2.0:
                self.min_tof_switch = self.obs_dist if self.min_tof_switch is None else min(self.min_tof_switch, self.obs_dist)

        if 'tof' in msg:
            self.tof_m = _finite(msg['tof'])

        if 'goto' in msg and isinstance(msg['goto'], dict):
            gt = msg['goto']
            self.goto_active = bool(gt.get('active', False))
            self.goto_status = str(gt.get('status', self.goto_status))
            g = gt.get('goal')
            self.goto_goal = g if isinstance(g, list) and len(g) >= 2 else None

        if 'odom' in msg and isinstance(msg['odom'], dict):
            od = msg['odom']
            x = _finite(od.get('x'))
            y = _finite(od.get('y'))
            yaw = _finite(od.get('th'))
            v = _finite(od.get('v'))
            w = _finite(od.get('w'))
            if x is not None and y is not None and yaw is not None:
                self.ekf_x, self.ekf_y, self.ekf_yaw = x, y, yaw
                if v is not None:
                    self.ekf_v = v
                if w is not None:
                    self.ekf_w = w
                self._update_pose(x, y, yaw, self.ekf_v, self.ekf_w)

        if self.proc_kind == 'manual':
            # Use median-filtered obstacle_node range (obs_dist) to reject VL53L0X floor/IR spikes!
            self.wall_map.update(self.plot_x, self.plot_y, self.plot_yaw, self.obs_dist)

        # Report run completion once for scorecard
        if self.state in ('FINISHED', 'EMERGENCY_STOP') and self.move_start_wall is not None and not self.run_finished_reported:
            self.run_finished_reported = True
            elapsed = (self.finish_wall or now) - self.move_start_wall
            rmse_cm = math.sqrt(self.ey_sq_sum / self.ey_count) * 100.0 if self.ey_count else 0.0
            return {
                'task': self.task,
                'mode': self.mode,
                'outcome': self.state,
                'time_s': round(elapsed, 2),
                'dist_m': round(self.plot_x, 2),
                'ey_rmse_cm': round(rmse_cm, 2),
                'max_ey_cm': round(self.max_abs_ey * 100.0, 2),
                'switches': self.switch_count,
                'min_tof_m': round(self.min_tof_switch, 3) if self.min_tof_switch is not None else None,
            }
        return None

    def _update_pose(self, x: float, y: float, yaw: float, v: float, w: float) -> None:
        if self.proc_kind == 'manual':
            dx = x - self._origin_x
            dy = y - self._origin_y
            c, s = math.cos(-self._origin_yaw), math.sin(-self._origin_yaw)
            self.plot_x = dx * c - dy * s
            self.plot_y = dx * s + dy * c
            self.plot_yaw = _wrap(yaw - self._origin_yaw)
            if not self.trail or math.hypot(self.plot_x - self.trail[-1][0], self.plot_y - self.trail[-1][1]) >= 0.03:
                self.trail.append([round(self.plot_x, 3), round(self.plot_y, 3)])
            return

        if self._prev_ekf_xy is None:
            self._prev_ekf_xy = (x, y)
            if self._corridor_yaw is None:
                self._corridor_yaw = yaw
            return

        dx = x - self._prev_ekf_xy[0]
        dy = y - self._prev_ekf_xy[1]
        self._prev_ekf_xy = (x, y)
        ds = math.hypot(dx, dy)
        if ds > 0.65:
            return
        step_dir = 1.0 if (dx * math.cos(yaw) + dy * math.sin(yaw)) >= 0.0 else -1.0
        ds_signed = ds * step_dir

        if self._corridor_yaw is None:
            self._corridor_yaw = yaw

        two_lanes = self.task == 2
        st = self.state
        if st in ('LANE_FOLLOW', 'LANE_SETTLE'):
            if self.conf >= 0.40:
                meas_corridor = _wrap(yaw + self.e_psi)
                self._corridor_yaw = _wrap(self._corridor_yaw + 0.25 * _wrap(meas_corridor - self._corridor_yaw))
                self.plot_yaw = -self.e_psi
            else:
                if abs(w) < 0.18 and abs(v) > 0.20:
                    self._corridor_yaw = _wrap(self._corridor_yaw + 0.12 * _wrap(yaw - self._corridor_yaw))
                self.plot_yaw = _wrap(yaw - self._corridor_yaw)

            self.plot_x = max(0.0, self.plot_x + ds_signed * math.cos(self.plot_yaw))
            if self.active_lane in (-1, 1) or not two_lanes:
                target_y = _lane_center_y(self.active_lane, two_lanes) - (self.e_y if self.conf >= 0.40 else 0.0)
                if self.conf >= 0.40:
                    self.plot_y += 0.45 * (target_y - self.plot_y)
                else:
                    self.plot_y += ds_signed * math.sin(self.plot_yaw) + 0.14 * (target_y - self.plot_y)
            else:
                self.plot_y += ds_signed * math.sin(self.plot_yaw)
        else:
            self.plot_yaw = _wrap(yaw - self._corridor_yaw)
            self.plot_x = max(-0.5, self.plot_x + ds_signed * math.cos(self.plot_yaw))
            self.plot_y += ds_signed * math.sin(self.plot_yaw)

        self.plot_y = max(-0.65, min(0.65, self.plot_y))
        if not self.trail or math.hypot(self.plot_x - self.trail[-1][0], self.plot_y - self.trail[-1][1]) >= 0.03:
            self.trail.append([round(self.plot_x, 3), round(self.plot_y, 3)])

    def snapshot(self) -> dict[str, Any]:
        now = time.monotonic()
        elapsed = 0.0
        if self.move_start_wall is not None:
            elapsed = (self.finish_wall or now) - self.move_start_wall
        rmse_cm = math.sqrt(self.ey_sq_sum / self.ey_count) * 100.0 if self.ey_count else 0.0
        fresh = self.last_rx_wall > 0.0 and (now - self.last_rx_wall) < 2.0
        return {
            'task': self.task,
            'mode': self.mode,
            'goal': round(self.target_distance_m, 2),
            'lane_width': LANE_WIDTH_M,
            'proc_kind': self.proc_kind,
            'running': self.running,
            'estop': self.estop,
            'manual_armed': self.manual_armed,
            'live': fresh and (self.running or self.proc_kind in ('manual', 'camera')),
            'state': self.state,
            'active_lane': self.active_lane,
            'detected_lane': self.detected_lane,
            'x': round(self.plot_x, 4),
            'y': round(self.plot_y, 4),
            'th': round(self.plot_yaw, 4),
            'v': round(self.ekf_v, 3),
            'w': round(self.ekf_w, 3),
            'e_y': round(self.e_y, 4),
            'e_psi': round(self.e_psi, 4),
            'conf': round(self.conf, 2),
            'tof_m': round(self.tof_m, 3) if self.tof_m is not None else None,
            'obs_det': self.obs_det,
            'obs_dist': round(self.obs_dist, 3) if self.obs_dist is not None else None,
            'elapsed_s': round(elapsed, 2),
            'ey_rmse_cm': round(rmse_cm, 2),
            'max_ey_cm': round(self.max_abs_ey * 100.0, 2),
            'switches': self.switch_count,
            'min_tof_switch': round(self.min_tof_switch, 3) if self.min_tof_switch is not None else None,
            'goto_active': self.goto_active,
            'goto_status': self.goto_status,
            'goto_goal': self.goto_goal,
            'obstacles': self.obstacles,
            'laser_event': self.laser_event,
            'trail': list(self.trail)[-260:],
            'walls': self.wall_map.points_list() if self.proc_kind == 'manual' else [],
        }
