"""Task 1 & Task 2 Closed-Loop Motion Control Node.

Task 1 (enable_lane_switch=False):
    50 Hz Stanley-inspired lateral & heading lane-following controller with
    multi-layer EKF/sensor safety monitors and immediate obstacle emergency stop.

Task 2 (enable_lane_switch=True):
    Extends Task 1 with an autonomous sensor-triggered lane-switching FSM:
        LANE_FOLLOW -> SWITCH_INITIATE -> SWITCH_TRANSITION -> LANE_SETTLE -> LANE_FOLLOW
    plus EMERGENCY_STOP, SAFE_STOP, WAIT_SENSORS, FINISH_COAST, and FINISHED.

Subscribes:
    /perception/lane_state     (amr_interfaces/msg/LaneState)     Camera lateral/heading errors
    /odometry/filtered         (nav_msgs/msg/Odometry)            Default EKF pose/twist feedback
    /wheel/odom_raw            (nav_msgs/msg/Odometry)            Independent freshness monitor ONLY
    /imu/data_raw              (sensor_msgs/msg/Imu)              Independent freshness monitor ONLY
    /perception/obstacle_state (amr_interfaces/msg/ObstacleState) Real ToF obstacle detection

Publishes:
    /cmd_vel                   (geometry_msgs/msg/Twist)          50 Hz rate-limited velocity commands
    /task/active_lane          (std_msgs/msg/Int8)                20 Hz active lane (+1 Right, -1 Left)
    /control/state             (std_msgs/msg/String)              50 Hz FSM state diagnostic

Control Laws (ROS REP-103: +X forward, +Y left, +Z up; e_y > 0 & e_psi > 0 require +angular.z):
    Lane following (LANE_FOLLOW / LANE_SETTLE):
        omega_des = k_psi * e_psi
                    + k_w * atan2(k_e * e_y, max(v_ekf, 0.0) + k_soft)
                    - k_d_yaw * w_ekf

    Smooth lane switch (SWITCH_TRANSITION):
        u = clamp(s_sw / L_sw, 0, 1),   w(u) = 1 - (1 - u)^q
        f(u) = 0.5 * (1 - cos(pi * w(u)))
        d_ref(s) = d_0 + (d_target - d_0) * f(u)
        psi_ref(s) = atan(d_ref'(s)),   kappa_ref(s) = d_ref''(s) / (1 + d_ref'(s)^2)^(3/2)
        omega_des = v_ekf * kappa_ref
                    + k_psi_sw * (psi_ref - psi_est)
                    + k_w_sw * atan2(k_e_sw * (d_ref - d_est), max(v_ekf, 0.0) + k_soft)
                    - k_d_yaw_sw * w_ekf
"""

from enum import Enum
import math
from typing import Optional

import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Int8, String

from amr_interfaces.msg import LaneState, ObstacleState


def _quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _is_finite(*vals: float) -> bool:
    return all(math.isfinite(v) for v in vals)


def _norm_topic(topic: str) -> str:
    cleaned = topic.strip()
    while '//' in cleaned:
        cleaned = cleaned.replace('//', '/')
    if cleaned and not cleaned.startswith('/'):
        cleaned = '/' + cleaned
    if len(cleaned) > 1 and cleaned.endswith('/'):
        cleaned = cleaned.rstrip('/')
    return cleaned


def validate_odom_covariance(
    vx_cov: float,
    wz_cov: float,
    using_ekf: bool,
    max_ekf_vx_cov: float,
    max_ekf_wz_cov: float,
    max_raw_vx_cov: float,
    max_raw_wz_cov: float,
) -> Optional[str]:
    """Validate odometry twist covariance with separate bounds for EKF vs. raw wheel odometry.

    Returns None when covariance is acceptable, or a descriptive fault string otherwise.
    """
    if not _is_finite(vx_cov, wz_cov):
        return 'odometry covariance contains NaN/Inf'
    if vx_cov < 0.0 or wz_cov < 0.0:
        return f'odometry covariance negative (vx={vx_cov:.4f}, wz={wz_cov:.4f})'
    if using_ekf:
        if vx_cov > max_ekf_vx_cov:
            return f'EKF vx covariance too high ({vx_cov:.4f} > {max_ekf_vx_cov:.4f})'
        if wz_cov > max_ekf_wz_cov:
            return f'EKF wz covariance too high ({wz_cov:.4f} > {max_ekf_wz_cov:.4f})'
    else:
        if vx_cov > max_raw_vx_cov:
            return f'raw odom vx covariance too high ({vx_cov:.4f} > {max_raw_vx_cov:.4f})'
        if wz_cov > max_raw_wz_cov:
            return f'raw odom wz covariance too high ({wz_cov:.4f} > {max_raw_wz_cov:.4f})'
    return None


def compute_adaptive_switch_plan(
    obs_dist_m: float,
    v_switch_max: float,
    switch_length_nom: float,
    v_switch_min: float = 0.22,
    switch_length_min: float = 1.05,
    d_full_speed_m: float = 1.15,
    d_tight_m: float = 0.58,
) -> tuple[float, float]:
    """Choose the fastest collision-free (v_switch, switch_length) from live ToF distance.

    Calibrated from 2D rigid-body swept-footprint geometry of the 38.0 x 29.5 cm 4WD robot
    against a worst-case 40 cm full-lane obstacle (including ~0.35 s Hiwonder actuation lag):
      - obs_dist_m >= d_full_speed_m : full race speed (v_switch_max, switch_length_nom)
      - d_tight_m < obs_dist_m < d_full_speed_m : scales down v_switch & tightens L_sw
        proportionally so the robot decelerates harder into a sharper arc and clears the box.
      - obs_dist_m <= d_tight_m : tightest avoidance plan (v_switch_min, switch_length_min).
    """
    if not math.isfinite(obs_dist_m) or obs_dist_m >= d_full_speed_m:
        return float(v_switch_max), float(switch_length_nom)
    ratio = max(0.0, min(1.0, (obs_dist_m - d_tight_m) / max(1e-3, d_full_speed_m - d_tight_m)))
    v_lo = min(float(v_switch_min), float(v_switch_max))
    l_lo = min(float(switch_length_min), float(switch_length_nom))
    v_eff = v_lo + ratio * (float(v_switch_max) - v_lo)
    l_eff = l_lo + ratio * (float(switch_length_nom) - l_lo)
    return v_eff, l_eff


class ControlState(Enum):
    WAIT_SENSORS = 'WAIT_SENSORS'
    LANE_FOLLOW = 'LANE_FOLLOW'
    SWITCH_INITIATE = 'SWITCH_INITIATE'
    SWITCH_TRANSITION = 'SWITCH_TRANSITION'
    LANE_SETTLE = 'LANE_SETTLE'
    FINISH_COAST = 'FINISH_COAST'
    FINISHED = 'FINISHED'
    SAFE_STOP = 'SAFE_STOP'
    EMERGENCY_STOP = 'EMERGENCY_STOP'


class ControlNode(Node):
    """50 Hz Task 1 & Task 2 Stanley-inspired controller with sensor-triggered lane-switching FSM."""

    def __init__(self, **kwargs) -> None:
        super().__init__('control_node', **kwargs)

        self._declare_parameters()
        self._load_parameters()

        # Sensor state storage (timestamps in node clock seconds, respects use_sim_time)
        self._lane_msg: Optional[LaneState] = None
        self._lane_rx_s: Optional[float] = None
        self._lane_valid_ever: bool = False
        self._last_good_conf_s: Optional[float] = None

        self._odom_msg: Optional[Odometry] = None
        self._odom_rx_s: Optional[float] = None
        self._odom_valid: bool = False

        self._raw_odom_rx_s: Optional[float] = None
        self._raw_odom_valid: bool = False
        self._raw_imu_rx_s: Optional[float] = None
        self._raw_imu_valid: bool = False

        self._obs_msg: Optional[ObstacleState] = None
        self._obs_rx_s: Optional[float] = None

        # Filtered EKF state & progress tracking
        self._ekf_x: float = 0.0
        self._ekf_y: float = 0.0
        self._ekf_v: float = 0.0
        self._ekf_w: float = 0.0
        self._ekf_yaw: float = 0.0
        self._ekf_vx_cov: float = 0.0
        self._ekf_wz_cov: float = 0.0

        self._s_traveled: float = 0.0
        self._last_loop_s: Optional[float] = None
        self._coast_heading_ref: Optional[float] = None
        self._finish_heading_ref: Optional[float] = None
        self._finish_stopped: bool = False

        # Task 2 lane-switching maneuver state
        self._switch_dir: float = 1.0          # +1.0 for R->L (+Y), -1.0 for L->R (-Y)
        self._switch_init_t: float = 0.0
        self._switch_start_t: float = 0.0
        self._switch_start_x: float = 0.0
        self._switch_start_y: float = 0.0
        self._switch_lane_yaw: float = 0.0
        self._switch_d0: float = 0.0
        self._switch_target_d: float = 0.0
        self._switch_last_good_cam_t: float = 0.0
        self._switch_count: int = 0
        self._active_v_switch: float = self.v_switch
        self._active_switch_length_m: float = self.switch_length_m

        self._settle_start_s: float = 0.0
        self._settle_start_t: float = 0.0

        # Task 2 startup auto-lane detection state (active when active_lane == 0 and enable_lane_switch)
        self._auto_lane_candidate: int = 0
        self._auto_lane_vote_count: int = 0
        self._auto_lane_wait_start_s: Optional[float] = None

        # Latched stop for unrecoverable faults / E-stop (prevents automatic restart after E-stop)
        self._latched_stop: Optional[tuple[ControlState, str]] = None
        self._sw_estop_latched: bool = False

        # Command output state (for acceleration / deceleration slew-rate limiting)
        self._cmd_v: float = 0.0
        self._cmd_w: float = 0.0
        self._state: ControlState = ControlState.WAIT_SENSORS
        self._fault_reason: str = 'waiting for initial sensor messages'
        self._last_logged_state: Optional[str] = None
        self._conflict_check_counter: int = 0
        self._cmd_vel_conflict: bool = False

        # Subscriptions
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self.create_subscription(LaneState, self.lane_topic, self._lane_cb, sensor_qos)
        self.create_subscription(Odometry, self.odom_topic, self._odom_cb, sensor_qos)
        self.create_subscription(Odometry, self.raw_odom_topic, self._raw_odom_cb, sensor_qos)
        self.create_subscription(Imu, self.raw_imu_topic, self._raw_imu_cb, sensor_qos)
        self.create_subscription(ObstacleState, self.obstacle_topic, self._obstacle_cb, sensor_qos)
        self.create_subscription(Int8, '/perception/detected_lane', self._detected_lane_cb, 10)
        self.create_subscription(Bool, '/estop', self._estop_cb, 10)

        # Publishers
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.active_lane_pub = self.create_publisher(Int8, '/task/active_lane', 10)
        self.state_pub = self.create_publisher(String, '/control/state', 10)

        # Timers (node clock -> simulation time when use_sim_time:=true)
        self.create_timer(1.0 / self.control_rate_hz, self._control_loop)
        self.create_timer(1.0 / self.active_lane_rate_hz, self._publish_active_lane)

        self.get_logger().info(
            f'control_node started (mode={self.mode}, enable_lane_switch={self.enable_lane_switch}, '
            f'rate={self.control_rate_hz:.0f} Hz, v_cruise={self.v_cruise:.2f} m/s, '
            f'v_switch={self.v_switch:.2f} m/s, odom_topic={self.odom_topic}, '
            f'using_ekf_odom={self._using_ekf_odom}, '
            f'k_psi={self.k_psi:.2f}, k_e={self.k_e:.2f}, k_w={self.k_w:.2f}, '
            f'k_soft={self.k_soft:.2f}, k_d_yaw={self.k_d_yaw:.2f}).'
        )

    # ------------------------------------------------------------------
    # Parameters
    # ------------------------------------------------------------------
    def _declare_parameters(self) -> None:
        self.declare_parameter('mode', 'safe')
        self.declare_parameter('control_rate_hz', 50.0)
        self.declare_parameter('active_lane_rate_hz', 20.0)
        self.declare_parameter('active_lane', 1)
        self.declare_parameter('auto_lane_votes', 5)
        self.declare_parameter('auto_lane_timeout_s', 4.0)
        self.declare_parameter('enable_lane_switch', False)

        self.declare_parameter('odom_topic', '/odometry/filtered')
        self.declare_parameter('use_ekf', True)
        self.declare_parameter('raw_odom_topic', '/wheel/odom_raw')
        self.declare_parameter('raw_imu_topic', '/imu/data_raw')
        self.declare_parameter('lane_topic', '/perception/lane_state')
        self.declare_parameter('obstacle_topic', '/perception/obstacle_state')

        self.declare_parameter('target_distance_m', 10.0)
        self.declare_parameter('finish_stop_tol_m', 0.02)
        self.declare_parameter('finish_coast_zone_m', 0.65)
        self.declare_parameter('finish_decel_m_s2', 1.0)
        self.declare_parameter('brake_after_target', True)

        self.declare_parameter('v_cruise', 0.35)
        self.declare_parameter('v_min', 0.08)
        self.declare_parameter('v_switch', 0.25)
        self.declare_parameter('v_cruise_override', -1.0)
        self.declare_parameter('v_switch_override', -1.0)
        self.declare_parameter('speed_scale_ey', 5.0)
        self.declare_parameter('speed_scale_epsi', 1.5)

        self.declare_parameter('k_psi', 1.6)
        self.declare_parameter('k_e', 2.0)
        self.declare_parameter('k_w', 1.0)
        self.declare_parameter('k_soft', 0.15)
        self.declare_parameter('k_d_yaw', 0.15)
        self.declare_parameter('k_psi_coast', 1.8)

        self.declare_parameter('max_lin_accel', 1.0)
        self.declare_parameter('max_lin_decel', 1.5)
        self.declare_parameter('max_ang_accel', 2.5)
        self.declare_parameter('max_ang_vel', 1.2)

        self.declare_parameter('min_confidence', 0.30)
        self.declare_parameter('confidence_grace_s', 0.25)
        self.declare_parameter('lane_timeout_s', 0.30)
        self.declare_parameter('odom_timeout_s', 0.25)
        self.declare_parameter('raw_odom_timeout_s', 0.25)
        self.declare_parameter('raw_imu_timeout_s', 0.25)
        self.declare_parameter('obstacle_timeout_s', 0.50)
        self.declare_parameter('require_obstacle_topic', True)
        self.declare_parameter('obstacle_stop_dist_m', 0.35)
        self.declare_parameter('max_ekf_vx_cov', 0.02)
        self.declare_parameter('max_ekf_wz_cov', 0.02)
        self.declare_parameter('max_raw_odom_vx_cov', 0.10)
        self.declare_parameter('max_raw_odom_wz_cov', 0.25)
        self.declare_parameter('check_cmd_vel_conflicts', True)
        self.declare_parameter('latch_emergency_stop', True)

        # Task 2 lane-switching parameters (inactive when enable_lane_switch=False)
        self.declare_parameter('lane_width_m', 0.40)
        self.declare_parameter('switch_length_m', 1.40)
        self.declare_parameter('adaptive_switch_plan', True)
        self.declare_parameter('switch_v_min_mps', 0.22)
        self.declare_parameter('switch_length_min_m', 1.05)
        self.declare_parameter('switch_full_speed_dist_m', 1.15)
        self.declare_parameter('switch_tight_dist_m', 0.58)
        self.declare_parameter('switch_profile_skew', 1.45)
        self.declare_parameter('switch_initiate_hold_s', 0.06)
        self.declare_parameter('switch_ff_scale', 1.0)
        self.declare_parameter('switch_lead_s', 0.09)
        self.declare_parameter('k_psi_switch', 3.0)
        self.declare_parameter('k_e_switch', 3.0)
        self.declare_parameter('k_w_switch', 2.2)
        self.declare_parameter('k_d_yaw_switch', 0.12)
        self.declare_parameter('switch_blend_start_u', 0.70)
        self.declare_parameter('switch_blend_min_conf', 0.45)
        self.declare_parameter('switch_cam_agree_m', 0.12)
        self.declare_parameter('switch_complete_min_conf', 0.45)
        self.declare_parameter('switch_complete_ey_tol', 0.08)
        self.declare_parameter('switch_complete_epsi_tol', 0.18)
        self.declare_parameter('switch_lane_loss_timeout_s', 1.20)
        self.declare_parameter('max_switch_time_s', 16.0)
        self.declare_parameter('max_switch_overshoot_m', 0.55)
        self.declare_parameter('hard_estop_dist_m', 0.38)
        self.declare_parameter('target_lane_check_lat_m', 0.18)
        self.declare_parameter('target_lane_blocked_dist_m', 0.75)
        self.declare_parameter('min_switch_remaining_dist_m', 0.80)
        self.declare_parameter('settle_dist_m', 0.40)
        self.declare_parameter('settle_min_time_s', 0.50)
        self.declare_parameter('max_settle_time_s', 8.0)
        self.declare_parameter('settle_ey_tol', 0.035)
        self.declare_parameter('settle_epsi_tol', 0.07)

    def _load_parameters(self) -> None:
        p = lambda name: self.get_parameter(name).value
        self.mode = str(p('mode'))
        self.control_rate_hz = max(10.0, float(p('control_rate_hz')))
        self.active_lane_rate_hz = max(5.0, float(p('active_lane_rate_hz')))
        self.enable_lane_switch = bool(p('enable_lane_switch'))
        raw_active_lane = int(p('active_lane'))
        if raw_active_lane == 0 and self.enable_lane_switch:
            self.active_lane = 0
            self._auto_lane_pending = True
        else:
            self.active_lane = 1 if raw_active_lane >= 0 else -1
            self._auto_lane_pending = False
        self.auto_lane_votes = max(1, int(p('auto_lane_votes')))
        self.auto_lane_timeout_s = max(0.5, float(p('auto_lane_timeout_s')))

        self.odom_topic = str(p('odom_topic'))
        self.use_ekf = bool(p('use_ekf'))
        self.raw_odom_topic = str(p('raw_odom_topic'))
        self._using_ekf_odom = (
            self.use_ekf and (_norm_topic(self.odom_topic) != _norm_topic(self.raw_odom_topic))
        )
        self.raw_imu_topic = str(p('raw_imu_topic'))
        self.lane_topic = str(p('lane_topic'))
        self.obstacle_topic = str(p('obstacle_topic'))

        self.target_distance_m = float(p('target_distance_m'))
        self.finish_stop_tol_m = float(p('finish_stop_tol_m'))
        self.finish_coast_zone_m = float(p('finish_coast_zone_m'))
        self.finish_decel_m_s2 = max(0.1, float(p('finish_decel_m_s2')))
        self.brake_after_target = bool(p('brake_after_target'))

        self.v_cruise = max(0.0, float(p('v_cruise')))
        v_cr_ov = float(p('v_cruise_override'))
        if v_cr_ov > 0.0:
            self.v_cruise = v_cr_ov
        self.v_min = max(0.0, min(self.v_cruise, float(p('v_min'))))
        self.v_switch = max(0.05, float(p('v_switch')))
        v_sw_ov = float(p('v_switch_override'))
        if v_sw_ov > 0.0:
            self.v_switch = max(0.05, v_sw_ov)
        self.speed_scale_ey = max(0.0, float(p('speed_scale_ey')))
        self.speed_scale_epsi = max(0.0, float(p('speed_scale_epsi')))

        self.k_psi = float(p('k_psi'))
        self.k_e = float(p('k_e'))
        self.k_w = float(p('k_w'))
        self.k_soft = max(1e-3, float(p('k_soft')))
        self.k_d_yaw = max(0.0, float(p('k_d_yaw')))
        self.k_psi_coast = max(0.0, float(p('k_psi_coast')))

        self.max_lin_accel = max(0.05, float(p('max_lin_accel')))
        self.max_lin_decel = max(0.05, float(p('max_lin_decel')))
        self.max_ang_accel = max(0.1, float(p('max_ang_accel')))
        self.max_ang_vel = max(0.1, float(p('max_ang_vel')))

        self.min_confidence = float(p('min_confidence'))
        self.confidence_grace_s = max(0.0, float(p('confidence_grace_s')))
        self.lane_timeout_s = max(0.05, float(p('lane_timeout_s')))
        self.odom_timeout_s = max(0.05, float(p('odom_timeout_s')))
        self.raw_odom_timeout_s = max(0.05, float(p('raw_odom_timeout_s')))
        self.raw_imu_timeout_s = max(0.05, float(p('raw_imu_timeout_s')))
        self.obstacle_timeout_s = max(0.05, float(p('obstacle_timeout_s')))
        self.require_obstacle_topic = bool(p('require_obstacle_topic'))
        self.obstacle_stop_dist_m = float(p('obstacle_stop_dist_m'))
        self.max_ekf_vx_cov = float(p('max_ekf_vx_cov'))
        self.max_ekf_wz_cov = float(p('max_ekf_wz_cov'))
        self.max_raw_odom_vx_cov = float(p('max_raw_odom_vx_cov'))
        self.max_raw_odom_wz_cov = float(p('max_raw_odom_wz_cov'))
        self.check_cmd_vel_conflicts = bool(p('check_cmd_vel_conflicts'))
        self.latch_emergency_stop = bool(p('latch_emergency_stop'))

        # Task 2 lane-switching parameters
        self.lane_width_m = max(0.20, float(p('lane_width_m')))
        self.switch_length_m = max(0.60, float(p('switch_length_m')))
        self.adaptive_switch_plan = bool(p('adaptive_switch_plan'))
        self.switch_v_min_mps = max(0.12, float(p('switch_v_min_mps')))
        self.switch_length_min_m = max(0.60, float(p('switch_length_min_m')))
        self.switch_full_speed_dist_m = max(0.60, float(p('switch_full_speed_dist_m')))
        self.switch_tight_dist_m = max(0.30, min(self.switch_full_speed_dist_m - 0.10, float(p('switch_tight_dist_m'))))
        self.switch_profile_skew = max(1.0, float(p('switch_profile_skew')))
        self.switch_initiate_hold_s = max(0.0, float(p('switch_initiate_hold_s')))
        self.switch_ff_scale = max(0.5, float(p('switch_ff_scale')))
        self.switch_lead_s = max(0.0, min(0.50, float(p('switch_lead_s'))))
        self.k_psi_switch = float(p('k_psi_switch'))
        self.k_e_switch = float(p('k_e_switch'))
        self.k_w_switch = float(p('k_w_switch'))
        self.k_d_yaw_switch = max(0.0, float(p('k_d_yaw_switch')))
        self.switch_blend_start_u = max(0.3, min(0.95, float(p('switch_blend_start_u'))))
        self.switch_blend_min_conf = float(p('switch_blend_min_conf'))
        self.switch_cam_agree_m = max(0.03, float(p('switch_cam_agree_m')))
        self.switch_complete_min_conf = float(p('switch_complete_min_conf'))
        self.switch_complete_ey_tol = max(0.02, float(p('switch_complete_ey_tol')))
        self.switch_complete_epsi_tol = max(0.05, float(p('switch_complete_epsi_tol')))
        self.switch_lane_loss_timeout_s = max(0.10, float(p('switch_lane_loss_timeout_s')))
        self.max_switch_time_s = max(0.50, float(p('max_switch_time_s')))
        self.max_switch_overshoot_m = max(0.10, float(p('max_switch_overshoot_m')))
        self.hard_estop_dist_m = max(0.0, float(p('hard_estop_dist_m')))
        self.target_lane_check_lat_m = max(0.05, float(p('target_lane_check_lat_m')))
        self.target_lane_blocked_dist_m = max(0.0, float(p('target_lane_blocked_dist_m')))
        self.min_switch_remaining_dist_m = max(0.20, float(p('min_switch_remaining_dist_m')))
        self.settle_dist_m = max(0.10, float(p('settle_dist_m')))
        self.settle_min_time_s = max(0.10, float(p('settle_min_time_s')))
        self.max_settle_time_s = max(0.50, float(p('max_settle_time_s')))
        self.settle_ey_tol = max(0.01, float(p('settle_ey_tol')))
        self.settle_epsi_tol = max(0.02, float(p('settle_epsi_tol')))

    # ------------------------------------------------------------------
    # Time & Callbacks
    # ------------------------------------------------------------------
    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _lane_cb(self, msg: LaneState) -> None:
        now_s = self._now_s()
        self._lane_msg = msg
        self._lane_rx_s = now_s
        if (
            _is_finite(msg.e_y, msg.e_psi, msg.confidence)
            and msg.confidence >= self.min_confidence
        ):
            self._lane_valid_ever = True
            self._last_good_conf_s = now_s

    def _odom_cb(self, msg: Odometry) -> None:
        now_s = self._now_s()
        self._odom_msg = msg
        self._odom_rx_s = now_s
        pos = msg.pose.pose.position
        q = msg.pose.pose.orientation
        tw = msg.twist.twist
        self._odom_valid = _is_finite(pos.x, pos.y, tw.linear.x, tw.angular.z, q.x, q.y, q.z, q.w)
        if self._odom_valid:
            self._ekf_x = float(pos.x)
            self._ekf_y = float(pos.y)
            self._ekf_v = float(tw.linear.x)
            self._ekf_w = float(tw.angular.z)
            self._ekf_yaw = _quat_to_yaw(q.x, q.y, q.z, q.w)
            self._ekf_vx_cov = float(msg.twist.covariance[0])
            self._ekf_wz_cov = float(msg.twist.covariance[35])

    def _raw_odom_cb(self, msg: Odometry) -> None:
        # Independent freshness/validity monitor ONLY (never used as fallback state)
        tw = msg.twist.twist
        self._raw_odom_valid = _is_finite(tw.linear.x, tw.angular.z)
        self._raw_odom_rx_s = self._now_s()

    def _raw_imu_cb(self, msg: Imu) -> None:
        # Independent freshness/validity monitor ONLY (never used as fallback state)
        g = msg.angular_velocity
        self._raw_imu_valid = _is_finite(g.x, g.y, g.z)
        self._raw_imu_rx_s = self._now_s()

    def _obstacle_cb(self, msg: ObstacleState) -> None:
        self._obs_msg = msg
        self._obs_rx_s = self._now_s()

    def _detected_lane_cb(self, msg: Int8) -> None:
        if not self._auto_lane_pending:
            return
        val = int(msg.data)
        if val in (-1, 1):
            if val == self._auto_lane_candidate:
                self._auto_lane_vote_count += 1
            else:
                self._auto_lane_candidate = val
                self._auto_lane_vote_count = 1
            if self._auto_lane_vote_count >= self.auto_lane_votes:
                self.active_lane = val
                self._auto_lane_pending = False
                self._publish_active_lane()
                self.get_logger().info(
                    f'Auto-detected starting lane: {"RIGHT (+1)" if val > 0 else "LEFT (-1)"} '
                    f'({self._auto_lane_vote_count} consecutive votes).'
                )
        else:
            self._auto_lane_vote_count = 0

    def _estop_cb(self, msg: Bool) -> None:
        if msg.data:
            self._sw_estop_latched = True
            self._latched_stop = (ControlState.EMERGENCY_STOP, 'external /estop asserted TRUE')
            self._set_state(ControlState.EMERGENCY_STOP, 'external /estop asserted TRUE')
            self._publish_cmd(0.0, 0.0)

    def _publish_active_lane(self) -> None:
        lane_msg = Int8()
        lane_msg.data = self.active_lane
        self.active_lane_pub.publish(lane_msg)

    # ------------------------------------------------------------------
    # Safety Checks
    # ------------------------------------------------------------------
    def _check_safety(self, now_s: float) -> tuple[Optional[ControlState], str]:
        # 0. Competing /cmd_vel publisher check (sampled at ~2 Hz)
        if self.check_cmd_vel_conflicts:
            self._conflict_check_counter += 1
            if self._conflict_check_counter >= int(max(1, self.control_rate_hz // 2)):
                self._conflict_check_counter = 0
                pub_count = self.count_publishers('/cmd_vel')
                self._cmd_vel_conflict = pub_count > 1
            if self._cmd_vel_conflict:
                return ControlState.EMERGENCY_STOP, 'competing /cmd_vel publisher detected'

        # 1. Startup wait until all required streams have arrived at least once
        if self._odom_rx_s is None or self._raw_odom_rx_s is None or self._raw_imu_rx_s is None:
            return ControlState.WAIT_SENSORS, 'waiting for odometry and IMU streams'
        if self._lane_rx_s is None:
            return ControlState.WAIT_SENSORS, 'waiting for /perception/lane_state'
        if self.require_obstacle_topic and self._obs_rx_s is None:
            return ControlState.WAIT_SENSORS, 'waiting for /perception/obstacle_state'
        if self._auto_lane_pending:
            if self._auto_lane_wait_start_s is None:
                self._auto_lane_wait_start_s = now_s
            if (now_s - self._auto_lane_wait_start_s) > self.auto_lane_timeout_s:
                return (
                    ControlState.SAFE_STOP,
                    f'auto-detect starting lane timed out ({self.auto_lane_timeout_s:.1f}s; need 3 tapes visible)',
                )
            return ControlState.WAIT_SENSORS, 'auto-detecting starting lane (R/L) from 3-tape BEV'

        # 2. Obstacle stream freshness & emergency stop
        if self._obs_msg is not None and self._obs_rx_s is not None:
            if self.require_obstacle_topic and (now_s - self._obs_rx_s) > self.obstacle_timeout_s:
                return ControlState.SAFE_STOP, f'obstacle_state stale ({now_s - self._obs_rx_s:.2f}s)'
            if not self.enable_lane_switch:
                # Task 1 behavior: immediate emergency stop on any obstacle detection
                if self._obs_msg.detected:
                    return ControlState.EMERGENCY_STOP, f'obstacle detected at {self._obs_msg.dist_m:.2f} m'
                if math.isfinite(self._obs_msg.dist_m) and 0.01 < self._obs_msg.dist_m < self.obstacle_stop_dist_m:
                    return (
                        ControlState.EMERGENCY_STOP,
                        f'obstacle distance {self._obs_msg.dist_m:.2f} m < {self.obstacle_stop_dist_m:.2f} m',
                    )
            else:
                # Task 2 optional hard collision stop (set hard_estop_dist_m <= 0.0 to allow tight grazing passes)
                if (
                    self.hard_estop_dist_m > 0.0
                    and math.isfinite(self._obs_msg.dist_m)
                    and 0.01 < self._obs_msg.dist_m < self.hard_estop_dist_m
                ):
                    return (
                        ControlState.EMERGENCY_STOP,
                        f'hard collision stop: obstacle at {self._obs_msg.dist_m:.2f} m < {self.hard_estop_dist_m:.2f} m',
                    )

        # 3. Odometry freshness, validity, and mode-aware covariance monitor (NO silent fallback)
        if (now_s - self._odom_rx_s) > self.odom_timeout_s:
            return ControlState.SAFE_STOP, f'{self.odom_topic} stale ({now_s - self._odom_rx_s:.2f}s)'
        if not self._odom_valid or not _is_finite(
            self._ekf_x, self._ekf_y, self._ekf_v, self._ekf_w, self._ekf_yaw,
            self._ekf_vx_cov, self._ekf_wz_cov,
        ):
            return ControlState.SAFE_STOP, f'{self.odom_topic} contains NaN/Inf'
        cov_fault = validate_odom_covariance(
            vx_cov=self._ekf_vx_cov,
            wz_cov=self._ekf_wz_cov,
            using_ekf=self._using_ekf_odom,
            max_ekf_vx_cov=self.max_ekf_vx_cov,
            max_ekf_wz_cov=self.max_ekf_wz_cov,
            max_raw_vx_cov=self.max_raw_odom_vx_cov,
            max_raw_wz_cov=self.max_raw_odom_wz_cov,
        )
        if cov_fault is not None:
            return ControlState.SAFE_STOP, cov_fault

        # 4. Independent raw IMU & raw wheel odometry freshness monitors
        if (now_s - self._raw_odom_rx_s) > self.raw_odom_timeout_s or not self._raw_odom_valid:
            return ControlState.SAFE_STOP, f'raw wheel odom stale/invalid ({now_s - self._raw_odom_rx_s:.2f}s)'
        if (now_s - self._raw_imu_rx_s) > self.raw_imu_timeout_s or not self._raw_imu_valid:
            return ControlState.SAFE_STOP, f'raw IMU stale/invalid ({now_s - self._raw_imu_rx_s:.2f}s)'

        # 5. Lane perception freshness & validity
        if (now_s - self._lane_rx_s) > self.lane_timeout_s:
            return ControlState.SAFE_STOP, f'lane_state stale ({now_s - self._lane_rx_s:.2f}s)'
        if not _is_finite(self._lane_msg.e_y, self._lane_msg.e_psi, self._lane_msg.confidence):
            return ControlState.SAFE_STOP, 'lane_state contains NaN/Inf'

        return None, ''

    # ------------------------------------------------------------------
    # Smooth Front-Overhang-Aware S-Curve Reference for Lane Switching
    # ------------------------------------------------------------------
    def _eval_switch_profile(self, u: float) -> tuple[float, float, float]:
        """Evaluate skewed cosine S-curve f(u), f'(u), f''(u) for u in [0, 1].

        w(u) = 1 - (1 - u)^q (q >= 1.0): shifts lateral progress earlier and flattens
        heading early near u -> 1 so the +0.190 m front bumper stays clear of outer tape.
        """
        u_c = max(0.0, min(1.0, u))
        q = self.switch_profile_skew
        om = max(0.0, 1.0 - u_c)
        w = 1.0 - (om ** q)
        if om > 1e-9:
            dw = q * (om ** (q - 1.0))
            d2w = -q * (q - 1.0) * (om ** (q - 2.0)) if q > 1.0 else 0.0
        else:
            dw = 0.0
            d2w = 0.0
        s_pw = math.sin(math.pi * w)
        c_pw = math.cos(math.pi * w)
        f = 0.5 * (1.0 - c_pw)
        df = 0.5 * math.pi * s_pw * dw
        d2f = 0.5 * (math.pi ** 2) * c_pw * (dw * dw) + 0.5 * math.pi * s_pw * d2w
        return f, df, d2f

    def _in_maneuver_state(self) -> bool:
        return self._state in (
            ControlState.SWITCH_INITIATE,
            ControlState.SWITCH_TRANSITION,
            ControlState.LANE_SETTLE,
        )

    def _begin_switch_initiate(self, now_s: float, e_y: float, e_psi: float, conf: float) -> None:
        self._switch_dir = 1.0 if self.active_lane >= 0 else -1.0
        prev_lane = self.active_lane
        self.active_lane = -1 if self.active_lane >= 0 else 1
        self._publish_active_lane()

        if conf >= self.min_confidence:
            self._switch_lane_yaw = _wrap_angle(self._ekf_yaw + e_psi)
            self._switch_d0 = max(-0.08, min(0.08, -e_y * math.cos(e_psi)))
        elif self._coast_heading_ref is not None:
            self._switch_lane_yaw = self._coast_heading_ref
            self._switch_d0 = 0.0
        else:
            self._switch_lane_yaw = self._ekf_yaw
            self._switch_d0 = 0.0

        self._switch_target_d = self._switch_dir * self.lane_width_m
        self._switch_start_x = self._ekf_x
        self._switch_start_y = self._ekf_y
        self._switch_init_t = now_s
        self._switch_start_t = now_s
        self._switch_last_good_cam_t = now_s
        self._switch_count += 1

        # Adaptive distance-aware switch planning: automatically pick fastest collision-free (v_sw, L_sw)
        obs_d = float(self._obs_msg.dist_m) if self._obs_msg is not None else float('nan')
        if self.adaptive_switch_plan and math.isfinite(obs_d):
            self._active_v_switch, self._active_switch_length_m = compute_adaptive_switch_plan(
                obs_dist_m=obs_d,
                v_switch_max=min(self.v_switch, self.v_cruise),
                switch_length_nom=self.switch_length_m,
                v_switch_min=self.switch_v_min_mps,
                switch_length_min=self.switch_length_min_m,
                d_full_speed_m=self.switch_full_speed_dist_m,
                d_tight_m=self.switch_tight_dist_m,
            )
        else:
            self._active_v_switch = min(self.v_switch, self.v_cruise)
            self._active_switch_length_m = self.switch_length_m

        dist_str = f'{obs_d:.2f} m' if math.isfinite(obs_d) else 'n/a'
        self._set_state(
            ControlState.SWITCH_INITIATE,
            f'#{self._switch_count} lane {prev_lane:+d}->{self.active_lane:+d} '
            f'(obs={dist_str} -> adaptive v_sw={self._active_v_switch:.2f}m/s, L_sw={self._active_switch_length_m:.2f}m)',
        )

    def _compute_stanley_cmd(self, e_y: float, e_psi: float, v_cap: float) -> tuple[float, float]:
        # Error-scaled longitudinal speed target (small noise deadband avoids cruise speed drag;
        # steering itself has NO deadband for sub-millimeter tracking accuracy)
        ey_excess = max(0.0, abs(e_y) - 0.005)
        epsi_excess = max(0.0, abs(e_psi) - 0.015)
        v_err_scaled = self.v_cruise / (
            1.0 + self.speed_scale_ey * ey_excess + self.speed_scale_epsi * epsi_excess
        )
        v_target = min(max(self.v_min, v_err_scaled), v_cap)

        v_eff = max(self._ekf_v, 0.0)
        stanley_term = math.atan2(self.k_e * e_y, v_eff + self.k_soft)
        w_target = self.k_psi * e_psi + self.k_w * stanley_term - self.k_d_yaw * self._ekf_w
        return v_target, w_target

    # ------------------------------------------------------------------
    # Control Loop (50 Hz)
    # ------------------------------------------------------------------
    def _slew_limit(self, v_target: float, w_target: float, dt: float) -> tuple[float, float]:
        dv = v_target - self._cmd_v
        max_up = self.max_lin_accel * dt
        max_dn = self.max_lin_decel * dt
        if dv > max_up:
            v_next = self._cmd_v + max_up
        elif dv < -max_dn:
            v_next = self._cmd_v - max_dn
        else:
            v_next = v_target
        v_next = max(0.0, min(self.v_cruise, v_next))

        w_clamped = max(-self.max_ang_vel, min(self.max_ang_vel, w_target))
        dw = w_clamped - self._cmd_w
        max_dw = self.max_ang_accel * dt
        if dw > max_dw:
            w_next = self._cmd_w + max_dw
        elif dw < -max_dw:
            w_next = self._cmd_w - max_dw
        else:
            w_next = w_clamped
        w_next = max(-self.max_ang_vel, min(self.max_ang_vel, w_next))
        return v_next, w_next

    def _publish_cmd(self, v: float, w: float) -> None:
        self._cmd_v = float(v)
        self._cmd_w = float(w)
        msg = Twist()
        msg.linear.x = self._cmd_v
        msg.angular.z = self._cmd_w
        self.cmd_pub.publish(msg)

        st = String()
        st.data = self._state.value
        self.state_pub.publish(st)

    def _set_state(self, state: ControlState, reason: str = '') -> None:
        self._state = state
        self._fault_reason = reason
        tag = f'{state.value}:{reason}'
        if tag != self._last_logged_state:
            self._last_logged_state = tag
            if state in (ControlState.EMERGENCY_STOP, ControlState.SAFE_STOP):
                self.get_logger().warn(f'State -> {state.value} ({reason})')
            else:
                self.get_logger().info(
                    f'State -> {state.value}' + (f' ({reason})' if reason else '')
                )

    def _latch_stop(self, state: ControlState, reason: str, dt: float) -> None:
        self._latched_stop = (state, reason)
        self._set_state(state, reason)
        if state == ControlState.EMERGENCY_STOP:
            self._publish_cmd(0.0, 0.0)
        else:
            v_next, w_next = self._slew_limit(0.0, 0.0, dt)
            self._publish_cmd(v_next, w_next)

    def _step_finish_brake(self, dt: float) -> None:
        """Smooth heading-held deceleration to 0 after crossing target_distance_m (prevents skid/yaw drift)."""
        if getattr(self, '_sw_estop_latched', False) or self._finish_stopped:
            self._finish_stopped = True
            self._publish_cmd(0.0, 0.0)
            return

        decel = max(0.5, min(self.max_lin_decel, self.finish_decel_m_s2))
        v_next = max(0.0, self._cmd_v - decel * dt)
        if v_next <= 0.02:
            self._finish_stopped = True
            self._publish_cmd(0.0, 0.0)
            return

        if self._finish_heading_ref is not None:
            yaw_err = _wrap_angle(self._finish_heading_ref - self._ekf_yaw)
            w_des = max(-0.8, min(0.8, self.k_psi * yaw_err - self.k_d_yaw * self._ekf_w))
        else:
            w_des = max(-0.8, min(0.8, -self.k_d_yaw * self._ekf_w))
        dw_max = self.max_ang_accel * dt
        w_next = self._cmd_w + max(-dw_max, min(dw_max, w_des - self._cmd_w))
        w_next = max(-self.max_ang_vel, min(self.max_ang_vel, w_next))
        self._publish_cmd(v_next, w_next)

    def _control_loop(self) -> None:
        now_s = self._now_s()
        if now_s <= 0.0:
            return

        if self._last_loop_s is None:
            self._last_loop_s = now_s
            return

        dt = now_s - self._last_loop_s
        if dt <= 0.0:
            return
        dt = min(dt, 0.1)  # guard against sim clock jump
        self._last_loop_s = now_s

        # Once course is finished, smoothly decelerate straight to zero and remain latched
        if self._state == ControlState.FINISHED:
            self._step_finish_brake(dt)
            return

        # Latched unrecoverable Task 2 stop (e.g., blocked target lane or switch timeout)
        if self._latched_stop is not None:
            st, reason = self._latched_stop
            self._set_state(st, reason)
            if st == ControlState.EMERGENCY_STOP:
                self._publish_cmd(0.0, 0.0)
            else:
                v_next, w_next = self._slew_limit(0.0, 0.0, dt)
                self._publish_cmd(v_next, w_next)
            return

        # Run safety checks first
        if getattr(self, '_sw_estop_latched', False):
            self._latch_stop(ControlState.EMERGENCY_STOP, 'external /estop asserted TRUE', dt)
            return

        fault_state, reason = self._check_safety(now_s)
        if fault_state is not None:
            if fault_state == ControlState.EMERGENCY_STOP and getattr(self, 'latch_emergency_stop', True):
                self._latch_stop(fault_state, reason, dt)
                return
            if self.enable_lane_switch and self._in_maneuver_state():
                self._latch_stop(fault_state, reason, dt)
                return
            self._set_state(fault_state, reason)
            if fault_state == ControlState.EMERGENCY_STOP:
                self._publish_cmd(0.0, 0.0)
            else:
                v_next, w_next = self._slew_limit(0.0, 0.0, dt)
                self._publish_cmd(v_next, w_next)
            return

        # Integrate longitudinal progress along the corridor from EKF linear velocity
        e_y = float(self._lane_msg.e_y)
        e_psi = float(self._lane_msg.e_psi)
        conf = float(self._lane_msg.confidence)
        if self._state in (ControlState.SWITCH_INITIATE, ControlState.SWITCH_TRANSITION):
            psi_corridor = _wrap_angle(self._ekf_yaw - self._switch_lane_yaw)
            cos_heading = max(0.0, math.cos(psi_corridor))
        elif conf >= self.min_confidence:
            cos_heading = max(0.0, math.cos(e_psi))
        elif self._coast_heading_ref is not None:
            cos_heading = max(0.0, math.cos(_wrap_angle(self._ekf_yaw - self._coast_heading_ref)))
        else:
            cos_heading = 1.0
        self._s_traveled += max(0.0, self._ekf_v) * cos_heading * dt

        d_rem = self.target_distance_m - self._s_traveled
        stop_thresh = 0.0 if self.brake_after_target else self.finish_stop_tol_m
        if d_rem <= stop_thresh:
            self._set_state(
                ControlState.FINISHED,
                f'reached target distance s={self._s_traveled:.3f} m',
            )
            self._finish_heading_ref = (
                self._coast_heading_ref if self._coast_heading_ref is not None else self._ekf_yaw
            )
            self._finish_stopped = (not self.brake_after_target) or (self._cmd_v <= 0.02)
            self._step_finish_brake(dt)
            return

        # Finish velocity envelope:
        #   brake_after_target=True  -> maintain full v_cruise across target_distance_m (minimum time),
        #                               then initiate braking immediately after crossing target_distance_m.
        #   brake_after_target=False -> legacy square-root pre-braking envelope to stop AT target_distance_m.
        if self.brake_after_target:
            v_finish_cap = self.v_cruise
        else:
            v_finish_cap = math.sqrt(max(0.0, 2.0 * self.finish_decel_m_s2 * d_rem))

        # ------------------------------------------------------------------
        # Task 2 Active Lane-Switch States
        # ------------------------------------------------------------------
        if self.enable_lane_switch:
            if self._state == ControlState.SWITCH_INITIATE:
                self._step_switch_initiate(now_s, dt, v_finish_cap)
                return
            if self._state == ControlState.SWITCH_TRANSITION:
                self._step_switch_transition(now_s, dt, e_y, e_psi, conf, v_finish_cap)
                return
            if self._state == ControlState.LANE_SETTLE:
                self._step_lane_settle(now_s, dt, e_y, e_psi, conf, d_rem, v_finish_cap)
                return

            # In LANE_FOLLOW (or recovering from WAIT_SENSORS): check ToF obstacle trigger
            if self._obs_msg is not None and self._obs_msg.detected:
                if d_rem < self.min_switch_remaining_dist_m or not self._lane_valid_ever:
                    self._latch_stop(
                        ControlState.EMERGENCY_STOP,
                        f'obstacle at {self._obs_msg.dist_m:.2f} m (switch infeasible, d_rem={d_rem:.2f} m)',
                        dt,
                    )
                    return
                self._begin_switch_initiate(now_s, e_y, e_psi, conf)
                self._step_switch_initiate(now_s, dt, v_finish_cap)
                return

        # ------------------------------------------------------------------
        # Standard Lane Following (Task 1 & Task 2 LANE_FOLLOW)
        # ------------------------------------------------------------------
        # Inside the final finish_coast_zone_m (~0.70 m before target), the black tapes begin
        # exiting the BEV and single-tape stubs or end-of-hall shadows can yield noisy e_y/e_psi
        # at conf=0.35-0.65. Require strong 2-tape lock (conf >= 0.70) to keep steering on camera
        # there, and once FINISH_COAST is entered, latch heading-hold all the way to FINISHED.
        in_finish_zone = self._lane_valid_ever and d_rem <= self.finish_coast_zone_m
        finish_cam_conf = max(self.min_confidence, 0.70)
        stay_on_camera = (
            self._state != ControlState.FINISH_COAST
            and conf >= (finish_cam_conf if in_finish_zone else self.min_confidence)
        )
        if stay_on_camera:
            self._set_state(ControlState.LANE_FOLLOW, f'v_cruise={self.v_cruise:.2f} m/s')
            if conf >= finish_cam_conf or self._coast_heading_ref is None:
                self._coast_heading_ref = _wrap_angle(self._ekf_yaw + e_psi)
            v_target, w_target = self._compute_stanley_cmd(e_y, e_psi, v_finish_cap)
            v_next, w_next = self._slew_limit(v_target, w_target, dt)
            self._publish_cmd(v_next, w_next)
            return

        # Low confidence handling:
        # Case A: Inside finish approach zone after tape ends / degrades in camera BEV
        if in_finish_zone:
            self._set_state(
                ControlState.FINISH_COAST,
                'tape ended near finish — heading-hold coasting to target distance',
            )
            v_target = min(self.v_cruise, v_finish_cap)
            if self._coast_heading_ref is not None:
                heading_err = _wrap_angle(self._coast_heading_ref - self._ekf_yaw)
                w_target = self.k_psi_coast * heading_err - self.k_d_yaw * self._ekf_w
            else:
                w_target = -self.k_d_yaw * self._ekf_w
            v_next, w_next = self._slew_limit(v_target, w_target, dt)
            self._publish_cmd(v_next, w_next)
            return

        # Case B: Brief transient confidence drop before full lost-lane safe stop
        if (
            self._last_good_conf_s is not None
            and (now_s - self._last_good_conf_s) <= self.confidence_grace_s
        ):
            self._set_state(ControlState.SAFE_STOP, f'low confidence grace ({conf:.2f})')
            v_target = min(0.5 * self._cmd_v, v_finish_cap)
            w_target = -self.k_d_yaw * self._ekf_w
            v_next, w_next = self._slew_limit(v_target, w_target, dt)
            self._publish_cmd(v_next, w_next)
            return

        # Case C: Sustained lost lane -> safe stop
        self._set_state(ControlState.SAFE_STOP, f'lane confidence lost ({conf:.2f})')
        v_next, w_next = self._slew_limit(0.0, 0.0, dt)
        self._publish_cmd(v_next, w_next)

    # ------------------------------------------------------------------
    # Task 2 FSM State Handlers
    # ------------------------------------------------------------------
    def _step_switch_initiate(self, now_s: float, dt: float, v_finish_cap: float) -> None:
        v_sw_eff = min(self._active_v_switch, self.v_cruise)
        v_target = min(v_sw_eff, v_finish_cap)
        heading_err = _wrap_angle(self._switch_lane_yaw - self._ekf_yaw)
        w_target = self.k_psi_coast * heading_err - self.k_d_yaw * self._ekf_w

        if (now_s - self._switch_init_t) >= self.switch_initiate_hold_s:
            # Re-latch switch origin at exact transition start (accounting for any tiny lateral drift)
            dx = self._ekf_x - self._switch_start_x
            dy = self._ekf_y - self._switch_start_y
            c_l = math.cos(self._switch_lane_yaw)
            s_l = math.sin(self._switch_lane_yaw)
            self._switch_d0 = max(-0.08, min(0.08, self._switch_d0 + (-dx * s_l + dy * c_l)))
            self._switch_start_x = self._ekf_x
            self._switch_start_y = self._ekf_y
            self._switch_start_t = now_s
            self._switch_last_good_cam_t = now_s
            self._set_state(
                ControlState.SWITCH_TRANSITION,
                f'#{self._switch_count} target_lane={self.active_lane:+d}, '
                f'L_sw={self._active_switch_length_m:.2f}m, v_sw={v_sw_eff:.2f}',
            )

        v_next, w_next = self._slew_limit(v_target, w_target, dt)
        self._publish_cmd(v_next, w_next)

    def _step_switch_transition(
        self,
        now_s: float,
        dt: float,
        e_y: float,
        e_psi: float,
        conf: float,
        v_finish_cap: float,
    ) -> None:
        # Lane-aligned EKF coordinates relative to switch origin
        dx = self._ekf_x - self._switch_start_x
        dy = self._ekf_y - self._switch_start_y
        c_l = math.cos(self._switch_lane_yaw)
        s_l = math.sin(self._switch_lane_yaw)
        s_sw = dx * c_l + dy * s_l
        d_sw = self._switch_d0 + (-dx * s_l + dy * c_l)
        psi_rel = _wrap_angle(self._ekf_yaw - self._switch_lane_yaw)

        # 1. Blocked target lane check (once robot has moved across toward target lane)
        lat_progress = (d_sw - self._switch_d0) * self._switch_dir
        if (
            lat_progress >= self.target_lane_check_lat_m
            and self._obs_msg is not None
            and self._obs_msg.detected
            and math.isfinite(self._obs_msg.dist_m)
            and self._obs_msg.dist_m < self.target_lane_blocked_dist_m
        ):
            self._latch_stop(
                ControlState.EMERGENCY_STOP,
                f'target lane blocked at {self._obs_msg.dist_m:.2f} m (lat_prog={lat_progress:.2f} m)',
                dt,
            )
            return

        # 2. Bounded maneuver timeouts & corridor feasibility guards
        elapsed = now_s - self._switch_start_t
        if elapsed > self.max_switch_time_s:
            self._latch_stop(
                ControlState.SAFE_STOP,
                f'lane switch timeout ({elapsed:.2f}s > {self.max_switch_time_s:.2f}s)',
                dt,
            )
            return
        active_len = max(0.60, self._active_switch_length_m)
        if s_sw > (active_len + self.max_switch_overshoot_m):
            self._latch_stop(
                ControlState.SAFE_STOP,
                f'lane switch distance exceeded (s_sw={s_sw:.2f} m, conf={conf:.2f})',
                dt,
            )
            return
        if (self._switch_dir * d_sw) > (self.lane_width_m + 0.14) or (self._switch_dir * d_sw) < -0.14:
            self._latch_stop(
                ControlState.SAFE_STOP,
                f'lateral bound exceeded during switch (d_sw={d_sw:+.3f} m)',
                dt,
            )
            return

        # Sustained camera loss check during switch
        if conf >= self.min_confidence:
            self._switch_last_good_cam_t = now_s
        elif (now_s - self._switch_last_good_cam_t) > self.switch_lane_loss_timeout_s:
            self._latch_stop(
                ControlState.SAFE_STOP,
                f'lane confidence lost during switch ({now_s - self._switch_last_good_cam_t:.2f}s)',
                dt,
            )
            return

        # 3. Evaluate smooth front-overhang-aware S-curve reference (using adaptive active_len)
        #    Position d_ref is evaluated at current s_sw; heading psi_ref and curvature kappa_ref
        #    are evaluated switch_lead_s ahead to cancel ~0.35 s Hiwonder steering lag without slowing down.
        u = max(0.0, min(1.0, s_sw / active_len))
        delta_d = self._switch_target_d - self._switch_d0
        if s_sw < active_len:
            f, _, _ = self._eval_switch_profile(u)
            d_ref = self._switch_d0 + delta_d * f
        else:
            d_ref = self._switch_target_d

        s_lead = s_sw + max(0.0, self._ekf_v) * self.switch_lead_s
        if s_lead < active_len:
            u_lead = max(0.0, min(1.0, s_lead / active_len))
            _, df_du, d2f_du2 = self._eval_switch_profile(u_lead)
            dd_ds = (delta_d / active_len) * df_du
            d2d_ds2 = (delta_d / (active_len * active_len)) * d2f_du2
            psi_ref = math.atan(dd_ds)
            kappa_ref = d2d_ds2 / ((1.0 + dd_ds * dd_ds) ** 1.5)
        else:
            psi_ref = 0.0
            kappa_ref = 0.0

        # 4. Smooth EKF-to-Camera blending in final approach to target lane
        d_est = d_sw
        psi_est = psi_rel
        cam_agrees = False
        if conf >= self.switch_blend_min_conf:
            d_cam = self._switch_target_d - e_y * math.cos(e_psi)
            psi_cam = -e_psi
            if (
                abs(d_cam - d_sw) <= self.switch_cam_agree_m
                and abs(_wrap_angle(psi_cam - psi_rel)) <= 0.25
            ):
                cam_agrees = True
                if u >= self.switch_blend_start_u:
                    blend_end_u = max(self.switch_blend_start_u + 0.10, 0.86)
                    alpha = min(
                        1.0,
                        (u - self.switch_blend_start_u) / max(1e-3, blend_end_u - self.switch_blend_start_u),
                    )
                    d_est = (1.0 - alpha) * d_sw + alpha * d_cam
                    psi_est = _wrap_angle((1.0 - alpha) * psi_rel + alpha * psi_cam)

        # 5. Transition to LANE_SETTLE only when lateral progress AND camera target lock are confirmed
        #    (NEVER solely because obstacle disappeared from forward ToF FOV)
        if (
            u >= 0.96
            and cam_agrees
            and conf >= self.switch_complete_min_conf
            and abs(e_y) <= self.switch_complete_ey_tol
            and abs(e_psi) <= self.switch_complete_epsi_tol
        ):
            self._settle_start_s = self._s_traveled
            self._settle_start_t = now_s
            self._coast_heading_ref = _wrap_angle(self._ekf_yaw + e_psi)
            self._set_state(
                ControlState.LANE_SETTLE,
                f'#{self._switch_count} entered lane {self.active_lane:+d} (s_sw={s_sw:.2f}m, e_y={e_y:+.3f}m)',
            )
            v_settle_cap = (
                v_finish_cap
                if (abs(e_y) <= 0.035 and abs(e_psi) <= 0.07)
                else min(v_finish_cap, self.v_cruise, max(self.v_switch, 0.25))
            )
            v_target, w_target = self._compute_stanley_cmd(e_y, e_psi, v_settle_cap)
            v_next, w_next = self._slew_limit(v_target, w_target, dt)
            self._publish_cmd(v_next, w_next)
            return

        # 6. Feedforward curvature (scaled by 4WD skid-steer ICR factor chi) + Stanley feedback
        d_err = d_ref - d_est
        psi_err = _wrap_angle(psi_ref - psi_est)
        v_eff = max(self._ekf_v, 0.0)
        w_ff = self.switch_ff_scale * v_eff * kappa_ref
        w_fb = (
            self.k_psi_switch * psi_err
            + self.k_w_switch * math.atan2(self.k_e_switch * d_err, v_eff + self.k_soft)
            - self.k_d_yaw_switch * self._ekf_w
        )
        w_target = w_ff + w_fb

        v_sw_eff = min(self._active_v_switch, self.v_cruise)
        v_target = min(v_sw_eff, v_finish_cap)

        v_next, w_next = self._slew_limit(v_target, w_target, dt)
        self._publish_cmd(v_next, w_next)

    def _step_lane_settle(
        self,
        now_s: float,
        dt: float,
        e_y: float,
        e_psi: float,
        conf: float,
        d_rem: float,
        v_finish_cap: float,
    ) -> None:
        settle_elapsed = now_s - self._settle_start_t
        settle_dist = self._s_traveled - self._settle_start_s

        # Obstacle detected while settling:
        #   - If close (< target_lane_blocked_dist_m) or the robot has not yet
        #     established itself in the newly entered lane, treat as a genuinely
        #     blocked target lane -> EMERGENCY_STOP.
        #   - Otherwise (e.g., the NEXT downrange obstacle ~1 m ahead appears
        #     before micro-settling finishes), cleanly initiate the next switch.
        if self._obs_msg is not None and self._obs_msg.detected:
            obs_dist = self._obs_msg.dist_m
            can_switch_next = (
                math.isfinite(obs_dist)
                and obs_dist >= self.target_lane_blocked_dist_m
                and settle_dist >= self.settle_dist_m
                and settle_elapsed >= self.settle_min_time_s
                and conf >= self.min_confidence
                and abs(e_y) <= 0.06
                and abs(e_psi) <= 0.14
                and d_rem >= self.min_switch_remaining_dist_m
                and self._lane_valid_ever
            )
            if can_switch_next:
                self._begin_switch_initiate(now_s, e_y, e_psi, conf)
                self._step_switch_initiate(now_s, dt, v_finish_cap)
                return
            self._latch_stop(
                ControlState.EMERGENCY_STOP,
                f'obstacle in target lane during settle ({obs_dist:.2f} m)',
                dt,
            )
            return

        # Finish coast transition if tape ends during settle near finish
        if conf < self.min_confidence and self._lane_valid_ever and d_rem <= self.finish_coast_zone_m:
            self._set_state(
                ControlState.FINISH_COAST,
                'tape ended during settle near finish — heading-hold coasting',
            )
            v_target = min(self.v_cruise, v_finish_cap)
            heading_err = _wrap_angle((self._coast_heading_ref or self._ekf_yaw) - self._ekf_yaw)
            w_target = self.k_psi_coast * heading_err - self.k_d_yaw * self._ekf_w
            v_next, w_next = self._slew_limit(v_target, w_target, dt)
            self._publish_cmd(v_next, w_next)
            return

        # Bounded settle timeout
        if settle_elapsed > self.max_settle_time_s:
            self._latch_stop(
                ControlState.SAFE_STOP,
                f'lane settle timeout ({settle_elapsed:.2f}s > {self.max_settle_time_s:.2f}s)',
                dt,
            )
            return

        # Camera loss during settle
        if conf < self.min_confidence:
            if (
                self._last_good_conf_s is not None
                and (now_s - self._last_good_conf_s) <= self.confidence_grace_s
            ):
                v_target = min(0.5 * self._cmd_v, v_finish_cap)
                w_target = -self.k_d_yaw * self._ekf_w
                v_next, w_next = self._slew_limit(v_target, w_target, dt)
                self._publish_cmd(v_next, w_next)
                return
            self._latch_stop(
                ControlState.SAFE_STOP,
                f'lane confidence lost during settle ({conf:.2f})',
                dt,
            )
            return

        # Track new lane centerline cleanly
        self._coast_heading_ref = _wrap_angle(self._ekf_yaw + e_psi)
        if (
            settle_dist >= self.settle_dist_m
            and settle_elapsed >= self.settle_min_time_s
            and abs(e_y) <= self.settle_ey_tol
            and abs(e_psi) <= self.settle_epsi_tol
        ):
            self._set_state(
                ControlState.LANE_FOLLOW,
                f'settled in lane {self.active_lane:+d} (e_y={e_y:+.3f}m, e_psi={math.degrees(e_psi):+.1f}deg)',
            )
            v_target, w_target = self._compute_stanley_cmd(e_y, e_psi, v_finish_cap)
        else:
            v_settle_cap = (
                v_finish_cap
                if (abs(e_y) <= 0.035 and abs(e_psi) <= 0.07)
                else min(v_finish_cap, self.v_cruise, max(self.v_switch, 0.25))
            )
            v_target, w_target = self._compute_stanley_cmd(e_y, e_psi, v_settle_cap)

        v_next, w_next = self._slew_limit(v_target, w_target, dt)
        self._publish_cmd(v_next, w_next)

    def publish_zero_shutdown(self) -> None:
        try:
            self._publish_cmd(0.0, 0.0)
        except Exception:
            pass


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ControlNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, RCLError):
        pass
    finally:
        node.publish_zero_shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
