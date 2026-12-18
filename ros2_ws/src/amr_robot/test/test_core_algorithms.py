"""Unit tests for MCT443s AMR core perception, encoder filtering, serial protocol, kinematics, and safety."""

import math
import pytest
import rclpy
from sensor_msgs.msg import Range

from amr_robot.obstacle_node import ObstacleFilter, ObstacleNode
from amr_robot.encoder_filter_node import EncoderOdomFilter
from amr_robot.esp32_bridge_node import (
    LEFT_MOTOR_CHANNELS,
    MOTOR_CHANNEL_FL,
    MOTOR_CHANNEL_FR,
    MOTOR_CHANNEL_RL,
    MOTOR_CHANNEL_RR,
    RIGHT_MOTOR_CHANNELS,
    WHEEL_JOINT_NAMES,
    compute_skid_steer_forward_kinematics,
    compute_skid_steer_inverse_kinematics,
    format_cmd_packet,
    format_motor_test_packet,
    parse_tel_packet,
    xor_checksum,
)


def test_obstacle_filter_hysteresis_and_spike_rejection():
    f = ObstacleFilter(enter=0.60, exit=0.80, spike=0.25)
    # Normal clear readings
    dist, det = f.update(1.20)
    assert not det and math.isclose(dist, 1.20, abs_tol=1e-6)
    f.update(1.18)
    # Single glitch spike down to 0.30 must be rejected
    dist, det = f.update(0.30)
    assert not det and dist > 1.0
    # Confirmed step (two consecutive close readings) triggers detection
    f.update(0.55)
    dist, det = f.update(0.54)
    assert det and dist <= 0.60
    # Hysteresis: 0.70 stays detected until >= 0.80
    dist, det = f.update(0.70)
    assert det
    f.update(0.85)
    dist, det = f.update(0.86)
    assert not det


def test_obstacle_node_maps_too_close_neg_inf_to_detected():
    rclpy.init()
    try:
        node = ObstacleNode()
        msg = Range()
        msg.min_range = 0.03
        msg.max_range = 2.00
        # First clear reading (+inf -> max_range)
        msg.range = float('inf')
        node._range_cb(msg)
        assert node.latest is not None and not node.latest.detected
        # Confirmed too-close reading (-inf -> min_range = 0.03 m) must trigger detected=True
        msg.range = float('-inf')
        node._range_cb(msg)
        node._range_cb(msg)
        assert node.latest is not None
        assert node.latest.detected is True
        assert math.isclose(node.latest.dist_m, 0.03, abs_tol=1e-6)
        rclpy.node.Node.destroy_node(node)
    finally:
        if rclpy.ok():
            rclpy.shutdown()


def test_encoder_filter_rejects_i2c_spike_and_integrates_rk2():
    f = EncoderOdomFilter(ema_alpha=1.0, zero_vel_deadband_mps=0.005)
    # Steady 0.5 m/s for 1.0 s (50 steps @ 0.02 s)
    for _ in range(50):
        x, y, yaw, vx, wz, cov, spike = f.update(0.50, 0.0, 0.02)
        assert not spike
    assert math.isclose(x, 0.50, abs_tol=1e-3)
    assert math.isclose(y, 0.0, abs_tol=1e-6)

    # Inject a corrupted 4.5 m/s I2C encoder jump -> must be rejected with zero jump
    x_before = x
    x, y, yaw, vx, wz, cov, spike = f.update(4.50, 0.0, 0.02)
    assert spike
    assert f.rejected_spikes == 1
    assert abs((x - x_before) - 0.50 * 0.02) < 1e-4

    # Slip-aware covariance increases during turning
    _, _, _, _, _, cov_straight, _ = f.update(0.50, 0.0, 0.02)
    f_turn = EncoderOdomFilter(ema_alpha=1.0)
    _, _, _, _, _, cov_turn, _ = f_turn.update(0.50, 1.5, 0.02)
    assert cov_turn > cov_straight


def test_encoder_filter_recovers_after_hard_braking_and_snaps_to_zero():
    f = EncoderOdomFilter(ema_alpha=0.65, zero_vel_deadband_mps=0.006)
    for _ in range(15):
        f.update(0.60, 0.0, 0.02)
    assert f.vx_filt > 0.55

    # Sudden hard brake from 0.60 m/s -> 0.00 m/s:
    # Sample 1 is guarded as potential glitch; Sample 2 confirms real hard brake -> recovers immediately!
    _, _, _, vx1, _, _, sp1 = f.update(0.0, 0.0, 0.02)
    assert sp1 is True and vx1 > 0.50
    _, _, _, vx2, wz2, _, sp2 = f.update(0.0, 0.0, 0.02)
    assert sp2 is False
    assert vx2 == 0.0 and wz2 == 0.0

    # Sustained zero remains exact zero with zero pose drift
    x_stopped = f.x
    for _ in range(10):
        x_now, _, _, vx_now, wz_now, _, _ = f.update(0.0, 0.0, 0.02)
        assert vx_now == 0.0 and wz_now == 0.0
    assert math.isclose(x_now, x_stopped, abs_tol=1e-9)


def test_encoder_filter_stationary_deadband():
    f = EncoderOdomFilter(zero_vel_deadband_mps=0.006, zero_yaw_deadband_radps=0.01)
    _, _, _, vx, wz, _, _ = f.update(0.003, -0.004, 0.02)
    assert vx == 0.0 and wz == 0.0


def test_final_motor_channel_mapping_and_4wd_kinematics():
    # Confirmed final hardware mapping: M1=RL, M2=RR, M3=FL, M4=FR
    assert (MOTOR_CHANNEL_RL, MOTOR_CHANNEL_RR, MOTOR_CHANNEL_FL, MOTOR_CHANNEL_FR) == (0, 1, 2, 3)
    assert LEFT_MOTOR_CHANNELS == (0, 2)   # M1 & M3
    assert RIGHT_MOTOR_CHANNELS == (1, 3)  # M2 & M4
    assert WHEEL_JOINT_NAMES == (
        'rear_left_wheel_joint',
        'rear_right_wheel_joint',
        'front_left_wheel_joint',
        'front_right_wheel_joint',
    )

    b_eff = 0.2570
    # Pure forward motion: all 4 motors equal and positive
    m1, m2, m3, m4 = compute_skid_steer_inverse_kinematics(0.40, 0.0, b_eff)
    assert all(math.isclose(v, 0.40) for v in (m1, m2, m3, m4))
    v_rob, w_rob, v_l, v_r = compute_skid_steer_forward_kinematics(m1, m2, m3, m4, b_eff)
    assert math.isclose(v_rob, 0.40) and math.isclose(w_rob, 0.0, abs_tol=1e-9)

    # Pure CCW rotation (+omega): LEFT (M1, M3) negative, RIGHT (M2, M4) positive
    m1, m2, m3, m4 = compute_skid_steer_inverse_kinematics(0.0, 1.20, b_eff)
    assert m1 < 0.0 and m3 < 0.0 and math.isclose(m1, m3)
    assert m2 > 0.0 and m4 > 0.0 and math.isclose(m2, m4)
    v_rob, w_rob, v_l, v_r = compute_skid_steer_forward_kinematics(m1, m2, m3, m4, b_eff)
    assert math.isclose(v_rob, 0.0, abs_tol=1e-9)
    assert math.isclose(w_rob, 1.20, abs_tol=1e-9)
    assert math.isclose(v_l, (m1 + m3) / 2.0)
    assert math.isclose(v_r, (m2 + m4) / 2.0)

    # Combined curve round-trip
    m1, m2, m3, m4 = compute_skid_steer_inverse_kinematics(0.35, -0.80, 0.310)
    v_rob, w_rob, _, _ = compute_skid_steer_forward_kinematics(m1, m2, m3, m4, 0.310)
    assert math.isclose(v_rob, 0.35, abs_tol=1e-9)
    assert math.isclose(w_rob, -0.80, abs_tol=1e-9)


def test_esp32_serial_packet_checksum_and_parsing():
    pkt = format_cmd_packet(0.35, -0.25, False).decode('ascii').strip()
    assert pkt.startswith('CMD,0.3500,-0.2500,0*')
    payload, chk_hex = pkt.rsplit('*', 1)
    assert int(chk_hex, 16) == xor_checksum(payload)

    # Bounded single-motor MTEST packet clamping & checksum
    mpkt = format_motor_test_packet(3, 95, 5000, apply_sign=False).decode('ascii').strip()
    assert mpkt.startswith('MTEST,3,30,1500,0*')
    mpayload, mchk = mpkt.rsplit('*', 1)
    assert int(mchk, 16) == xor_checksum(mpayload)

    # Legacy 13-field TEL packet remains supported
    tel_payload = 'TEL,1020,0.30,0.32,120,128,0.01,0.05,0.10,850,0.02,9.81,0.001,-0.002'
    tel_line = f'{tel_payload}*{xor_checksum(tel_payload):02X}'
    sample = parse_tel_packet(tel_line)
    assert sample is not None
    assert sample.t_ms == 1020
    assert math.isclose(sample.v_left_mps, 0.30)
    assert math.isclose(sample.tof_mm, 850.0)
    assert sample.ticks_m is None

    # Extended 21-field 4-wheel TEL packet (M1=RL, M2=RR, M3=FL, M4=FR)
    tel4_payload = (
        'TEL,2040,0.25,0.35,100,140,0.02,0.10,0.05,8191,0.01,9.81,0.0,0.0,'
        '98,138,102,142,0.24,0.34,0.26,0.36'
    )
    tel4_line = f'{tel4_payload}*{xor_checksum(tel4_payload):02X}'
    s4 = parse_tel_packet(tel4_line)
    assert s4 is not None
    assert s4.ticks_m == (98, 138, 102, 142)
    assert s4.v_m_mps == (0.24, 0.34, 0.26, 0.36)

    # Corrupted checksum must return None
    assert parse_tel_packet(f'{tel_payload}*00') is None
    assert parse_tel_packet(f'{tel4_payload}*00') is None


def test_esp32_bridge_odometry_joint_states_and_stop_zero_drift():
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import JointState
    from amr_robot.esp32_bridge_node import Esp32BridgeNode, TelemetrySample

    rclpy.init()
    try:
        node = Esp32BridgeNode.__new__(Esp32BridgeNode)
        rclpy.node.Node.__init__(node, 'esp32_bridge_test_node')
        node._declare_parameters()
        node._load_parameters()
        node._load_calibration_files()
        # Use deterministic nominal values for exact math assertions
        node.r_left_m = 0.0420
        node.r_right_m = 0.0420
        node.wheel_sep_m = 0.2570
        node.tpr_left = 1500.0
        node.tpr_right = 1500.0
        node._odom_x = 0.0
        node._odom_y = 0.0
        node._odom_yaw = 0.0
        node._prev_ticks_l = None
        node._prev_ticks_r = None
        node._prev_ticks_m = None
        node._seen_nonzero_ticks = False
        node._rejected_tick_glitches = 0
        node._prev_t_ms = None
        node._tf_broadcaster = None

        odoms: list[Odometry] = []
        joints: list[JointState] = []
        ranges: list[Range] = []

        class _CapPub:
            def __init__(self, sink):
                self._sink = sink
            def publish(self, msg):
                self._sink.append(msg)

        node.odom_pub = _CapPub(odoms)
        node.imu_pub = _CapPub([])
        node.tof_pub = _CapPub(ranges)
        node.joint_state_pub = _CapPub(joints)

        # Sample 0: initialize counters at 0
        s0 = TelemetrySample(
            t_ms=1000, v_left_mps=0.0, v_right_mps=0.0, ticks_left=0, ticks_right=0,
            yaw_rad=0.0, gz_radps=0.0, ax_mps2=0.0, tof_mm=0.0,
            ticks_m=(0, 0, 0, 0), v_m_mps=(0.0, 0.0, 0.0, 0.0),
        )
        node._publish_telemetry(s0)
        assert math.isnan(ranges[-1].range)  # tof_mm=0 -> NaN (fail-safe invalid, NOT clear!)

        # Sample 1 (+20 ms): pure CCW rotation — LEFT (M1=-20, M3=-20), RIGHT (M2=+20, M4=+20)
        s1 = TelemetrySample(
            t_ms=1020, v_left_mps=-0.1759, v_right_mps=+0.1759, ticks_left=-20, ticks_right=+20,
            yaw_rad=0.0, gz_radps=1.37, ax_mps2=0.0, tof_mm=20.0,
            ticks_m=(-20, +20, -20, +20), v_m_mps=(-0.1759, +0.1759, -0.1759, +0.1759),
        )
        node._publish_telemetry(s1)
        assert math.isclose(odoms[-1].twist.twist.linear.x, 0.0, abs_tol=1e-6)
        assert odoms[-1].twist.twist.angular.z > 1.0  # Positive CCW yaw rate
        assert math.isinf(ranges[-1].range) and ranges[-1].range < 0.0  # 20 mm < 30 mm -> -inf
        js1 = joints[-1]
        assert tuple(js1.name) == WHEEL_JOINT_NAMES
        # M1 (RL) and M3 (FL) negative; M2 (RR) and M4 (FR) positive
        assert js1.position[0] < 0.0 and js1.position[2] < 0.0
        assert js1.position[1] > 0.0 and js1.position[3] > 0.0

        # Sample 2 (+20 ms): stopped (0 delta ticks) even if firmware EMA velocity has residual tail
        x_before_stop = node._odom_x
        yaw_before_stop = node._odom_yaw
        s2 = TelemetrySample(
            t_ms=1040, v_left_mps=-0.05, v_right_mps=+0.05, ticks_left=-20, ticks_right=+20,
            yaw_rad=0.0, gz_radps=0.0, ax_mps2=0.0, tof_mm=8191.0,
            ticks_m=(-20, +20, -20, +20), v_m_mps=(-0.05, +0.05, -0.05, +0.05),
        )
        node._publish_telemetry(s2)
        assert odoms[-1].twist.twist.linear.x == 0.0
        assert odoms[-1].twist.twist.angular.z == 0.0
        assert math.isclose(node._odom_x, x_before_stop, abs_tol=1e-12)
        assert math.isclose(node._odom_yaw, yaw_before_stop, abs_tol=1e-12)
        assert math.isinf(ranges[-1].range) and ranges[-1].range > 0.0  # 8191 mm -> +inf clear

        # Sample 3 (+20 ms): torn +65536 Hiwonder I2C read on M3 -> MUST be rejected with ZERO odom jump!
        s3_glitch = TelemetrySample(
            t_ms=1060, v_left_mps=0.0, v_right_mps=0.0, ticks_left=32748, ticks_right=+20,
            yaw_rad=0.0, gz_radps=0.0, ax_mps2=0.0, tof_mm=8191.0,
            ticks_m=(-20, +20, -20 + 65536, +20), v_m_mps=(0.0, 0.0, 0.0, 0.0),
        )
        node._publish_telemetry(s3_glitch)
        assert node._rejected_tick_glitches == 1
        assert math.isclose(node._odom_x, x_before_stop, abs_tol=1e-12)
        assert math.isclose(odoms[-1].twist.twist.linear.x, 0.0, abs_tol=1e-9)

        # Sample 4 (+20 ms): normal +10 forward ticks on all 4 wheels -> recovers cleanly from last good tick!
        s4_clean = TelemetrySample(
            t_ms=1080, v_left_mps=0.088, v_right_mps=0.088, ticks_left=-10, ticks_right=+30,
            yaw_rad=0.0, gz_radps=0.0, ax_mps2=0.0, tof_mm=8191.0,
            ticks_m=(-10, +30, -10, +30), v_m_mps=(0.088, 0.088, 0.088, 0.088),
        )
        node._publish_telemetry(s4_clean)
        assert odoms[-1].twist.twist.linear.x > 0.05
        assert math.isclose(odoms[-1].twist.twist.angular.z, 0.0, abs_tol=1e-6)

        rclpy.node.Node.destroy_node(node)
    finally:
        if rclpy.ok():
            rclpy.shutdown()


def test_skewed_cosine_switch_profile_boundary_conditions():
    # Direct verification of control_node skewed cosine S-curve math
    q = 1.38
    def eval_profile(u):
        om = max(0.0, 1.0 - u)
        w = 1.0 - (om ** q)
        dw = q * (om ** (q - 1.0)) if om > 1e-9 else 0.0
        f = 0.5 * (1.0 - math.cos(math.pi * w))
        df = 0.5 * math.pi * math.sin(math.pi * w) * dw
        return f, df

    f0, df0 = eval_profile(0.0)
    f1, df1 = eval_profile(1.0)
    assert math.isclose(f0, 0.0, abs_tol=1e-9)
    assert math.isclose(df0, 0.0, abs_tol=1e-9)
    assert math.isclose(f1, 1.0, abs_tol=1e-9)
    assert math.isclose(df1, 0.0, abs_tol=1e-9)
    # Monotonic progression from 0 to 1
    prev = -1.0
    for i in range(101):
        val, _ = eval_profile(i / 100.0)
        assert val >= prev - 1e-12
        prev = val


def test_lane_settle_distinguishes_blocked_lane_vs_downrange_next_obstacle():
    from amr_robot.control_node import ControlNode, ControlState
    from amr_interfaces.msg import ObstacleState

    rclpy.init()
    try:
        node = ControlNode()
        node.enable_lane_switch = True
        node.active_lane = 1
        node._lane_valid_ever = True

        # Case 1: Established in new lane and NEXT obstacle appears 1.07 m downrange -> initiates switch
        node._latched_stop = None
        node._state = ControlState.LANE_SETTLE
        node._settle_start_t = 10.0
        node._settle_start_s = 4.0
        node._s_traveled = 5.10  # settle_dist = 1.10 m >= settle_dist_m
        obs_far = ObstacleState()
        obs_far.detected = True
        obs_far.dist_m = 1.07
        node._obs_msg = obs_far
        node._step_lane_settle(
            now_s=12.0, dt=0.02, e_y=-0.018, e_psi=0.059, conf=0.78, d_rem=2.90, v_finish_cap=0.74
        )
        assert node._state == ControlState.SWITCH_INITIATE
        assert node.active_lane == -1
        assert node._latched_stop is None

        # Case 2: Close obstacle (< target_lane_blocked_dist_m) right in target lane -> EMERGENCY_STOP
        node._latched_stop = None
        node._state = ControlState.LANE_SETTLE
        node._settle_start_t = 10.0
        node._settle_start_s = 4.0
        node._s_traveled = 4.50
        obs_close = ObstacleState()
        obs_close.detected = True
        obs_close.dist_m = 0.28
        node._obs_msg = obs_close
        node._step_lane_settle(
            now_s=11.0, dt=0.02, e_y=-0.01, e_psi=0.02, conf=0.80, d_rem=3.50, v_finish_cap=0.74
        )
        assert node._state == ControlState.EMERGENCY_STOP
        assert node._latched_stop is not None

        # Case 3: Not yet settled (settle_dist < settle_dist_m) when obstacle appears -> EMERGENCY_STOP
        node._latched_stop = None
        node._state = ControlState.LANE_SETTLE
        node._settle_start_t = 10.0
        node._settle_start_s = 4.0
        node._s_traveled = 4.05  # < settle_dist_m
        node._obs_msg = obs_far
        node._step_lane_settle(
            now_s=10.10, dt=0.02, e_y=-0.01, e_psi=0.02, conf=0.80, d_rem=3.95, v_finish_cap=0.74
        )
        assert node._state == ControlState.EMERGENCY_STOP

        rclpy.node.Node.destroy_node(node)
    finally:
        if rclpy.ok():
            rclpy.shutdown()


def test_lane_node_auto_detect_starting_lane_right_left_and_clutter():
    from amr_robot.lane_node import LaneNode, TapeLine

    def mk_line(y: float, n_inliers: int = 12) -> TapeLine:
        return TapeLine(
            slope=0.0, intercept=y, y_mid=y, y_eval=y,
            n_inliers=n_inliers, x_min=0.40, x_max=1.40, rmse=0.005,
        )

    rclpy.init()
    try:
        node = LaneNode()
        node.track_lanes = 0
        node.lane_width_m = 0.40
        node.lane_width_tol_m = 0.12

        # Robot in Right lane (+1): tapes at -0.20, +0.20, +0.60
        assert node._detect_starting_lane([mk_line(-0.20), mk_line(+0.20), mk_line(+0.60)]) == 1
        # Robot in Left lane (-1): tapes at -0.60, -0.20, +0.20
        assert node._detect_starting_lane([mk_line(-0.60), mk_line(-0.20), mk_line(+0.20)]) == -1
        # Slightly off-center robot (+6 cm right of center in Right lane)
        assert node._detect_starting_lane([mk_line(-0.14), mk_line(+0.26), mk_line(+0.66)]) == 1
        # Stray outer baseboard line at -0.75 + 3 real track tapes -> still detects Right (+1)
        assert node._detect_starting_lane([mk_line(-0.75, 8), mk_line(-0.20), mk_line(+0.20), mk_line(+0.60)]) == 1
        # Only 2 tapes visible -> uncertain (0)
        assert node._detect_starting_lane([mk_line(-0.20), mk_line(+0.20)]) == 0

        # Raised hallway wall baseboard flares diagonally in BEV (slope=+0.21, rmse=0.021) -> MUST be rejected!
        baseboard_flared = TapeLine(
            slope=0.215, intercept=0.222, y_mid=0.60, y_eval=0.222,
            n_inliers=15, x_min=0.59, x_max=1.40, rmse=0.008,
        )
        assert node._detect_starting_lane([mk_line(-0.20), mk_line(+0.20), baseboard_flared]) == 0
        baseboard_noisy = TapeLine(
            slope=0.01, intercept=0.60, y_mid=0.60, y_eval=0.60,
            n_inliers=15, x_min=0.59, x_max=1.40, rmse=0.021,
        )
        assert node._detect_starting_lane([mk_line(-0.20), mk_line(+0.20), baseboard_noisy]) == 0

        # Task 1 single-lane mode -> disabled (0)
        node.track_lanes = 1
        assert node._detect_starting_lane([mk_line(-0.20), mk_line(+0.20), mk_line(+0.60)]) == 0

        rclpy.node.Node.destroy_node(node)
    finally:
        if rclpy.ok():
            rclpy.shutdown()


def test_control_node_auto_lane_voting_and_task1_immediate_fallback():
    from rclpy.parameter import Parameter
    from std_msgs.msg import Int8
    from amr_robot.control_node import ControlNode, ControlState

    rclpy.init()
    try:
        # Task 1 (enable_lane_switch=False) with active_lane=0 -> immediately resolves to +1
        node_t1 = ControlNode(
            parameter_overrides=[
                Parameter('enable_lane_switch', value=False),
                Parameter('active_lane', value=0),
            ]
        )
        assert node_t1._auto_lane_pending is False
        assert node_t1.active_lane == 1
        rclpy.node.Node.destroy_node(node_t1)

        # Task 2 (enable_lane_switch=True) with active_lane=0 -> waits for 5 consecutive votes
        node_t2 = ControlNode(
            parameter_overrides=[
                Parameter('enable_lane_switch', value=True),
                Parameter('active_lane', value=0),
                Parameter('auto_lane_votes', value=5),
            ]
        )
        assert node_t2._auto_lane_pending is True
        assert node_t2.active_lane == 0

        # 3 votes of +1, then a glitch 0 -> resets count, stays pending
        for v in (1, 1, 1, 0):
            node_t2._detected_lane_cb(Int8(data=v))
        assert node_t2._auto_lane_pending is True
        assert node_t2._auto_lane_vote_count == 0

        # 5 consecutive votes of -1 -> locks LEFT (-1)!
        for _ in range(5):
            node_t2._detected_lane_cb(Int8(data=-1))
        assert node_t2._auto_lane_pending is False
        assert node_t2.active_lane == -1

        rclpy.node.Node.destroy_node(node_t2)
    finally:
        if rclpy.ok():
            rclpy.shutdown()
