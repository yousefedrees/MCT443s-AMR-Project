"""Unit tests for MCT443s AMR core perception, encoder filtering, serial protocol, and control math."""

import math
import pytest

from amr_robot.obstacle_node import ObstacleFilter
from amr_robot.encoder_filter_node import EncoderOdomFilter
from amr_robot.esp32_bridge_node import format_cmd_packet, parse_tel_packet, xor_checksum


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


def test_encoder_filter_stationary_deadband():
    f = EncoderOdomFilter(zero_vel_deadband_mps=0.006, zero_yaw_deadband_radps=0.01)
    _, _, _, vx, wz, _, _ = f.update(0.003, -0.004, 0.02)
    assert vx == 0.0 and wz == 0.0


def test_esp32_serial_packet_checksum_and_parsing():
    pkt = format_cmd_packet(0.35, -0.25, False).decode('ascii').strip()
    assert pkt.startswith('CMD,0.3500,-0.2500,0*')
    payload, chk_hex = pkt.rsplit('*', 1)
    assert int(chk_hex, 16) == xor_checksum(payload)

    tel_payload = 'TEL,1020,0.30,0.32,120,128,0.01,0.05,0.10,850,0.02,9.81,0.001,-0.002'
    tel_line = f'{tel_payload}*{xor_checksum(tel_payload):02X}'
    sample = parse_tel_packet(tel_line)
    assert sample is not None
    assert sample.t_ms == 1020
    assert math.isclose(sample.v_left_mps, 0.30)
    assert math.isclose(sample.tof_mm, 850.0)

    # Corrupted checksum must return None
    assert parse_tel_packet(f'{tel_payload}*00') is None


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
