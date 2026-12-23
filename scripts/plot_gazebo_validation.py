#!/usr/bin/env python3
"""Generate publication-quality Gazebo Harmonic validation figures from final raw CSV logs.

Reads docs/simulation/benchmark_summary_final.csv and docs/simulation/raw_logs/*.csv
and regenerates docs/simulation/figures/fig1..fig5.png.
"""
from __future__ import annotations

import csv
import math
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.patches as patches
import matplotlib.pyplot as plt
import numpy as np


RAW_DIR = 'docs/simulation/raw_logs'
FIG_DIR = 'docs/simulation/figures'
SUMMARY_CSV = 'docs/simulation/benchmark_summary_final.csv'


def load_csv(path: str) -> dict[str, np.ndarray]:
    with open(path, 'r', encoding='utf-8') as f:
        rows = list(csv.DictReader(f))
    out: dict[str, Any] = {'state': [r['state'] for r in rows]}
    for k in rows[0].keys():
        if k == 'state':
            continue
        out[k] = np.array([float(r[k]) for r in rows])
    # Zero time at first LANE_FOLLOW
    idx0 = next((i for i, s in enumerate(out['state']) if s == 'LANE_FOLLOW'), 0)
    out['t_rel'] = out['t_s'] - out['t_s'][idx0]
    out['idx0'] = idx0
    return out


def align_odom(d: dict[str, np.ndarray], prefix: str) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    x0, y0, yaw0 = d['gt_x'][0], d['gt_y'][0], d['gt_yaw'][0]
    c0, s0 = math.cos(yaw0), math.sin(yaw0)
    wx = x0 + d[f'{prefix}_x'] * c0 - d[f'{prefix}_y'] * s0
    wy = y0 + d[f'{prefix}_x'] * s0 + d[f'{prefix}_y'] * c0
    wyaw = np.arctan2(np.sin(yaw0 + d[f'{prefix}_yaw']), np.cos(yaw0 + d[f'{prefix}_yaw']))
    return wx, wy, wyaw


def make_fig1() -> None:
    d_safe = load_csv(os.path.join(RAW_DIR, 't1_safe_run1.csv'))
    d_fast = load_csv(os.path.join(RAW_DIR, 't1_fast_run1.csv'))
    d_dist = load_csv(os.path.join(RAW_DIR, 't1_fast_disturb.csv'))

    fig, axes = plt.subplots(3, 1, figsize=(10.5, 8.0), sharex=True)
    for d, lbl, col in [
        (d_safe, 'Task 1 Safe (0.55 m/s)', '#2563eb'),
        (d_fast, 'Task 1 Fast (0.80 m/s)', '#16a34a'),
        (d_dist, 'Task 1 Fast Disturbance (+3 cm, -5°)', '#dc2626'),
    ]:
        sl = slice(d['idx0'], len(d['gt_x']))
        axes[0].plot(d['gt_x'][sl], d['gt_y'][sl] * 100.0, label=lbl, color=col, lw=1.6)
        axes[1].plot(d['gt_x'][sl], np.degrees(d['gt_yaw'][sl]), label=lbl, color=col, lw=1.5)
        axes[2].plot(d['gt_x'][sl], d['ekf_vx'][sl], label=lbl, color=col, lw=1.5)

    axes[0].axhline(4.25, color='#64748b', ls='--', lw=1.0, label='Outer-tape static margin (±4.25 cm)')
    axes[0].axhline(-4.25, color='#64748b', ls='--', lw=1.0)
    axes[0].set_ylabel('GT Lateral y [cm]')
    axes[0].set_title('Task 1 (10 m Single Lane) — Finalized Gazebo Safe/Fast & Disturbance Recovery')
    axes[0].legend(loc='upper right', fontsize=8.5)
    axes[0].grid(True, alpha=0.3)

    axes[1].set_ylabel('GT Heading ψ [deg]')
    axes[1].grid(True, alpha=0.3)

    axes[2].set_ylabel('Forward Velocity [m/s]')
    axes[2].set_xlabel('Longitudinal Distance X [m]')
    axes[2].set_xlim(0.0, 10.3)
    axes[2].grid(True, alpha=0.3)

    fig.tight_layout()
    fig.savefig(os.path.join(FIG_DIR, 'fig1_task1_performance.png'), dpi=160)
    plt.close(fig)


def make_fig2() -> None:
    d_22 = load_csv(os.path.join(RAW_DIR, 't2_fast_22cm_run1.csv'))
    d_40 = load_csv(os.path.join(RAW_DIR, 't2_fast_40cm_run1.csv'))
    d_sh = load_csv(os.path.join(RAW_DIR, 't2_fast_shifted.csv'))

    fig, axes = plt.subplots(2, 1, figsize=(11.5, 7.2), sharex=True)

    # Panel A: Standard 4 m / 8 m (22 cm vs 40 cm obstacles + EKF vs Raw Odom on 40 cm)
    ax = axes[0]
    for yt in (-0.20, 0.20, 0.60):
        ax.axhline(yt, color='#111827', lw=2.0)
    for yt in (-0.19, 0.59):
        ax.axhline(yt, color='#ef4444', ls=':', lw=1.0)
    # Draw 40 cm boxes (light fill) and 22 cm boxes (darker fill)
    for xc, yc in ((4.0, 0.0), (8.0, 0.40)):
        ax.add_patch(patches.Rectangle((xc - 0.11, yc - 0.20), 0.22, 0.40, facecolor='#fca5a5', edgecolor='#b91c1c', alpha=0.55, label='40 cm HW-equiv box' if xc == 4.0 else None))
        ax.add_patch(patches.Rectangle((xc - 0.11, yc - 0.11), 0.22, 0.22, facecolor='#b91c1c', edgecolor='#7f1d1d', alpha=0.75, label='22 cm SDF box' if xc == 4.0 else None))
    ex40, ey40, _ = align_odom(d_40, 'ekf')
    rx40, ry40, _ = align_odom(d_40, 'raw')
    ax.plot(d_22['gt_x'], d_22['gt_y'], color='#2563eb', lw=1.8, label='GT Path — Fast 22 cm (0.80/0.65)')
    ax.plot(d_40['gt_x'], d_40['gt_y'], color='#16a34a', lw=2.0, label='GT Path — Fast 40 cm (0.80/0.65)')
    ax.plot(ex40, ey40, color='#f59e0b', ls='--', lw=1.3, label='EKF Estimate (40 cm)')
    ax.plot(rx40, ry40, color='#9333ea', ls=':', lw=1.4, label='Raw Wheel Odom (40 cm)')
    ax.set_ylabel('Lateral Y [m]')
    ax.set_ylim(-0.32, 0.72)
    ax.set_title('Task 2 (10 m Two-Lane) — 22 cm & 40 cm Obstacles @ 4 m R / 8 m L (Zero Collisions, Zero Tape Touches)')
    ax.legend(loc='upper left', ncol=3, fontsize=8)
    ax.grid(True, alpha=0.3)

    # Panel B: Shifted obstacles (3.2 m R / 7.1 m L) proving sensor-triggered avoidance
    ax2 = axes[1]
    for yt in (-0.20, 0.20, 0.60):
        ax2.axhline(yt, color='#111827', lw=2.0)
    for xc, yc in ((3.2, 0.0), (7.1, 0.40)):
        ax2.add_patch(patches.Rectangle((xc - 0.11, yc - 0.11), 0.22, 0.22, facecolor='#dc2626', edgecolor='#7f1d1d', alpha=0.75, label='Shifted 22 cm box (3.2 m / 7.1 m)' if xc == 3.2 else None))
    ax2.plot(d_sh['gt_x'], d_sh['gt_y'], color='#0284c7', lw=2.0, label='GT Path — Fast Shifted Obstacles (Sensor-Triggered)')
    ax2.set_ylabel('Lateral Y [m]')
    ax2.set_xlabel('Longitudinal X [m]')
    ax2.set_xlim(-0.2, 10.4)
    ax2.set_ylim(-0.32, 0.72)
    ax2.set_title('Sensor-Triggered Verification — Shifted Obstacles @ 3.2 m R & 7.1 m L')
    ax2.legend(loc='upper left', fontsize=8.5)
    ax2.grid(True, alpha=0.3)

    fig.tight_layout()
    fig.savefig(os.path.join(FIG_DIR, 'fig2_task2_trajectory.png'), dpi=160)
    plt.close(fig)


def make_fig3() -> None:
    d = load_csv(os.path.join(RAW_DIR, 't2_fast_40cm_run1.csv'))
    sl = slice(d['idx0'], len(d['t_rel']))
    t = d['t_rel'][sl]

    state_map = {
        'WAIT_SENSORS': 0, 'LANE_FOLLOW': 1, 'SWITCH_INITIATE': 2,
        'SWITCH_TRANSITION': 3, 'LANE_SETTLE': 4, 'FINISH_COAST': 5,
        'FINISHED': 6, 'SAFE_STOP': 7, 'EMERGENCY_STOP': 8,
    }
    st_code = [state_map.get(s, 0) for s in d['state'][sl]]

    fig, axes = plt.subplots(3, 1, figsize=(10.5, 7.8), sharex=True)
    axes[0].plot(t, d['cmd_v'][sl], label='Cmd $v$ [m/s]', color='#16a34a', lw=1.6)
    axes[0].plot(t, d['ekf_vx'][sl], label='EKF $v_x$ [m/s]', color='#15803d', ls='--', lw=1.2)
    ax0b = axes[0].twinx()
    ax0b.plot(t, d['cmd_w'][sl], label='Cmd $\\omega$ [rad/s]', color='#2563eb', lw=1.4)
    axes[0].set_ylabel('Linear v [m/s]')
    ax0b.set_ylabel('Angular ω [rad/s]')
    axes[0].set_title('Task 2 Fast Mode (40 cm Obstacles, hard_estop=0.18 m) — Control Signals, ToF & FSM')
    axes[0].legend(loc='upper left', fontsize=8.5)
    ax0b.legend(loc='upper right', fontsize=8.5)
    axes[0].grid(True, alpha=0.3)

    tof = np.where(d['obs_dist'][sl] < 2.5, d['obs_dist'][sl], np.nan)
    axes[1].plot(t, tof, label='Filtered ToF Range [m]', color='#9333ea', lw=1.5)
    axes[1].axhline(1.00, color='#f59e0b', ls='--', lw=1.1, label='Switch trigger (1.00 m)')
    axes[1].axhline(0.18, color='#dc2626', ls=':', lw=1.1, label='hard_estop_dist_m (0.18 m)')
    axes[1].set_ylabel('Measured ToF [m]')
    axes[1].set_ylim(0.0, 1.45)
    axes[1].legend(loc='upper right', fontsize=8.5)
    axes[1].grid(True, alpha=0.3)

    axes[2].step(t, st_code, where='post', color='#0f172a', lw=1.8)
    axes[2].set_yticks(list(range(7)))
    axes[2].set_yticklabels(['WAIT', 'LANE_FOLLOW', 'SW_INIT', 'SW_TRANS', 'SETTLE', 'COAST', 'FINISHED'], fontsize=8)
    axes[2].set_ylabel('FSM State')
    axes[2].set_xlabel('Elapsed Sim Time [s]')
    axes[2].grid(True, alpha=0.3)

    fig.tight_layout()
    fig.savefig(os.path.join(FIG_DIR, 'fig3_task2_control_and_fsm.png'), dpi=160)
    plt.close(fig)


def make_fig4() -> None:
    d_fast = load_csv(os.path.join(RAW_DIR, 't2_fast_40cm_run1.csv'))
    d_safe = load_csv(os.path.join(RAW_DIR, 't2_safe_40cm_run1.csv'))

    fig, axes = plt.subplots(2, 1, figsize=(10.5, 6.5), sharex=True)
    for ax, d, title in [
        (axes[0], d_fast, 'Task 2 Fast Mode (0.80 / 0.65 m/s, 40 cm obs) — EKF vs. Raw Wheel Odom Error'),
        (axes[1], d_safe, 'Task 2 Safe Mode (0.55 / 0.36 m/s, 40 cm obs) — EKF vs. Raw Wheel Odom Error'),
    ]:
        sl = slice(d['idx0'], len(d['gt_x']))
        ex, ey, _ = align_odom(d, 'ekf')
        rx, ry, _ = align_odom(d, 'raw')
        e_err = np.hypot(ex[sl] - d['gt_x'][sl], ey[sl] - d['gt_y'][sl]) * 1000.0
        r_err = np.hypot(rx[sl] - d['gt_x'][sl], ry[sl] - d['gt_y'][sl]) * 1000.0
        ax.plot(d['gt_x'][sl], r_err, label=f'Raw Wheel Odom (RMSE={np.sqrt(np.mean(r_err**2)):.1f} mm)', color='#dc2626', lw=1.6)
        ax.plot(d['gt_x'][sl], e_err, label=f'EKF Wheel+IMU (RMSE={np.sqrt(np.mean(e_err**2)):.1f} mm)', color='#2563eb', lw=1.8)
        ax.set_ylabel('2D Pos Error [mm]')
        ax.set_title(title)
        ax.legend(loc='upper left', fontsize=9)
        ax.grid(True, alpha=0.3)
    axes[1].set_xlabel('Longitudinal Distance X [m]')
    fig.tight_layout()
    fig.savefig(os.path.join(FIG_DIR, 'fig4_ekf_vs_raw_odom.png'), dpi=160)
    plt.close(fig)


def make_fig5() -> None:
    with open(SUMMARY_CSV, 'r', encoding='utf-8') as f:
        rows = {r['run_id']: r for r in csv.DictReader(f)}

    def best(ids):
        vals = [float(rows[i]['completion_time_s']) for i in ids if i in rows and rows[i]['completion_time_s']]
        return min(vals) if vals else 0.0

    labels = ['Task 1\n(10 m)', 'Task 2\n(22 cm Obs)', 'Task 2\n(40 cm HW Obs)', 'Combined\n(T1 + T2 22cm)']
    safe_t = [
        best(['t1_safe_run1', 't1_safe_run2', 't1_safe_run3']),
        best(['t2_safe_22cm_run1', 't2_safe_22cm_run2', 't2_safe_22cm_run3']),
        best(['t2_safe_40cm_run1']),
        0.0,
    ]
    safe_t[3] = safe_t[0] + safe_t[1]

    fast_t = [
        best(['t1_fast_run1', 't1_fast_run2', 't1_fast_run3']),
        best(['t2_fast_22cm_run1', 't2_fast_22cm_run2', 't2_fast_22cm_run3']),
        best(['t2_fast_40cm_run1', 't2_fast_40cm_run2', 't2_fast_40cm_run3']),
        0.0,
    ]
    fast_t[3] = fast_t[0] + fast_t[1]

    x = np.arange(len(labels))
    w = 0.35
    fig, ax = plt.subplots(figsize=(9.5, 5.2))
    b1 = ax.bar(x - w / 2, safe_t, w, label='Finalized Safe Mode (0.55 / 0.36 m/s)', color='#3b82f6')
    b2 = ax.bar(x + w / 2, fast_t, w, label='Finalized Fast Mode (0.80 / 0.65 m/s)', color='#16a34a')
    for bars in (b1, b2):
        for bar in bars:
            h = bar.get_height()
            ax.text(bar.get_x() + bar.get_width() / 2, h + 0.5, f'{h:.2f}s', ha='center', va='bottom', fontsize=8.5, fontweight='bold')
    ax.set_xticks(x)
    ax.set_xticklabels(labels)
    ax.set_ylabel('Best Completion Time [s]')
    ax.set_title('Finalized Gazebo Harmonic Benchmarks — Safe (0.55/0.36) vs. Fast (0.80/0.65)')
    ax.set_ylim(0, max(safe_t) * 1.16)
    ax.legend()
    ax.grid(True, axis='y', alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(FIG_DIR, 'fig5_benchmark_comparison.png'), dpi=160)
    plt.close(fig)


def main() -> None:
    os.makedirs(FIG_DIR, exist_ok=True)
    make_fig1()
    make_fig2()
    make_fig3()
    make_fig4()
    make_fig5()
    print('Regenerated fig1..fig5 in docs/simulation/figures/')


if __name__ == '__main__':
    main()
