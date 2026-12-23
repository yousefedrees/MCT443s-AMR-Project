#!/usr/bin/env python3
"""Automated performance metric extraction and plotting for final physical hardware CSVs.

Supports both:
  1. Full 50 Hz physical CSVs (from scripts/record_physical_run.py or archived hardware logs)
  2. 20 Hz GUI telemetry CSVs (from run_gui.py)

Usage:
    python3 scripts/analyze_physical_runs.py \
        --csv-dir docs/hardware_validation/final_runs \
        --out-dir docs/hardware_validation/final_analysis
"""
from __future__ import annotations

import argparse
import csv
import glob
import math
import os
from typing import Any

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


def _f(row: dict[str, str], *keys: str, default: float = float('nan')) -> float:
    for k in keys:
        if k in row and row[k] not in ('', 'nan', 'NaN', 'inf', '-inf', 'None'):
            try:
                return float(row[k])
            except ValueError:
                pass
    return default


def _s(row: dict[str, str], *keys: str, default: str = '') -> str:
    for k in keys:
        if k in row and row[k]:
            return row[k].strip()
    return default


def analyze_csv(path: str) -> tuple[dict[str, Any], dict[str, np.ndarray]]:
    with open(path, 'r', encoding='utf-8') as f:
        rows = list(csv.DictReader(f))
    run_id = os.path.splitext(os.path.basename(path))[0]
    if not rows:
        return {'run_id': run_id, 'status': 'EMPTY'}, {}

    t = np.array([_f(r, 't_rel_s', 't_s', default=0.0) for r in rows])
    states = [_s(r, 'fsm_state', 'state', default='INIT') for r in rows]
    ekf_x = np.array([_f(r, 'ekf_x', 'x', default=0.0) for r in rows])
    ekf_y = np.array([_f(r, 'ekf_y', 'y', default=0.0) for r in rows])
    ekf_yaw = np.array([_f(r, 'ekf_yaw', 'yaw', default=0.0) for r in rows])
    ekf_vx = np.array([_f(r, 'ekf_vx', 'v', default=0.0) for r in rows])
    ekf_wz = np.array([_f(r, 'ekf_wz', 'w', default=0.0) for r in rows])
    odom_x = np.array([_f(r, 'odom_x', default=float('nan')) for r in rows])
    odom_y = np.array([_f(r, 'odom_y', default=float('nan')) for r in rows])
    ey = np.array([_f(r, 'lane_ey', 'e_y', default=float('nan')) for r in rows])
    epsi = np.array([_f(r, 'lane_epsi', 'e_psi', default=float('nan')) for r in rows])
    conf = np.array([_f(r, 'lane_conf', 'conf', default=0.0) for r in rows])
    cmd_v = np.array([_f(r, 'cmd_v', default=float('nan')) for r in rows])
    cmd_w = np.array([_f(r, 'cmd_w', default=float('nan')) for r in rows])
    obs_dist = np.array([_f(r, 'obs_dist_m', 'obs_dist', 'tof_m', default=float('nan')) for r in rows])

    # Active run bounds: first LANE_FOLLOW (or vx > 0.05) to first FINISHED (or terminal stop)
    start_idx = next((i for i, st in enumerate(states) if st == 'LANE_FOLLOW'), 0)
    fin_idx = next((i for i, st in enumerate(states) if st == 'FINISHED'), len(states) - 1)
    final_state = states[fin_idx]
    duration_s = float(t[fin_idx] - t[start_idx]) if final_state == 'FINISHED' else float('nan')

    # Path distance s along active run
    sl = slice(start_idx, fin_idx + 1)
    dt = np.diff(t[sl], prepend=t[start_idx])
    s_dist = float(np.sum(np.maximum(0.0, ekf_vx[sl]) * np.clip(dt, 0.0, 0.2)))

    # Lane-following RMSE (valid camera lock conf >= 0.30 in LANE_FOLLOW)
    lf_mask = np.array([(states[i] == 'LANE_FOLLOW' and conf[i] >= 0.30 and math.isfinite(ey[i])) for i in range(start_idx, fin_idx + 1)])
    ey_lf = ey[sl][lf_mask]
    epsi_lf = epsi[sl][lf_mask]
    ey_rmse_cm = float(np.sqrt(np.mean(ey_lf ** 2)) * 100.0) if len(ey_lf) else float('nan')
    ey_max_cm = float(np.max(np.abs(ey_lf)) * 100.0) if len(ey_lf) else float('nan')
    epsi_rmse_deg = float(math.degrees(np.sqrt(np.mean(epsi_lf ** 2)))) if len(epsi_lf) else float('nan')

    # Lane switch segments
    sw_durs: list[float] = []
    sw_min_tofs: list[float] = []
    in_sw = False
    sw_t0 = 0.0
    sw_tofs: list[float] = []
    for i in range(start_idx, fin_idx + 1):
        if states[i] in ('SWITCH_INITIATE', 'SWITCH_TRANSITION'):
            if not in_sw:
                in_sw = True
                sw_t0 = t[i]
                sw_tofs = []
            if math.isfinite(obs_dist[i]) and obs_dist[i] < 3.0:
                sw_tofs.append(obs_dist[i])
        elif in_sw:
            sw_durs.append(float(t[i] - sw_t0))
            sw_min_tofs.append(min(sw_tofs) if sw_tofs else float('nan'))
            in_sw = False

    valid_tofs = obs_dist[sl][np.isfinite(obs_dist[sl]) & (obs_dist[sl] < 3.0)]
    min_tof_m = float(np.min(valid_tofs)) if len(valid_tofs) else float('nan')

    # EKF vs raw odom agreement (if odom_x/odom_y present)
    ekf_odom_diff_cm = float('nan')
    if np.all(np.isfinite(odom_x[sl])) and np.all(np.isfinite(odom_y[sl])):
        ekf_odom_diff_cm = float(
            np.sqrt(np.mean((ekf_x[sl] - odom_x[sl]) ** 2 + (ekf_y[sl] - odom_y[sl]) ** 2)) * 100.0
        )

    transitions = []
    for st in states[sl]:
        if not transitions or transitions[-1] != st:
            transitions.append(st)

    summary = {
        'run_id': run_id,
        'status': final_state,
        'completion_time_s': round(duration_s, 3) if math.isfinite(duration_s) else '',
        'ekf_distance_m': round(s_dist, 3),
        'ey_rmse_cm': round(ey_rmse_cm, 2) if math.isfinite(ey_rmse_cm) else '',
        'ey_max_cm': round(ey_max_cm, 2) if math.isfinite(ey_max_cm) else '',
        'epsi_rmse_deg': round(epsi_rmse_deg, 2) if math.isfinite(epsi_rmse_deg) else '',
        'num_switches': len(sw_durs),
        'sw1_dur_s': round(sw_durs[0], 2) if len(sw_durs) > 0 else '',
        'sw2_dur_s': round(sw_durs[1], 2) if len(sw_durs) > 1 else '',
        'sw1_min_tof_m': round(sw_min_tofs[0], 3) if len(sw_min_tofs) > 0 and math.isfinite(sw_min_tofs[0]) else '',
        'sw2_min_tof_m': round(sw_min_tofs[1], 3) if len(sw_min_tofs) > 1 and math.isfinite(sw_min_tofs[1]) else '',
        'min_measured_tof_m': round(min_tof_m, 3) if math.isfinite(min_tof_m) else '',
        'ekf_vs_raw_odom_rmse_cm': round(ekf_odom_diff_cm, 2) if math.isfinite(ekf_odom_diff_cm) else '',
        'max_ekf_vx_mps': round(float(np.nanmax(np.abs(ekf_vx[sl]))), 3),
        'max_ekf_wz_radps': round(float(np.nanmax(np.abs(ekf_wz[sl]))), 3),
        'fsm_transitions': ' -> '.join(transitions),
    }
    series = {
        't': t[sl] - t[start_idx],
        'ekf_x': ekf_x[sl], 'ekf_y': ekf_y[sl], 'ekf_vx': ekf_vx[sl], 'ekf_wz': ekf_wz[sl],
        'ey': ey[sl] * 100.0, 'epsi': np.degrees(epsi[sl]),
        'cmd_v': cmd_v[sl], 'cmd_w': cmd_w[sl], 'obs_dist': obs_dist[sl],
    }
    return summary, series


def plot_run(run_id: str, series: dict[str, np.ndarray], out_png: str) -> None:
    fig, axes = plt.subplots(3, 1, figsize=(10, 7.5), sharex=True)
    t = series['t']

    axes[0].plot(t, series['ey'], label='Camera $e_y$ [cm]', color='#2563eb', lw=1.5)
    axes[0].axhline(4.25, color='#dc2626', ls='--', lw=1.0, label='Inner tape margin (±4.25 cm)')
    axes[0].axhline(-4.25, color='#dc2626', ls='--', lw=1.0)
    axes[0].set_ylabel('Lateral Error [cm]')
    axes[0].set_title(f'Physical Run Analysis: {run_id}')
    axes[0].grid(True, alpha=0.3)
    axes[0].legend(loc='upper right', fontsize=8)

    axes[1].plot(t, series['ekf_vx'], label='EKF $v_x$ [m/s]', color='#16a34a', lw=1.5)
    if np.any(np.isfinite(series['cmd_v'])):
        axes[1].plot(t, series['cmd_v'], label='Cmd $v$ [m/s]', color='#16a34a', ls='--', alpha=0.7)
    ax1b = axes[1].twinx()
    ax1b.plot(t, series['ekf_wz'], label='EKF $\\omega_z$ [rad/s]', color='#d97706', lw=1.3)
    axes[1].set_ylabel('Linear v [m/s]')
    ax1b.set_ylabel('Yaw Rate [rad/s]')
    axes[1].grid(True, alpha=0.3)
    axes[1].legend(loc='upper left', fontsize=8)
    ax1b.legend(loc='upper right', fontsize=8)

    tof = np.where(series['obs_dist'] < 2.0, series['obs_dist'], np.nan)
    axes[2].plot(t, tof, label='Measured ToF Range [m] (not geometric OBB clearance)', color='#9333ea', lw=1.4)
    axes[2].set_ylabel('Measured ToF [m]')
    axes[2].set_xlabel('Elapsed Time [s]')
    axes[2].set_ylim(0.0, 1.5)
    axes[2].grid(True, alpha=0.3)
    axes[2].legend(loc='upper right', fontsize=8)

    fig.tight_layout()
    fig.savefig(out_png, dpi=150)
    plt.close(fig)


def main() -> None:
    parser = argparse.ArgumentParser(description='Extract metrics & plots from physical AMR CSV logs.')
    parser.add_argument('--csv-dir', required=True, help='Folder containing physical run CSV files')
    parser.add_argument('--out-dir', required=True, help='Output directory for summary CSV & PNG plots')
    args = parser.parse_args()

    os.makedirs(args.out_dir, exist_ok=True)
    csvs = sorted(glob.glob(os.path.join(args.csv_dir, '*.csv')))
    if not csvs:
        print(f'No CSV files found in {args.csv_dir}')
        return

    summaries = []
    for path in csvs:
        if os.path.basename(path).startswith('summary'):
            continue
        summary, series = analyze_csv(path)
        summaries.append(summary)
        if series:
            plot_run(summary['run_id'], series, os.path.join(args.out_dir, f"{summary['run_id']}.png"))

    out_csv = os.path.join(args.out_dir, 'summary_metrics.csv')
    with open(out_csv, 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=list(summaries[0].keys()))
        w.writeheader()
        w.writerows(summaries)

    print(f'Processed {len(summaries)} CSV run(s) -> {out_csv}')
    for s in summaries:
        print(
            f"  {s['run_id']:30s} | {s['status']:14s} | t={str(s['completion_time_s']):>6s}s | "
            f"e_y={str(s['ey_rmse_cm']):>5s} cm | min_ToF={str(s['min_measured_tof_m']):>5s} m"
        )


if __name__ == '__main__':
    main()
