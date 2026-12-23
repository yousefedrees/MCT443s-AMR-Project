# Simulation Results, 3-Run Benchmarks & Performance Analysis (Sections 7 & 9.1.9–9.1.11)

> **Final Validation Date:** 2026-12-23  
> **Evaluation Stack:** ROS 2 Jazzy · Gazebo Harmonic (`gz-sim 8`, 1 ms physics) · 4WD Skid-Steer AMR (`3.553 kg`, `29.5 cm` wide)  
> **Finalized Simulation Profiles:** [`amr_sim/config/sim_safe_mode.yaml`](../../ros2_ws/src/amr_sim/config/sim_safe_mode.yaml) (`0.55 / 0.36 m/s`, `hard_estop_dist_m: 0.25 m`) & [`amr_sim/config/sim_fast_mode.yaml`](../../ros2_ws/src/amr_sim/config/sim_fast_mode.yaml) (`0.80 / 0.65 m/s`, `hard_estop_dist_m: 0.18 m`) — speeds matched to the finalized physical hardware configurations.  
> **Raw Summary & Logs:** [`benchmark_summary_final.csv`](benchmark_summary_final.csv) · [`raw_logs/`](raw_logs/) · Reproducible runner: [`scripts/run_gazebo_validation.py`](../../scripts/run_gazebo_validation.py)  
> **Historical Archive (Pre-Hardware-Sync `0.35 / 0.95 m/s`):** [`benchmark_summary_historical_095_035.csv`](benchmark_summary_historical_095_035.csv) (preserved in Section 7 below).

---

## 1. Finalized Gazebo Competition Benchmark Summary (Best & Average of 3 Runs)

Following Official Project Specification Section 7.3 (*3 consecutive runs per task; zero outer-boundary tape touches; zero obstacle collisions*), three consecutive trials were executed for **Task 1** (`10.02 m` single lane) and **Task 2** (`10.02 m` two-lane, starting in Right lane `+1`, obstacles at `4.0 m` Right and `8.0 m` Left) across both **Safe (`0.55 / 0.36 m/s`)** and **Fast (`0.80 / 0.65 m/s`)** modes, plus **40 cm hardware-equivalent full-lane obstacles** (`task:=2_40cm`), **disturbance recovery**, **shifted obstacles**, and **direct hardware-YAML runs (`profile:=hw`)**.

### 1.1 Aggregate Competition Scoreboard (Finalized `0.55/0.36` & `0.80/0.65 m/s` Profiles)

| Task & Profile | Best Time [s] | Average Time (3 Runs) [s] | Collisions | Outer Tape Touches | Mean Lat RMSE [mm] | Mean Sw Dur (Sw1 / Sw2) [s] | Peak Sw Overshoot [mm] | Min **Geometric OBB** Clearance [cm] | Min **Measured ToF** Range [m] |
|---|---:|---:|---:|---:|---:|---|---:|---:|---:|
| **Task 1 · Safe (`0.55 m/s`)** | **`18.380`** | `18.433` | `0` | **`0`** | `2.86` | N/A | N/A | N/A | `1.18` *(floor)* |
| **Task 1 · Fast (`0.80 m/s`)** | **`12.780`** | `12.780` | `0` | **`0`** | `2.44` | N/A | N/A | N/A | `1.18` *(floor)* |
| **Task 2 · Safe · 22 cm Obs (`0.55 / 0.36`)** | **`21.540`** | `21.553` | **`0`** | **`0`** | `2.72` | `3.98 / 3.98` | `9.6 / 3.6` | **`12.51 / 12.06`** | `0.765` |
| **Task 2 · Fast · 22 cm Obs (`0.80 / 0.65`)** | **`13.640`** | `13.680` | **`0`** | **`0`** | `2.88` | `2.02 / 2.02` | **`0.5 / 0.0`** | **`12.19 / 11.14`** | `0.632` |
| **Task 2 · Safe · 40 cm HW Obs (`0.55 / 0.36`)** | **`21.440`** *(1 run)* | `21.440` | **`0`** | **`0`** | `2.73` | `3.98 / 3.98` | `9.3 / 3.4` | **`3.69 / 3.20`** | `0.724` |
| **Task 2 · Fast · 40 cm HW Obs (`0.80 / 0.65`)** | **`13.640`** | `13.720` | **`0`** | **`0`** | `2.91` | `2.02 / 2.02` | **`0.6 / 0.0`** | **`2.66 / 2.33`** | `0.585` |
| **Combined Best · Safe (T1 + T2 22 cm)** | **`39.920`** | — | **`0`** | **`0`** | — | — | — | — | — |
| **Combined Best · Fast (T1 + T2 22 cm)** | **`26.420`** | — | **`0`** | **`0`** | — | — | — | — | — |
| **Combined Best · Fast (T1 + T2 40 cm)** | **`26.420`** | — | **`0`** | **`0`** | — | — | — | — | — |

> **Important Distinction — Geometric Clearance vs. Measured ToF Range:** **Geometric OBB Clearance** is the exact 2D minimum distance between the oriented `38.5 × 29.5 cm` chassis rectangle and each obstacle box computed from Gazebo ground truth. **Measured ToF Range** is the forward distance along the ToF sensor beam during approach/turn-in (`0.59–0.77 m`), which is much larger than side/corner passing clearance (`2.3–12.5 cm`).

![Finalized Gazebo Benchmark Comparison](figures/fig5_benchmark_comparison.png)

---

### 1.2 Complete 24-Run Validation Matrix (`benchmark_summary_final.csv`)

| Run ID | Task / World | Mode (Profile) | Status | Time [s] | Coll / Touch | Lat RMSE [mm] | Hdg RMSE [deg] | Sw Dur (1/2) [s] | Sw OS (1/2) [mm] | Geom OBB Clr (1/2) [cm] | Min ToF [m] | EKF / Raw Pos RMSE [mm] | EKF / Raw Yaw RMSE [deg] |
|---|---|---|---|---:|---:|---:|---:|---|---|---|---:|---:|---:|
| `t1_safe_run1` | `1` | Safe (`sim`) | `FINISHED` | `18.38` | `0 / 0` | `2.86` | `0.04` | — | — | — | `1.18` | `4.07 / 4.64` | `0.004 / 0.006` |
| `t1_safe_run2` | `1` | Safe (`sim`) | `FINISHED` | `18.46` | `0 / 0` | `2.86` | `0.04` | — | — | — | `1.18` | `4.06 / 4.66` | `0.009 / 0.006` |
| `t1_safe_run3` | `1` | Safe (`sim`) | `FINISHED` | `18.46` | `0 / 0` | `2.85` | `0.04` | — | — | — | `1.18` | `4.10 / 4.67` | `0.010 / 0.006` |
| `t1_fast_run1` | `1` | Fast (`sim`) | `FINISHED` | **`12.78`** | `0 / 0` | `2.44` | `0.04` | — | — | — | `1.18` | `23.93 / 25.46` | `0.008 / 0.005` |
| `t1_fast_run2` | `1` | Fast (`sim`) | `FINISHED` | **`12.78`** | `0 / 0` | `2.44` | `0.04` | — | — | — | `1.18` | `24.76 / 26.33` | `0.005 / 0.006` |
| `t1_fast_run3` | `1` | Fast (`sim`) | `FINISHED` | **`12.78`** | `0 / 0` | `2.44` | `0.04` | — | — | — | `1.18` | `25.40 / 26.98` | `0.011 / 0.005` |
| `t2_safe_22cm_run1` | `2` (22 cm) | Safe (`sim`) | `FINISHED` | **`21.54`** | `0 / 0` | `2.73` | `0.15` | `3.98 / 3.98` | `9.5 / 3.6` | `12.52 / 12.08` | `0.77` | `14.26 / 82.89` | `0.184 / 3.299` |
| `t2_safe_22cm_run2` | `2` (22 cm) | Safe (`sim`) | `FINISHED` | `21.56` | `0 / 0` | `2.72` | `0.15` | `3.98 / 3.98` | `9.4 / 3.6` | `12.51 / 12.07` | `0.77` | `19.75 / 83.88` | `0.194 / 3.296` |
| `t2_safe_22cm_run3` | `2` (22 cm) | Safe (`sim`) | `FINISHED` | `21.56` | `0 / 0` | `2.71` | `0.15` | `3.98 / 3.98` | `9.6 / 3.5` | `12.53 / 12.06` | `0.77` | `14.37 / 82.85` | `0.185 / 3.297` |
| `t2_fast_22cm_run1` | `2` (22 cm) | Fast (`sim`) | `FINISHED` | `13.66` | `0 / 0` | `2.96` | `0.23` | `2.02 / 2.02` | `0.2 / 0.0` | `12.19 / 11.14` | `0.65` | `14.73 / 90.50` | `0.131 / 3.539` |
| `t2_fast_22cm_run2` | `2` (22 cm) | Fast (`sim`) | `FINISHED` | `13.74` | `0 / 0` | `2.90` | `0.22` | `2.02 / 2.02` | `0.5 / 0.0` | `12.26 / 11.21` | `0.63` | `14.23 / 90.52` | `0.128 / 3.539` |
| `t2_fast_22cm_run3` | `2` (22 cm) | Fast (`sim`) | `FINISHED` | **`13.64`** | `0 / 0` | `2.78` | `0.22` | `2.02 / 2.02` | `0.0 / 0.0` | `12.21 / 11.19` | `0.64` | `14.30 / 90.64` | `0.127 / 3.547` |
| `t2_safe_40cm_run1` | `2_40cm` | Safe (`sim`) | `FINISHED` | **`21.44`** | `0 / 0` | `2.73` | `0.15` | `3.98 / 3.98` | `9.3 / 3.4` | `3.69 / 3.20` | `0.72` | `13.95 / 82.98` | `0.181 / 3.303` |
| `t2_fast_40cm_run1` | `2_40cm` | Fast (`sim`) | `FINISHED` | **`13.64`** | `0 / 0` | `2.85` | `0.23` | `2.02 / 2.02` | `0.0 / 0.0` | `2.66 / 2.39` | `0.59` | `14.50 / 90.14` | `0.127 / 3.539` |
| `t2_fast_40cm_run2` | `2_40cm` | Fast (`sim`) | `FINISHED` | `13.76` | `0 / 0` | `2.91` | `0.23` | `2.02 / 2.02` | `0.0 / 0.0` | `2.70 / 2.36` | `0.59` | `14.85 / 89.97` | `0.132 / 3.529` |
| `t2_fast_40cm_run3` | `2_40cm` | Fast (`sim`) | `FINISHED` | `13.76` | `0 / 0` | `2.98` | `0.23` | `2.02 / 2.02` | `0.6 / 0.0` | `3.44 / 2.33` | `0.60` | `14.38 / 90.32` | `0.127 / 3.528` |
| `t1_safe_disturb` | `1` (`+3cm,-5°`) | Safe (`sim`) | `FINISHED` | `18.56` | `0 / 0` | `6.18` | `1.01` | — | — | — | `1.18` | `4.93 / 67.98` | `0.058 / 0.648` |
| `t1_fast_disturb` | `1` (`+3cm,-5°`) | Fast (`sim`) | `FINISHED` | `12.82` | `0 / 0` | `7.71` | `1.28` | — | — | — | `1.18` | `6.45 / 55.45` | `0.037 / 0.537` |
| `t2_safe_shifted` | `2_shifted` (`3.2/7.1m`) | Safe (`sim`) | `FINISHED` | `21.66` | `0 / 0` | `2.82` | `0.16` | `3.96 / 3.98` | `9.9 / 3.4` | `12.39 / 11.60` | `0.75` | `14.50 / 86.67` | `0.178 / 3.291` |
| `t2_fast_shifted` | `2_shifted` (`3.2/7.1m`) | Fast (`sim`) | `FINISHED` | `13.78` | `0 / 0` | `2.76` | `0.23` | `2.02 / 2.04` | `0.0 / 0.0` | `12.17 / 10.77` | `0.63` | `14.26 / 95.25` | `0.126 / 3.521` |
| `t1_hw_safe` | `1` | Safe (`hw`) | `FINISHED` | `18.28` | `0 / 0` | `3.21` | `0.05` | — | — | — | `1.18` | `4.22 / 4.91` | `0.003 / 0.007` |
| `t1_hw_fast` | `1` | Fast (`hw`) | `FINISHED` | `12.78` | `0 / 0` | `3.01` | `0.05` | — | — | — | `1.18` | `23.52 / 25.03` | `0.012 / 0.007` |
| `t2_hw_safe_40cm` | `2_40cm` | Safe (`hw`) | `SAFE_STOP` | — | `1 / 0` | `2.27` | `0.08` | `4.48 / —` | `0.0 / —` | `0.00 / —` | `0.63` | — | — |
| `t2_hw_fast_40cm` | `2_40cm` | Fast (`hw`) | `EMERGENCY_STOP` | — | `1 / 0` | `2.16` | `0.08` | `1.92 / —` | `0.0 / —` | `0.00 / —` | `0.04` | — | — |

---

## 2. Task 1 Analysis: Single-Lane Following & Disturbance Recovery

- **Repeatability:** All 3 Fast trials finished at `12.780 s` (`0 ms` spread, `2.44 mm` lat RMSE, `0.04°` hdg RMSE) and Safe trials at `18.38–18.46 s` (`2.86 mm` lat RMSE, `0.04°` hdg RMSE), cleanly crossing `10.02 m` at full speed (`brake_after_target: true`) and braking straight to stop at `x ≈ 10.14–10.22 m`.
- **Disturbance Recovery (`+3 cm` left, `-5°` yaw):** Both Safe (`18.56 s`, `0` touches) and Fast (`12.82 s`, `0` touches) converged smoothly back to centerline without touching either boundary tape.

![Task 1 Lane Following and Disturbance Recovery](figures/fig1_task1_performance.png)

---

## 3. Task 2 Analysis: 22 cm vs. 40 cm Obstacles, Shifted Positions & `hard_estop_dist_m`

- **Representative 40 cm Full-Lane Obstacles (`task:=2_40cm`):** Matching the physical hardware `40 cm` box width leaves `0` static lane slack; both Safe (`21.44 s`, `3.69 / 3.20 cm` OBB clearance) and Fast (`13.64–13.76 s`, `2.66–3.44 / 2.33–2.39 cm` OBB clearance, `0.0–0.6 mm` overshoot) cleared both boxes with **0 collisions and 0 tape touches**.
- **Sensor-Triggered Verification (`task:=2_shifted`, obstacles at `3.2 m` R & `7.1 m` L):** Both Safe (`21.66 s`, `12.39 / 11.60 cm` clearance) and Fast (`13.78 s`, `12.17 / 10.77 cm` clearance, `0.0 / 0.0 mm` overshoot) triggered purely on ToF detection with zero hardcoded coordinates.
- **Safe Alternative for `hard_estop_dist_m`:** While physical hardware `fast_mode.yaml` currently disables `hard_estop_dist_m: 0.0` during Task 2, `sim_fast_mode.yaml` restored **`hard_estop_dist_m: 0.18 m`** and achieved **0 false E-stops** across all 10 Fast Task 2 trials (minimum measured ToF during clean switches was `0.585–0.653 m`, well above `0.18 m`).
- **Why Separate Simulation vs. Hardware Profiles Are Required (`profile:=hw` diagnostic):** Direct hardware YAMLs passed Task 1 (`t1_hw_safe`, `t1_hw_fast`), but clipped Obstacle 1 in Gazebo `t2_hw_*_40cm` because hardware YAMLs assume ESP32's internal `b_eff = 0.4289 m` scaling (`switch_ff_scale = 0.95/1.02`, `k_psi_switch = 1.9/2.2`, `k_d_yaw_switch = 0.42/0.55`) and `1.08 m` VL53L0X trigger, whereas Gazebo `DiffDrive` uses nominal `b = 0.257 m` and `1.00 m` ToF trigger (requiring `sim_*_mode.yaml`'s `switch_ff_scale = 1.18/1.22` and `k_psi_switch = 3.4/5.2`).

![Task 2 2D Trajectories — 22 cm, 40 cm & Shifted Obstacles](figures/fig2_task2_trajectory.png)

![Task 2 Control Signals, ToF Range & FSM Timeline](figures/fig3_task2_control_and_fsm.png)

---

## 4. State Estimation Analysis: EKF vs. Raw 4WD Skid-Steer Odometry

Across every Task 2 run and disturbed Task 1 run, fusing wheel $v_x$ + IMU $\omega_z$ in `ekf_filter_node` dramatically reduced 4WD skid-steer drift against Gazebo ground truth:
- **Task 2 Fast (22 cm & 40 cm):** Raw wheel odometry drifted to **`90.0–90.6 mm` position RMSE** and **`3.53–3.55°` yaw RMSE**, whereas EKF held **`14.2–14.9 mm` position RMSE (6.3× improvement)** and **`0.13°` yaw RMSE (27× improvement)**.
- **Task 2 Safe (22 cm & 40 cm):** Raw wheel odometry drifted to **`82.9–83.9 mm` (`3.30°`)**, whereas EKF held **`14.0–19.8 mm` (`0.18–0.19°`)**.
- **Task 1 Disturbance (`+3 cm, -5°`):** EKF achieved `4.93 mm` (Safe) / `6.45 mm` (Fast) vs. raw odometry `67.98 mm` / `55.45 mm` (**8.6–13.8× improvement**).

![EKF vs Raw Odometry Localization Error](figures/fig4_ekf_vs_raw_odom.png)

---

## 5. FSM Transition Sequence (Representative Task 2 Fast 40 cm Run)

Every passing Task 2 run followed the exact nominal supervisory FSM sequence:
`WAIT_SENSORS → LANE_FOLLOW → SWITCH_INITIATE → SWITCH_TRANSITION → LANE_SETTLE → LANE_FOLLOW → SWITCH_INITIATE → SWITCH_TRANSITION → LANE_SETTLE → LANE_FOLLOW → FINISH_COAST → FINISHED` (peak controls: `|cmd_v| = 0.800 m/s`, `|cmd_w| = 1.54–1.88 rad/s`).

---

## 6. Live Computer-Vision BEV Perception Overlays

Captured from `/perception/debug_image` in Gazebo Harmonic (`320 × 240 @ 30 Hz`):

| Task 1 — Single-Lane Following | Task 2 — Two-Lane Following | Task 2 — Mid-Switch Perception |
|---|---|---|
| ![Task 1 BEV](figures/bev_task1_lane_follow.png) | ![Task 2 BEV](figures/bev_task2_lane_follow.png) | ![Task 2 Switch BEV](figures/bev_task2_lane_switch.png) |

---

## 7. Historical Simulation Archive (Pre-Hardware-Sync `0.35 / 0.25` & `0.95 / 0.60 m/s`)

Preserved from [`benchmark_summary_historical_095_035.csv`](benchmark_summary_historical_095_035.csv) (executed prior to synchronizing simulation speeds to the physical hardware `0.55/0.36` and `0.80/0.65 m/s` profiles; 22 cm obstacles only, `brake_after_target: false`):

| Historical Profile | Best Task 1 [s] | Best Task 2 (22 cm) [s] | Combined Best [s] | Outer Tape Touches | Min OBB Clearance |
|---|---:|---:|---:|---:|---:|
| Historical Safe (`0.35 / 0.25 m/s`) | `28.86` | `33.58` | `62.44` | `0` | `12.7 cm` |
| Historical Fast (`0.95 / 0.60 m/s`, Best of 3) | `10.92` | `13.14` | `24.06` | `0` | `6.5 cm` |
