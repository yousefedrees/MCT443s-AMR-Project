# Simulation Results, 3-Run Benchmarks & Performance Analysis (Sections 7 & 9.1.9–9.1.11)

> **Evaluation Stack:** ROS 2 Jazzy · Gazebo Harmonic (`gz-sim 8`, 1 ms physics) · 4WD Skid-Steer AMR (`3.553 kg`, `29.5 cm` wide)  
> **Motor Envelope:** 4× **GA25-370 (JGA25-370) 12V 250 RPM (1:34)** (`v_no-load = 1.10 m/s`, `v_cruise = 0.95 m/s`, `v_cap = 1.05 m/s`, `a_max = 1.8 m/s²`)  
> **Raw Summary Data:** [benchmark_summary.csv](benchmark_summary.csv)

---

## 1. Competition Benchmark Summary (Section 7.3 — Best of 3 Runs)

Following Section 7.3 (*3 runs per task; ranked by combined best completion time with zero tape-touch penalties*), three consecutive trials were executed for both **Task 1** and **Task 2** in **Fast Mode (`0.95 / 0.60 m/s`)**, alongside **Safe Mode (`0.35 / 0.25 m/s`)** reference runs — all using the same 4× GA25-370 motor physics in Gazebo.

| Run ID | Task | Mode | Status | Completion Time [s] | Final GT `x` [m] | Outer Tape Touches | Wheel `y` Bounds [m] | Lane-Switch Overshoot (Sw 1 / Sw 2) | Min Obstacle Clearance (Obs 1 / Obs 2) | Lateral RMSE (`LANE_FOLLOW`) | EKF Pos RMSE | Raw Odom Pos RMSE |
|---|---:|---|---|---:|---:|---:|---|---|---|---|---:|---:|
| `task1_fast_run1` | 1 | Fast (`0.95 m/s`) | `FINISHED` | `10.940` | `10.038` | **0** | `[-0.148, +0.152]` | N/A | N/A | `2.61 mm` | `18.7 mm` | `7.5 mm` |
| `task1_fast_run2` | 1 | Fast (`0.95 m/s`) | `FINISHED` | **`10.920`** | `10.036` | **0** | `[-0.148, +0.152]` | N/A | N/A | `2.70 mm` | `17.3 mm` | `7.8 mm` |
| `task1_fast_run3` | 1 | Fast (`0.95 m/s`) | `FINISHED` | `10.942` | `10.040` | **0** | `[-0.148, +0.152]` | N/A | N/A | `2.60 mm` | `16.8 mm` | `7.3 mm` |
| `task2_fast_run1` | 2 | Fast (`0.95 / 0.60`) | `FINISHED` | **`13.139`** | `10.037` | **0** | `[-0.161, +0.567]` | **`+6.0 mm` / `+2.0 mm`** | **`7.7 cm` / `6.8 cm`** | `5.12 mm` | `19.3 mm` | `92.5 mm` |
| `task2_fast_run2` | 2 | Fast (`0.95 / 0.60`) | `FINISHED` | `13.140` | `10.039` | **0** | `[-0.161, +0.567]` | **`+6.0 mm` / `+2.0 mm`** | **`6.5 cm` / `6.8 cm`** | `4.99 mm` | `19.2 mm` | `91.8 mm` |
| `task2_fast_run3` | 2 | Fast (`0.95 / 0.60`) | `FINISHED` | `13.141` | `10.039` | **0** | `[-0.161, +0.567]` | **`+5.9 mm` / `+2.1 mm`** | **`7.7 cm` / `6.7 cm`** | `5.09 mm` | `19.0 mm` | `92.2 mm` |
| `task1_safe_ref` | 1 | Safe (`0.35 m/s`) | `FINISHED` | `28.860` | `10.032` | **0** | `[-0.148, +0.148]` | N/A | N/A | `0.60 mm` | `6.4 mm` | `2.8 mm` |
| `task2_safe_ref` | 2 | Safe (`0.35 / 0.25`) | `FINISHED` | `33.579` | `10.033` | **0** | `[-0.168, +0.568]` | **`+6.9 mm` / `+1.5 mm`** | **`13.4 cm` / `12.7 cm`** | `1.58 mm` | `14.8 mm` | `82.2 mm` |

### Key Competition Score Summary (Safe Mode vs. Fast Mode)

| Metric | Safe Mode (`0.35 / 0.25 m/s`) | Fast Mode (`0.95 / 0.60 m/s`, Best of 3) | Improvement vs. Safe Mode |
|---|---:|---:|---:|
| **Task 1 Best Time** | `28.86 s` | **`10.92 s`** | **−62.2% (2.64× faster)** |
| **Task 2 Best Time** | `33.58 s` | **`13.14 s`** | **−60.9% (2.56× faster)** |
| **Combined Best Score (T1 + T2)** | `62.44 s` | **`24.06 s`** | **−61.5% (2.60× faster)** |
| **Outer Tape Touches (Sec. 7.2)** | `0` | **`0`** (`≥ 2.32 cm` margin both sides) | Zero penalty points |
| **Task 2 Peak Switch Overshoot** | `+6.9 mm` / `+1.5 mm` | **`+6.0 mm` (Sw 1) / `+2.0 mm` (Sw 2)** | Critically damped entry |

![Completion Time Benchmark Comparison](figures/fig5_benchmark_comparison.png)

---

## 2. Task 1 Analysis: Single-Lane Following

- Across all 3 fast trials, completion time repeatability was within **22 ms** (`10.920–10.942 s`) and final stopping position was `10.036–10.040 m` (cleanly crossing the `10.0 m` finish line).
- Peak wheel-edge excursion stayed inside `[-0.148, +0.152] m` vs. tape inner edges at `±0.190 m` (**≥ 3.8 cm clearance on both sides**).
- Lateral centerline tracking RMSE was **`2.6–2.7 mm`** in Fast Mode (`0.95 m/s`) and **`0.60 mm`** in Safe Mode (`0.35 m/s`).

![Task 1 Lane Following Performance](figures/fig1_task1_performance.png)

---

## 3. Task 2 Analysis: Obstacle Avoidance & Low-Overshoot Lane Switching

- Both lane switches were triggered strictly by the live ToF sensor (`/perception/obstacle_state.detected` at `≤ 1.00 m`) with **zero hardcoded positions**:
  - **Switch 1 (`+1 → -1`, Right → Left):** triggered approaching Obstacle 1 (`4 m`, right lane); cleared obstacle by **`6.5–7.7 cm`** and settled into the left lane with only **`+5.9–6.0 mm` overshoot**.
  - **Switch 2 (`-1 → +1`, Left → Right):** triggered approaching Obstacle 2 (`8 m`, left lane); cleared obstacle by **`6.7–6.8 cm`** and settled back into the right lane with only **`+2.0–2.1 mm` overshoot**.
- **4WD skid-steer overshoot damping:** To compensate for 4WD lateral tire scrub ($b_{\text{eff}} > b$) and avoid entry over-steering, `control_node` combines 4WD ICR curvature feedforward (`switch_ff_scale = 1.22`), critically damped switch gains (`k_psi_switch = 5.6`, `k_e_switch = 2.1`, `k_w_switch = 1.5`), and early EKF-to-camera blending (`u ≥ 0.55`), holding switch overshoot to **`+6.0 mm / +2.0 mm`** with **`≥ 2.32 cm`** outer-tape clearance on both sides.

![Task 2 2D Trajectory, Swept Tire Envelope & EKF vs Raw Odom](figures/fig2_task2_trajectory.png)

![Task 2 Control Signals, ToF Range & FSM Timeline](figures/fig3_task2_control_and_fsm.png)

---

## 4. State Estimation Analysis: EKF vs. Raw 4WD Skid-Steer Odometry

In 4WD skid-steer turning, lateral tire scrub produces substantial encoder slip. Comparing raw wheel odometry (`/wheel/odom_raw`) against the 50 Hz `robot_localization` EKF (`/odometry/filtered`, fusing wheel $v_x$ + IMU gyroscope $\omega_z$):
- **Task 2 Fast Mode:** Raw odometry drifted to **`92.2 mm` average RMSE** (peaking `> 12 cm` laterally after the two turns), whereas EKF maintained **`19.2 mm` RMSE** (**4.8× improvement**) and **`0.30°` yaw RMSE**.
- **Task 2 Safe Mode:** Raw odometry drifted to **`82.2 mm` RMSE**, whereas EKF maintained **`14.8 mm` RMSE** (**5.6× improvement**) and **`0.25°` yaw RMSE**.

![EKF vs Raw Odometry Localization Error](figures/fig4_ekf_vs_raw_odom.png)

---

## 5. Live Computer-Vision BEV Perception & Environment Visualization

Captured directly from `/perception/debug_image` during live Gazebo runs (left panel: raw OV5647 camera with yellow BEV ROI trapezoid and HUD; right panel: metric ground-plane BEV with cyan segmented tape mask, green active boundaries, yellow estimated centerline, orange `e_y` vector):

| Task 1 — Single-Lane Following | Task 2 — Two-Lane Following | Task 2 — Mid-Switch Perception |
|---|---|---|
| ![Task 1 BEV](figures/bev_task1_lane_follow.png) | ![Task 2 BEV](figures/bev_task2_lane_follow.png) | ![Task 2 Switch BEV](figures/bev_task2_lane_switch.png) |

In addition, `env_viz_node` continuously published live RViz2 environment markers (`/viz/environment_markers`: 3D lane corridor, obstacle box, HUD) and trajectory comparisons (`/viz/ekf_path`, `/viz/raw_odom_path`) at `10 Hz` across all 8 benchmark trials (`rviz:=true` via `amr_sim/rviz/sim_demo.rviz`).
