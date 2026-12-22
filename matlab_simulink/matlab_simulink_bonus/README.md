# MCT443s AMR — MATLAB/Simulink Bonus Implementation (Role 5)

> **Course:** MCT443s Design of Autonomous Systems — Optional Bonus (Official PDF Sections 1, 5.7, 7.4, 9.2)  
> **Role:** Role 5 — Control & Simulink Bonus (Subteam C / M6 · Target Git Branch: `subteam-c-control`)  
> **Platform Modeled:** 4WD Skid-Steer AMR (`0.385 × 0.295 × 0.2415 m`, `3.553 kg`, 4× GA25-370 12 V 250 RPM, ESP32 + Hiwonder SA8870C + OV5647 + MPU6050 + VL53L0X)  
> **Portability:** Both `.slx` models run with **base MATLAB + Simulink only** (no Stateflow, ROS Toolbox, or Control System Toolbox license required to open or simulate).

---

## 1. Purpose of the MATLAB/Simulink Bonus Work

This self-contained package delivers the optional **MATLAB/Simulink** simulation, controller tuning, linearized stability analysis, and parameter handoff assigned to **Role 5 (Subteam C / M6)** without modifying any existing file in the ROS 2 repository. Specifically, it:

1. Simulates **Task 1 (Single-Lane Following)** and **Task 2 (Sensor-Triggered Obstacle Avoidance with Lane Switching)** using the robot's actual 4WD skid-steer parameters, sensor mounting geometry, and frozen ROS 2 topic contract.
2. Evaluates and compares the team's **Stanley + EKF yaw-rate damping** controller against systematically tuned classical **PD / PID / PD+Heading** controllers.
3. Provides **linearized stability and robustness analysis** (poles, Bode plots, gain/phase/delay margins, and sensitivity to actuator yaw lag `τ_w`, speed `v_0`, and damping `k_d_yaw`).
4. Cross-validates Simulink offline results against the repository's existing **Gazebo Harmonic** benchmarks and **physical 8 m hardware** validation reports.
5. Delivers verified, schema-matched **`safe_mode.yaml`** and **`fast_mode.yaml`** proposals for Role 3 review.

---

## 2. How the Implementation Satisfies the Official & Team Requirements

| Requirement | Source & Page | How Satisfied |
|---|---|---|
| Optional MATLAB/Simulink vehicle/controller/full-task simulation | Official PDF Sec. 1 (p. 1), Sec. 5.7 (p. 4), Sec. 7.4 (p. 4) | Full closed-loop `task1_lane_follow.slx` and `task2_avoidance.slx` with 66 total automated test runs (33 Task 1 + 33 Task 2). |
| Task 1: straight `40 cm × 10 m` single lane (lateral, heading, speed control) | Official PDF Sec. 4.1 (p. 2) | `task1_lane_follow.slx` tracks `y = 0` over `10.0 m`, modeling `2 cm` black tape (inner edges `±0.190 m`), error-adaptive velocity, finish heading-hold coasting, and `brake_after_target`. |
| Task 2: `10 m` two-lane (`40 cm` each), obstacles at `4 m` R & `8 m` L, start R → L → R, **sensor-triggered** | Official PDF Sec. 4.2 (pp. 2–3), Sec. 8 (p. 5) | `task2_avoidance.slx` triggers switches strictly on filtered virtual ToF `ObstacleStateBus.detected`; controller never reads `scen.obstacles`. Verified with shifted positions (`3.1 m` R, `7.2 m` L). |
| Motion control (PID / Pure Pursuit / Stanley) | Official PDF Sec. 5.5 (p. 3); Team Guide pp. 1, 3 | Implements `control_node.py`'s Stanley + yaw-rate damping law alongside selectable classical PD / PID / PD+Heading in Task 1. |
| Stability analysis & RMSE/overshoot report plots | Team Guide Role 5 (pp. 1, 3) | `analysis/stability_analysis.m`, `analysis/tune_controllers.m`, CSV tables, and 10 high-DPI figures + 6 exported Simulink block-diagram PNGs. |
| `safe_mode.yaml` & `fast_mode.yaml` handoff to Role 3 | Team Guide p. 3; Official PDF Sec. 7.4 (p. 4) | Proposed files + diff/rationale inside `integration_parameters/` (original ROS 2 configs untouched). |
| Organized folder & README in repository | Official PDF Sec. 9.2 (p. 6) | All generated files isolated inside `matlab_simulink_bonus/` using relative paths. |

---

## 3. Role of Every Generated File

```text
matlab_simulink_bonus/
├── README.md                                        # This documentation (15 sections)
├── run_all.m                                        # Master 7-stage pipeline runner (reproduces all CSVs & figures)
├── common/
│   ├── load_amr_params.m                            # Single source of truth for robot, track, plant, sensor, ctrl & PID params
│   ├── define_ros2_buses.m                          # Simulink.Bus definitions mirroring frozen ROS 2 messages
│   ├── register_param_buses.m                       # Converts numeric parameter structs into typed Simulink.Bus objects
│   ├── configure_simulink_cache.m                   # Redirects slprj/*.slxc into matlab_simulink_bonus/build_cache/
│   ├── set_mlfn_script.m                            # Programmatic MATLAB Function block helper (no Stateflow license needed)
│   ├── add_amr_plant_subsystem.m                    # Shared minimal 4WD skid-steer IK/FK + actuator-lag plant builder
│   ├── add_lane_perception_subsystem.m              # Shared 30 Hz virtual /perception/lane_state subsystem
│   ├── add_odom_interface_subsystem.m               # Shared 50 Hz virtual /odometry/filtered + raw liveness subsystem
│   ├── compute_obb_clearance.m                      # Exact 2D OBB-vs-AABB distance & swept 4-wheel tape-touch checker
│   ├── fsm_state_name.m                             # Maps numeric FSM codes (0..8) to control_node.py state names
│   ├── plot_robot_footprint.m                       # Draws oriented rectangular robot outline on 2D plots
│   ├── export_model_diagrams.m                      # Exports crisp PNG screenshots of both Simulink models
│   └── ros2_adapter_template.m                      # Offline ROS Toolbox bridge template for amr_interfaces (not tested live)
├── task1_lane_follow/
│   ├── task1_lane_follow.slx                        # Task 1 Simulink model (base MATLAB + Simulink)
│   ├── parameters/task1_scenarios.m                 # 13 configurable Task 1 scenario cases (disturbances, noise, E-stop, faults)
│   ├── supporting_scripts/
│   │   ├── build_task1_model.m                      # Reproducible builder for task1_lane_follow.slx
│   │   ├── init_task1.m                             # Loads params, buses & scenario (called by PreLoadFcn)
│   │   ├── evaluate_task1_metrics.m                 # Computes RMSE, overshoot, settling time, tape margin, effort
│   │   └── run_task1_simulations.m                  # Executes 33-run Task 1 matrix & saves CSV/MAT/fig1–fig3
│   └── results/                                     # task1_metrics_summary.csv, task1_results.mat
├── task2_obstacle_avoidance/
│   ├── task2_avoidance.slx                          # Task 2 Simulink model (structured MATLAB Function 9-state FSM)
│   ├── parameters/task2_scenarios.m                 # 13 configurable Task 2 scenario cases (SDF 0.22 m, HW 0.40 m, ±slip, faults)
│   ├── supporting_scripts/
│   │   ├── build_task2_model.m                      # Reproducible builder for task2_avoidance.slx
│   │   ├── init_task2.m                             # Loads params, buses & scenario (called by PreLoadFcn)
│   │   ├── evaluate_task2_metrics.m                 # Computes OBB clearance, switch timing/overshoot, RMSE, tape touches
│   │   └── run_task2_simulations.m                  # Executes 33-run Task 2 matrix & saves CSV/MAT/fig4–fig6
│   └── results/                                     # task2_metrics_summary.csv, task2_results.mat
├── integration_parameters/
│   ├── safe_mode.yaml                               # Proposed Safe Mode YAML (exact ROS 2 schema, safe_tuned)
│   ├── fast_mode.yaml                               # Proposed Fast Mode YAML (5-param refinement over repo YAML, fast_tuned)
│   └── PARAMETER_HANDOFF_NOTES.md                   # Safe vs. Fast comparison, diff vs. repo YAMLs & rationale
├── analysis/
│   ├── estimate_actuator_lag_from_csv.m             # Read-only FOPDT lag fit on repo bench_step_*.csv & track CSVs
│   ├── tune_controllers.m                           # Documented ITAE + overshoot + margin grid search (PID & Stanley)
│   ├── stability_analysis.m                         # Linearized poles, Bode, GM/PM/DM, lag/speed/damping sweeps
│   ├── test_enhancements.m                          # Standalone sweep for k_soft, FOPDT E-stop & Task 2 stress candidates
│   ├── compare_with_repo_benchmarks.m               # Cross-platform comparison vs. Gazebo CSV & HW reports
│   ├── performance_metrics/                         # stability_margins_summary.csv
│   └── comparisons/                                 # controller_tuning_summary.csv, pid_vs_stanley_task1.csv, simulink_vs_gazebo_vs_hardware.csv, tuning_results.mat
└── figures/
    ├── fig0_actuator_step_identification.png        # Lifted-wheel bench step fits
    ├── fig_stability_analysis.png                   # Bode mag/phase, PM vs tau_w, zeta vs k_d_yaw
    ├── fig_poles_and_speed_margin.png               # Closed-loop poles & PM vs cruise speed
    ├── fig1_task1_safe_vs_fast.png                  # Task 1 Safe vs. Fast noisy disturbance recovery
    ├── fig2_task1_pid_vs_stanley.png                # Task 1 Stanley vs. PD / PID / PD+Heading (clean & noisy)
    ├── fig3_task1_safety_faults.png                 # Task 1 obstacle E-stop, brief glitch, sustained dropout
    ├── fig4_task2_trajectories.png                  # Task 2 2D paths (0.22 m, 0.40 m + slip, shifted 3.1/7.2 m)
    ├── fig5_task2_control_and_fsm.png               # Task 2 v, w, ToF range, and 9-state FSM timeline
    ├── fig6_task2_safety_and_symmetry.png           # Task 2 left-lane start, blocked-lane E-stop, spike rejection
    ├── fig7_cross_platform_benchmark.png            # Simulink vs. Gazebo & Physical HW completion times
    └── simulink_diagrams/                           # 6 exported PNG views of both .slx models & key subsystems
```

*(Note: Running Simulink automatically creates a temporary `matlab_simulink_bonus/build_cache/` folder for `slprj` and `*.slxc` so nothing is written into the original repository. You may delete `build_cache/` before pushing to GitHub.)*

---

## 4. Architecture of Task 1 (`task1_lane_follow.slx`)

![Task 1 Top-Level Simulink Model](figures/simulink_diagrams/task1_top_level.png)

- **Solver:** Fixed-step `ode4` (Runge-Kutta), `FixedStep = 1/300 s` (`0.003333 s`), the exact GCD of the system's `50 Hz`, `30 Hz`, `25 Hz`, and `20 Hz` discrete rates (single-tasking).
- **`Lane_Reference_and_Perception` (30 Hz):** Computes exact robot-frame ROS REP-103 errors (`+X` forward, `+Y` left, `+Z` up) at `X_robot = 0` (`eval_x_m = 0.0` in `lane_vision.yaml`): `e_y = (y_lane - y) / cos(ψ)`, `e_psi = wrap(-ψ)`, smoothed via EMA (`α = 0.75`), with BEV tape cutoff at `x > 9.68 m`, seeded Gaussian noise, and optional NaN/dropout/freeze fault injection. Outputs `LaneStateBus`.
- **`Task1_Obstacle_Sensor` (25 Hz):** Models forward ToF range with `0.60 / 0.80 m` hysteresis (clear unless `scen.t1_obs_enable == 1`). Outputs `ObstacleStateBus`.
- **`Sensor_Odom_Interface` (50 Hz):** Samples pose/twist with seeded noise and optional fault injection (freeze, NaN, covariance spike, raw IMU dropout). Outputs `Odometry2DBus`.
- **`Task1_Safety_and_Controller` (50 Hz):**
  ![Task 1 Controller Subsystem](figures/simulink_diagrams/task1_controller_subsystem.png)
  - `Safety_and_Speed_Supervisor`: Finiteness (NaN/Inf), timeout, covariance, raw IMU/odom liveness, latched Task 1 obstacle E-stop, progress integration, error-adaptive velocity, finish coasting, and `brake_after_target`.
  - `Stanley_Controller` & `PID_Controller`: Selectable via `ctrl.ctrl_type` (`1` = Stanley, `2` = PID).
  - `Command_Slew_Limiter`: Matches `control_node.py` `_slew_limit` (bypassed on E-stop/finish).
- **`AMR_4WD_Plant` (continuous, minimal Role-5 scope):**
  ![4WD Skid-Steer Plant Subsystem](figures/simulink_diagrams/amr_4wd_plant_subsystem.png)
  - 4WD skid-steer IK/FK with ESP32 steering-priority clamping (`dv_turn ≤ 0.75 m/s`), effective scrub ratio `b_cmd / b_true`, rate limiters, optional pure actuator `Transport Delay` (`L_v, L_w`, cleanly bypassed via `Switch` when `delay = 0` for exact zero-warning passthrough), first-order linear/angular lag (`1/(τ_v s + 1)`, `1/(τ_w s + 1)`), and planar kinematics integrators (`x, y, yaw`).
- **`Scopes_and_Logging`:** Logs all signals at `50 Hz` to `Timeseries` (`out.log_*`) and interactive GUI Scopes.

---

## 5. Architecture of Task 2 (`task2_avoidance.slx`)

![Task 2 Top-Level Simulink Model](figures/simulink_diagrams/task2_top_level.png)

Extends Task 1 while reusing the exact same lane perception, odom interface, Stanley law, slew limiter, and `AMR_4WD_Plant`:

- **`TwoLane_World_and_LanePerception` (30 Hz):** Right lane (`+1`) centered at `y = 0.00 m`, left lane (`-1`) at `y = +0.40 m`, outer tape inner edges at `y = -0.190 m` and `y = +0.590 m`. Subscribes to `/task/active_lane` through a `20 Hz` `Unit Delay` (breaking algebraic loops and matching the `20 Hz` ROS 2 publication rate).
- **`Virtual_ToF_and_ObstacleFilter` (30 Hz → 25 Hz):**
  ![Task 2 ToF and ObstacleFilter Subsystem](figures/simulink_diagrams/task2_tof_filter_subsystem.png)
  - `ToF_Cone_Raycaster` (30 Hz): 9-ray horizontal slab ray-AABB intersection from `tof_link` `(0.182, 0.0) m` across configurable cone FOV (`25°` physical VL53L0X or `16°` Gazebo VL53L1X) against up to 4 configurable obstacles `[xc, yc, lx, wy]`, plus optional noise, single-frame glitch spike, NaN, and freeze faults.
  - `ObstacleFilter_Update` (30 Hz → `Rate Transition` 25 Hz): Exact replica of `obstacle_node.py` (3-sample median, confirmed-step spike rejection with `confirm_samples = 7` downward / `2` upward, `confirm_tol = 0.18 m`, asymmetric hysteresis, `0.25 s` watchdog).
- **`Task2_Supervisory_FSM_and_Controller` (50 Hz):**
  ![Task 2 Controller Subsystem](figures/simulink_diagrams/task2_controller_subsystem.png)
  - Implemented as a **structured `MATLAB Function` block** (no Stateflow Chart required) reproducing `control_node.py`'s **9-state FSM**: `0 WAIT_SENSORS`, `1 LANE_FOLLOW`, `2 SWITCH_INITIATE`, `3 SWITCH_TRANSITION`, `4 LANE_SETTLE`, `5 FINISH_COAST`, `6 FINISHED`, `7 SAFE_STOP`, `8 EMERGENCY_STOP`.
  - **Skewed-cosine S-curve:** `u = clamp(s_sw / L_sw, 0, 1)`, `w(u) = 1 - (1 - u)^q`, `f(u) = 0.5 (1 - cos(π w(u)))`, with lookahead `switch_lead_s` on `ψ_ref, κ_ref`, ICR-scaled feedforward `switch_ff_scale * v * κ_ref`, Stanley feedback, EKF→camera handover blend (`u ≥ switch_blend_start_u`), adaptive switch planner option, blocked-target-lane E-stop (`lat_prog ≥ 0.18 m`), and corridor/timeout/camera-loss latched `SAFE_STOP`.

---

## 6. Controllers Used, Tuning Process & Stability Analysis

### Lane-Following Law (Default — `control_node.py` parity)
$$\omega_{\text{Stanley}} = k_\psi e_\psi + k_w \operatorname{atan2}\!\left(k_e e_y,\; \max(v_{\text{est}}, 0) + k_{\text{soft}}\right) - k_{d,\text{yaw}} \omega_{\text{est}}$$

### Classical PID Benchmark (`ctrl.ctrl_type = 2`)
$$\omega_{\text{PID}} = K_p e_y + K_i \int e_y\,dt + K_d \dot{e}_{y,\text{filt}} + K_{p,\psi} e_\psi$$
(with derivative low-pass filter `τ_d = 0.08 s` and integrator anti-windup clamp `±0.25 rad/s`).

### Repeatable Tuning (`analysis/tune_controllers.m`)
A grid search over `(K_p, K_i, K_d, K_ψ)` and `(k_ψ, k_e, k_{d,yaw})` minimized an objective combining ITAE of lateral error, overshoot, RMS steering effort, and tape-margin penalty across two combined initial-offset cases (`+3 cm / -5°` and `-4 cm / 0°`) with a robustness check at `τ_w = 0.35 s` and phase-margin constraint `PM ≥ 40°` (for Stanley). Key result: **because the kinematic plant `e_y / ω = v_0 / s^2` is already Type 2 (double integrator), `K_i = 0` is optimal** — adding `K_i > 0` introduces triple-integrator phase lag and conditional instability.

### Linearized Stability Margins (`T_d = 0.040 s` camera, `T_w = 0.020 s` IMU)

| Profile | `v_0` [m/s] | `τ_w` [s] | `GM` [dB] | `PM` [deg] | `DM` [s] | `ζ_min` | Stable |
|---|---:|---:|---:|---:|---:|---:|:---:|
| Safe (HW YAML) | `0.55` | `0.200` | `32.3` | `72.9` | `0.716` | `0.846` | Yes |
| **Safe-Tuned (`k_soft=0.40`)** | `0.55` | `0.200` | **`32.3`** | **`77.2`** | `0.750` | **`1.000`** | Yes |
| Fast (HW YAML) | `0.74` | `0.200` | `33.4` | `59.8` | `0.465` | `0.758` | Yes |
| **Fast-Tuned (`k_soft=0.40`)** | `0.74` | `0.200` | **`33.4`** | **`64.3`** | `0.499` | **`0.909`** | Yes |
| Fast (HW, `τ_w = 0.29 s` track fit) | `0.74` | `0.290` | `36.6` | `50.3` | `0.416` | `0.708` | Yes |
| Fast (HW, `τ_w = 0.35 s` raw lag) | `0.74` | `0.350` | `38.1` | `45.0` | `0.388` | `0.611` | Yes |
| Fast (Gazebo profile) | `0.95` | `0.060` | `28.9` | `59.0` | `0.436` | `0.597` | Yes |
| Fast (Gazebo @ HW lag `0.35 s`) | `0.95` | `0.350` | `43.4` | `26.4` | `0.227` | `0.327` | Yes *(weak)* |
| Trial 2 Pre-tune (`k_d = 0.15`) | `0.35` | `0.350` | `46.7` | `35.0` | `0.399` | `0.455` | Yes *(weave)* |
| PD Lateral (Safe `v`, `K_p=2, K_d=3.5`) | `0.55` | `0.200` | `13.0` | `39.9` | `0.361` | `0.625` | Yes |
| PD Lateral (Fast `v`, `K_p=2.5, K_d=4.5`) | `0.74` | `0.200` | `8.3` | `29.1` | `0.172` | `0.380` | Yes *(weak)* |
| PID `K_i = 0.15` (Fast `v`) | `0.74` | `0.200` | `8.3` | `29.1` | `0.172` | `0.381` | Yes *(weak)* |
| PD + Heading (Fast `v`) | `0.74` | `0.200` | `13.6` | `35.6` | `0.221` | `0.510` | Yes |

![Stability Analysis](figures/fig_stability_analysis.png)

**Why Stanley + `k_d_yaw` wins over pure PD/PID:** Pure lateral PD must differentiate noisy `30 Hz` camera `e_y` (because `e_y` is the integral of heading error), yielding `GM = 8.3 dB`, `PM = 29.1°`, and severe steering chatter under `2 mm` noise (`ω_max = 0.417 rad/s`, `T_s = 9.68 s`). Stanley directly uses camera heading `e_psi`, scales lateral gain smoothly with speed via `atan2(k_e e_y, v + k_soft)`, and adds clean `50 Hz` IMU/EKF yaw-rate damping `-k_d_yaw ω`, achieving `GM = 33.4 dB`, `PM = 59.8°`, `ω_max = 0.220 rad/s`, and `T_s = 3.10 s`.

---

## 7. Robot & Simulation Parameters

All parameters are loaded from `common/load_amr_params.m` (SI units, ROS REP-103):
- **Geometry (`urdf/properties.xacro`):** `0.3850 × 0.2950 × 0.2415 m`, wheelbase `L = 0.1800 m`, nominal track width `b = 0.2570 m`, tire width `0.0380 m` (outer wheel half-width `0.1475 m`), total mass `3.553 kg`, `tof_link = (0.1820, 0, 0.17505) m`.
- **Calibrated kinematics (`encoder_calib.yaml`):** `r_L = 0.042322 m`, `r_R = 0.042342 m` (mean `0.042332 m`; note `esp32_firmware/config.h` retains an earlier `0.04157 m` value), `b_eff = 0.4289 m` (`E_b = 1.6688`).
- **Actuator lag identification (`analysis/estimate_actuator_lag_from_csv.m`):** Read-only FOPDT fits on `docs/hardware_validation/csv/bench_step_015/035/050.csv` gave median dead time `L = 0.120 s` and rise constant `τ = 0.100 s` (effective linear lag `L + τ = 0.220 s`). Track 1st-order yaw fit on Task 2 Runs #17/#19 gave `τ_w = 0.290 s` (with ESP32 gyro-lead reporting `140–240 ms` turn-in vs. `~350–540 ms` raw Hiwonder lag). Default `'hardware'` plant uses `τ_v = 0.22 s`, `τ_w = 0.20 s`, `v_lin_max = 0.76 m/s`, `v_wheel_max = 0.88 m/s`; robustness stress profiles test `'hardware_fopdt'` (`L_v = 0.12 s, τ_v = 0.10 s, L_w = 0.08 s, τ_w = 0.12 s`), `'hardware_fopdt_sag'` (FOPDT + `v_lin_max = 0.68 m/s, v_wheel_max = 0.80 m/s`), `'hardware_trackfit'` (`τ_w = 0.29 s`), `'hardware_raw_lag'` (`τ_w = 0.35 s`), and `'gazebo'` (`r = 0.0420 m`, `b_cmd = 0.2570 m`, `b_true = 0.3135 m`, `τ_v = 0.04 s`, `τ_w = 0.06 s`, `v_max = 1.05 m/s`, `16°` ToF).
- **Track & margins (`task1_lane.sdf`, `task2_obstacles.sdf`):** `10.0 m` length, `0.40 m` lane width, `0.02 m` tape width → static inner-tape clearance `0.1900 - 0.1475 = ±0.0425 m` (`±4.25 cm`).
- **Known repo discrepancies preserved transparently:** 4WD skid-steer vs. official PDF 2-motor RWD; VL53L0X (`25°` fixed cone, real HW) vs. VL53L1X (`16°`, Gazebo); `50 Hz` actual control loop vs. Team Guide `20 Hz`; committed HW YAML values vs. earlier Gazebo values in `MATHEMATICAL_MODELING_AND_ARCHITECTURE.md` Sec. 5.3.

![Actuator Step Identification](figures/fig0_actuator_step_identification.png)

---

## 8. Simulation Scenarios

- **Task 1 (`task1_scenarios.m`, 33 runs in `run_task1_simulations.m`):** centered (noisy), `+3 cm / -5°` disturbance (clean, noisy, raw-lag `0.35 s`, and explicit FOPDT), `-4 cm` pure lateral step (lumped & FOPDT), Safe/Fast/Safe-Tuned/Fast-Tuned HW & Gazebo profiles, PD / PID (`K_i = 0.15`) / PD+Heading comparisons, Task 1 obstacle E-stop (`x = 4.0 m`), brief `0.15 s` camera glitch (recovery), and sustained `1.0 s` dropout / NaN / stale / raw IMU dropout / high EKF covariance fault tests.
- **Task 2 (`task2_scenarios.m`, 33 runs in `run_task2_simulations.m`):** official `4 m` R / `8 m` L with `0.22 × 0.22 m` SDF boxes (clean & noisy), worst-case `0.40 m` wide full-lane boxes (lumped & FOPDT, with and without `+6 cm` / `-6 cm` EKF switch slip), `8.0 m` HW-track comparison (`3 m` R / `6 m` L) including late-battery sag (`0.68 m/s`), `safe_tuned` & `fast_tuned` verification (including `τ_w = 0.35 s` raw lag and FOPDT blocked target lane), shifted obstacles (`3.1 m` R / `7.2 m` L, proving sensor-triggered switching), left-lane start (`-1`), disturbed start, Safe/Fast Gazebo profiles, blocked target lane (Safe & Fast), isolated ToF `0.45 m` glitch spike rejection, ToF staleness, and mid-switch sustained camera loss.

---

## 9. How to Open and Run Each Model

### Option A — Run the Complete Master Pipeline (Recommended)
In MATLAB (from any folder):
```matlab
run('path/to/matlab_simulink_bonus/run_all.m')
```
This runs all 7 stages and regenerates every CSV, MAT file, figure, and Simulink diagram PNG.

### Option B — Open and Run Interactively in Simulink GUI
1. Double-click `task1_lane_follow/task1_lane_follow.slx` (its `PreLoadFcn` automatically calls `init_task1` via relative paths and redirects build cache to `matlab_simulink_bonus/build_cache/`), then click **Run**.
2. Double-click `task2_obstacle_avoidance/task2_avoidance.slx` (its `PreLoadFcn` automatically calls `init_task2`), then click **Run**.
3. Open the `Scopes_and_Logging` subsystem to inspect live waveforms.

### Option C — Run a Custom Single Scenario from MATLAB Command Window
```matlab
addpath('matlab_simulink_bonus/task2_obstacle_avoidance/supporting_scripts');
init_task2('fast_tuned', 'hardware', 'hw_full_lane_040_slip');
out = sim('task2_avoidance');
m = evaluate_task2_metrics(out, robot, track, ctrl, scen);
disp(m);
```

---

## 10. Required MATLAB Version & Toolboxes

- **Developed & verified on:** MATLAB **R2024b (24.2.0.2712019)**, Windows 11.
- **Required to open & run both `.slx` models (`task1_lane_follow.slx`, `task2_avoidance.slx`):** **MATLAB + Simulink only** (verified via `license('inuse')` → `{'matlab', 'simulink'}`). Stateflow is **not** required.
- **Optional — Control System Toolbox:** Used only by `analysis/stability_analysis.m` and `analysis/tune_controllers.m` (`run_all.m` skips those two steps gracefully if unlicensed).
- **Optional — ROS Toolbox:** Needed only if adapting `common/ros2_adapter_template.m` for live ROS 2 communication (not required offline).

---

## 11. How Performance Metrics Are Calculated

- **Lateral tracking RMSE:** $\text{RMSE}_y = \sqrt{\frac{1}{N}\sum_{k=1}^{N} (y_{\text{ref},k} - y_k)^2}$ (active driving samples up to `FINISHED`; steady-state subset uses `x ∈ [3.0, 10.0] m`; Task 2 computes `LANE_FOLLOW` RMSE and `SWITCH_TRANSITION` S-curve tracking RMSE separately).
- **Overshoot (Task 1 & Task 2):** Peak excursion past the target centerline on the opposite side of initial error / switch direction (mm and `%` of `|e_y(0)|` in Task 1).
- **Settling time (Task 1):** Earliest time after which `|e_y(t)| ≤ max(2 mm, 0.05 |e_y(0)|)` permanently.
- **Exact 2D OBB obstacle clearance (`compute_obb_clearance.m`):** Separating Axis Theorem overlap test between the oriented `0.385 × 0.295 m` robot rectangle and each axis-aligned obstacle box `[xc, yc, lx, wy]`; when separated, exact minimum vertex-to-box Euclidean distance. `collision = true` if `min_dist ≤ 1e-6 m`.
- **Swept-tire tape touches (Official PDF Sec. 7.2):** Transforms the 4 outer wheel-sidewall corners (`X = ±(L/2 + 0.015) m`, `Y = ±0.1475 m`) at every timestep into world `Y` and compares against outer black tape inner edges (`±0.190 m` Task 1; `-0.190 / +0.590 m` Task 2).

---

## 12. Simulation Results (Actual Verified Outputs)

### A. Key Task 1 Results (`task1_lane_follow/results/task1_metrics_summary.csv`)

| Run ID | Final State | `t_fin` [s] | RMSE [mm] | SS RMSE [mm] | OS [mm] | `T_s` [s] | `ω_max` [rad/s] | Tape Touches | Min Margin [mm] |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `t1_safe_hw_centered` (noisy) | `FINISHED` | `18.64` | `0.57` | `0.65` | — | — | `0.032` | `0` | `+41.18` |
| `t1_safe_hw_dist` (`+3 cm, -5°`) | `FINISHED` | `18.76` | `5.78` | `0.09` | `5.8` | `4.74` | `0.080` | `0` | `+3.89` |
| **`t1_safetuned_hw_dist`** (`k_soft=0.40`) | `FINISHED` | `18.76` | `5.96` | `0.11` | **`0.8`** | **`2.12`** | `0.074` | `0` | `+3.91` |
| `t1_safe_hw_lat4cm` (`-4 cm`) | `FINISHED` | `18.86` | `9.82` | `0.11` | `0.6` | `3.20` | `0.255` | `0` | `+0.01` |
| **`t1_safetuned_fopdt_lat4`** (`-4 cm`, FOPDT) | `FINISHED` | `18.94` | `11.60` | `0.44` | **`0.0`** | `5.96` | `0.119` | **`0`** | **`+0.82`** |
| `t1_fast_hw_centered` (noisy) | `FINISHED` | `13.90` | `0.49` | `0.52` | — | — | `0.056` | `0` | `+41.33` |
| `t1_fast_hw_dist_noisy` (Stanley) | `FINISHED` | `13.94` | `5.95` | `0.54` | `9.8` | `3.10` | `0.220` | `0` | `+3.79` |
| **`t1_fasttuned_hw_dist_n`** (`k_soft=0.40`) | `FINISHED` | `13.92` | `5.75` | `0.57` | **`2.1`** | **`2.14`** | **`0.104`** | `0` | `+3.91` |
| `t1_fast_pd_dist_noisy` (PD) | `FINISHED` | `13.94` | `5.77` | `1.20` | `10.8` | `9.68` | `0.417` | `0` | `+3.88` |
| `t1_fast_pdh_dist_noisy` (PD+Hdg) | `FINISHED` | `13.92` | `6.14` | `0.56` | `1.1` | `2.76` | `0.149` | `0` | `+3.91` |
| `t1_fast_hw_lat4cm` (`-4 cm`) | `FINISHED` | `13.94` | `8.99` | `0.03` | `3.2` | `3.18` | `0.473` | `1` | `-0.51` |
| **`t1_fasttuned_hw_lat4cm`** (`-4 cm`) | `FINISHED` | `13.96` | `10.37` | `0.01` | **`0.0`** | `2.84` | `0.228` | **`0`** | **`+0.79`** |
| `t1_fast_fopdt_lat4cm` (`-4 cm`, FOPDT) | `FINISHED` | `13.94` | `8.51` | `0.04` | `5.5` | `3.26` | `0.569` | `1` | `-2.37` |
| **`t1_fasttuned_fopdt_lat4`** (`-4 cm`, FOPDT) | `FINISHED` | `13.94` | `9.96` | `0.02` | **`0.1`** | `2.68` | `0.236` | **`0`** | **`+0.03`** |
| `t1_fast_obs_estop` (`x = 4 m`) | `EMERGENCY_STOP` | — | `0.00` | — | — | — | `0.000` | `0` | `+42.50` *(gap `0.321 m`)* |
| `t1_safe_brief_glitch` (`0.15 s`) | `FINISHED` | `18.76` | `0.00` | `0.00` | — | — | `0.000` | `0` | `+42.50` *(recovered)* |

All 5 sustained fault tests (`dropout`, `nan`, `stale`, `imu`, `cov`) triggered `SAFE_STOP` (`ever_safe_stop = 1`) during the `[4, 5] s` fault window and recovered cleanly once healthy streams resumed (matching non-latched `control_node.py` behavior outside maneuvers).

![Task 1 PID vs Stanley](figures/fig2_task1_pid_vs_stanley.png)

### B. Key Task 2 Results (`task2_obstacle_avoidance/results/task2_metrics_summary.csv`)

| Run ID | Final State | Sw | `t_fin` [s] | Coll | Clr 1 / 2 [cm] | OS 1 / 2 [mm] | Touches | `LF` RMSE [mm] | `Sw` RMSE [mm] |
|---|---|---:|---:|---:|---|---|---:|---:|---:|
| `t2_safe_hw_sdf022` | `FINISHED` | `2` | `22.36` | `0` | `11.31 / 11.29` | `9.6 / 9.4` | `0` | `4.72` | `41.46` |
| `t2_safe_hw_box040` | `FINISHED` | `2` | `22.34` | `0` | `2.90 / 2.45` | `12.1 / 8.4` | `0` | `5.03` | `42.90` |
| **`t2_safetuned_hw_box040`** *(proposed)* | `FINISHED` | `2` | `22.34` | `0` | `2.16 / 1.54` | `6.7 / 3.0` | `0` | `3.45` | `45.97` |
| **`t2_safetuned_fopdt_box040`** *(FOPDT)* | `FINISHED` | `2` | `22.34` | `0` | `1.97 / 1.33` | `5.7 / 1.8` | `0` | `3.18` | `48.23` |
| `t2_fast_hw_sdf022` *(repo YAML)* | `FINISHED` | `2` | `15.24` | `0` | `8.89 / 9.21` | `0.0 / 0.0` | `0` | `9.60` | `89.93` |
| `t2_fast_hw_box040` *(repo YAML)* | `FINISHED` | `2` | `15.22` | `0` | `0.22 / 0.23` | `0.0 / 0.0` | `0` | `9.67` | `88.64` |
| `t2_fast_hw_box040_slip` *(repo YAML)* | `FINISHED` | `2` | `15.22` | **`1`** | `0.00 / 1.52` | `0.0 / 0.0` | `0` | `8.69` | `88.51` |
| `t2_fast_fopdt_box040` *(repo, FOPDT)* | `FINISHED` | `2` | `15.32` | **`1`** | `0.00 / 0.00` | `0.0 / 0.0` | `0` | `9.25` | `93.21` |
| **`t2_fasttuned_hw_sdf022`** *(proposed)* | `FINISHED` | `2` | **`15.14`** | **`0`** | **`11.34 / 11.57`** | `0.0 / 0.0` | `0` | **`2.74`** | `82.80` |
| **`t2_fasttuned_hw_box040`** *(proposed)* | `FINISHED` | `2` | **`15.14`** | **`0`** | **`2.65 / 2.40`** | `0.0 / 0.0` | `0` | **`2.48`** | `80.97` |
| **`t2_fasttuned_hw_slip`** (`+6 cm`) | `FINISHED` | `2` | **`15.14`** | **`0`** | **`1.15 / 4.00`** | `0.0 / 4.5` | `0` | `5.39` | `81.41` |
| **`t2_fasttuned_hw_slipneg`** (`-6 cm`) | `FINISHED` | `2` | **`15.16`** | **`0`** | **`4.12 / 1.02`** | `8.5 / 0.0` | `0` | `6.44` | `81.36` |
| **`t2_fasttuned_fopdt_box040`** *(FOPDT)* | `FINISHED` | `2` | **`15.12`** | **`0`** | **`2.47 / 2.21`** | `0.0 / 0.0` | `0` | `3.54` | `83.92` |
| **`t2_fasttuned_fopdt_slip`** (`+6 cm`, FOPDT) | `FINISHED` | `2` | **`15.14`** | **`0`** | **`0.95 / 3.85`** | `0.0 / 1.1` | `0` | `6.00` | `84.03` |
| **`t2_fasttuned_fopdt_slipn`** (`-6 cm`, FOPDT) | `FINISHED` | `2` | **`15.16`** | **`0`** | **`3.97 / 0.71`** | `4.8 / 0.0` | `0` | `6.97` | `84.21` |
| **`t2_fasttuned_fopdt_blk`** *(blocked, FOPDT)* | `EMERGENCY_STOP` | `1` | — | **`0`** | **`13.86 / 15.70`** | — | `0` | `0.00` | `93.08` |
| **`t2_fasttuned_sag_8m`** (`0.68 m/s`, FOPDT) | `FINISHED` | `2` | `13.06` | **`0`** | **`3.36 / 3.42`** | `0.0 / 0.0` | `0` | `2.28` | `76.46` |
| `t2_fasttuned_hw_rawlag` (`τ_w=0.35 s`) | `FINISHED` | `2` | `15.18` | `0` | `12.80 / 13.45` | `9.9 / 10.0` | `0` | `4.34` | `91.39` |
| `t2_fast_hw_shifted` (`3.1 / 7.2 m`) | `FINISHED` | `2` | `15.24` | `0` | `5.99 / 6.11` | `0.0 / 0.0` | `0` | `9.59` | `89.93` |
| `t2_fast_hw_left_start` | `FINISHED` | `2` | `15.24` | `0` | `5.07 / 5.38` | `0.0 / 0.0` | `0` | `9.63` | `90.54` |
| `t2_safe_gz_sdf022` | `FINISHED` | `2` | `32.60` | `0` | `13.63 / 13.61` | `0.9 / 0.9` | `0` | `0.23` | `4.93` |
| `t2_fast_gz_sdf022` | `FINISHED` | `2` | `12.78` | `0` | `11.03 / 10.53` | `0.0 / 0.0` | `0` | `4.20` | `40.68` |
| `t2_fast_blocked_lane` | `EMERGENCY_STOP` | `1` | — | `0` | `9.55 / 7.28` | — | `0` | `0.00` | `94.19` |
| `t2_fast_tof_spike` (`0.45 m` glitch) | `FINISHED` | `2` | `15.24` | `0` | `8.89 / 9.21` | `0.0 / 0.0` | `0` | `9.60` | `89.93` |
| `t2_fast_cam_loss_midsw` | `SAFE_STOP` *(latched)* | `1` | — | `0` | `9.81 / 380.85` | — | `0` | `0.00` | `94.63` |

![Task 2 Trajectories](figures/fig4_task2_trajectories.png)
![Task 2 Control and FSM](figures/fig5_task2_control_and_fsm.png)
![Cross-Platform Benchmark](figures/fig7_cross_platform_benchmark.png)

---

## 13. Proposed ROS 2 Integration

Both models communicate through typed Simulink Buses mirroring the frozen ROS 2 contract (`define_ros2_buses.m`):
- **Inputs (reuse existing `lane_node`, `obstacle_node`, `ekf_filter_node` — do NOT add a second camera driver):** `/perception/lane_state` (`amr_interfaces/LaneState`, `30 Hz`), `/perception/obstacle_state` (`amr_interfaces/ObstacleState`, `25 Hz`), `/odometry/filtered` (`nav_msgs/Odometry`, `50 Hz`) + liveness of `/wheel/odom_raw` & `/imu/data_raw`.
- **Outputs:** `/cmd_vel` (`geometry_msgs/Twist`, `50 Hz`), `/task/active_lane` (`std_msgs/Int8`, `20 Hz`), optional `/control/state`.
- See `common/ros2_adapter_template.m` for the documented ROS Toolbox `ros2genmsg` setup and single-publisher safety requirement (stop Python `control_node` before letting Simulink publish `/cmd_vel`). **Note:** Live ROS 2 integration was **not** tested on this Windows host (offline validation only).

---

## 14. Safe and Fast Mode Parameters

Full YAML files and parameter-by-parameter diffs are in `integration_parameters/safe_mode.yaml`, `integration_parameters/fast_mode.yaml`, and `integration_parameters/PARAMETER_HANDOFF_NOTES.md`.
- **`safe_mode.yaml` (`safe_tuned`):** Retains hardware-validated speeds and lane-follow gains (`v_cruise = 0.55`, `v_switch = 0.36`, `k_psi = 1.9`, `k_e = 1.2`, `k_d_yaw = 0.42`, `hard_estop_dist_m = 0.25 m`), updates `k_soft: 0.15 → 0.40`, `k_e_switch: 1.2 → 1.5`, `switch_blend_start_u: 0.70 → 0.50`, `target_lane_blocked_dist_m: 0.42 → 0.45`, and explicitly sets `adaptive_switch_plan: true` and `switch_lead_s: 0.09`.
- **`fast_mode.yaml` (`fast_tuned`):** Retains hardware-validated speeds and lane-follow gains (`v_cruise = 0.74`, `v_switch = 0.58`, `k_psi = 2.5`, `k_e = 2.4`, `k_d_yaw = 0.38`) and proposes **five targeted refinements**: `k_soft: 0.15 → 0.40`, `k_e_switch: 1.5 → 3.0`, `switch_blend_start_u: 0.50 → 0.40`, `target_lane_blocked_dist_m: 0.35 → 0.45 m`, and `hard_estop_dist_m: 0.0 → 0.18 m` (0 collisions and 0 tape touches across all tested lumped, FOPDT, `±6 cm` slip, battery-sag, raw-lag, and blocked-lane runs).

---

## 15. Assumptions, Limitations & Unfinished Work

- **Offline simulation only:** Neither `.slx` model has been connected to live ROS 2 DDS, Gazebo Harmonic, or the physical Raspberry Pi 4 / ESP32 robot.
- **No `.git` metadata:** The workspace was provided as a double-nested ZIP archive without `.git`. To submit on `subteam-c-control` per the Team Guide, copy `matlab_simulink_bonus/` (excluding `build_cache/`) into your cloned repository on branch `subteam-c-control` and open a Pull Request. *(Optionally coordinate with M1/M4 on whether to keep `matlab_simulink_bonus/` or move files into the Team Guide's `matlab_simulink/` placeholder.)*
- **Role 4 boundary:** Because `matlab_simulink/amr_kinematics.slx` is not yet present, a minimal planar 4WD skid-steer kinematic + first-order actuator-lag plant is included. Full rigid-body dynamics and EKF evaluation remain Role 4's scope.
- **Physical verification pending:** The proposed refinements in `integration_parameters/safe_mode.yaml` and `integration_parameters/fast_mode.yaml` (`k_soft`, `k_e_switch`, `switch_blend_start_u`, `target_lane_blocked_dist_m`, and `hard_estop_dist_m`) must be tested on the physical track before copying into `ros2_ws/src/amr_robot/config/`.
