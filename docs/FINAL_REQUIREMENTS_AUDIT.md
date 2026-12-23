# Final Requirements Audit — MCT443s Autonomous Mobile Robot Project

This audit maps the finalized repository against every section of the official **MCT443s Design of Autonomous Systems** project description, clearly separating **completed technical work**, **remaining physical validation**, **optional improvements**, and **non-code submission deliverables**.

---

## 1. Requirements Compliance Matrix

| Official Section | Requirement Summary | Status | Repository Evidence / Notes |
|---|---|---|---|
| **Sec. 1–2** | Autonomous Mobile Robot platform (`W ≤ 30 cm`, onboard compute, perception, obstacle avoidance, ROS 2 Jazzy) | **Implemented** *(4WD Flagged)* | `38.5 × 29.5 × 24.15 cm` (`29.5 cm ≤ 30.0 cm`), `3.553 kg`, RPi 4 + ESP32 + OV5647 + VL53L0X + MPU6050 + 4× GA25-370. **Instructor Confirmation Flag:** Chassis uses **4WD skid-steer** (4× motors, no caster) rather than a 2-motor differential-drive + caster layout — confirm acceptability with instructor before final grading. |
| **Sec. 4.1 (Task 1)** | Straight `40 cm × 10 m` single-lane following; lateral, heading, and speed control; zero tape touches; obstacle E-stop | **Sim Validated · Final 10 m HW Pending** | `lane_node.py`, `control_node.py` (Stanley + `k_d_yaw` + `brake_after_target`). Validated in Gazebo Harmonic (3× Safe + 3× Fast + disturbance recovery, 0 touches) and archived physical 8.0 m trials (`0.22–0.75 m/s`, 0 touches). Final 3-run physical 10.0 m set pending user execution. |
| **Sec. 4.2 (Task 2)** | `10 m` two-lane road (`40 cm` each), start Right lane, obstacles at `4 m` R & `8 m` L, strictly **sensor-triggered** lane switching | **Sim Validated · Final 10 m HW Pending** | `obstacle_node.py` + `control_node.py` 9-state FSM + skewed-cosine S-curve. Validated in Gazebo Harmonic (3× Safe + 3× Fast on 22 cm boxes, 40 cm HW-equivalent boxes, and shifted `3.2 / 7.1 m` boxes proving sensor-triggered switching) and archived physical 8.0 m & 10.02 m runs (`0.74/0.58 m/s`, 0 hits). Final 3-run physical 10.0 m set pending user execution. |
| **Sec. 5.1** | Mathematical modeling (kinematics, motion equations, 4WD skid-steer `b_eff`, mass/inertia, actuator constraints) | **Complete** | `docs/MATHEMATICAL_MODELING_AND_ARCHITECTURE.md`, `ros2_ws/src/amr_robot/config/robot_physical_parameters.yaml`, `docs/urdf/VALIDATION_REPORT.md`. |
| **Sec. 5.2** | Gazebo Harmonic simulation (high-fidelity CAD URDF, worlds, physics, sensor plugins, RViz2) | **Complete** | `ros2_ws/src/amr_sim/` (`task1_lane.sdf`, `task2_obstacles.sdf`, `task2_obstacles_40cm.sdf`, `task2_obstacles_shifted.sdf`, `sim_safe_mode.yaml`, `sim_fast_mode.yaml`, `sim_gui.py`, `sim_demo.rviz`). |
| **Sec. 5.3** | Perception & environment representation (camera lane detection, BEV, ToF obstacle filtering, RViz markers) | **Complete** | `lane_node.py` (calibrated `camera_calib.yaml`, 3-tape auto-lane + 1/2-lane tracking), `obstacle_node.py` (median + hysteresis + staleness watchdog), `tof_calib_node.py`, `env_viz_node.py`. |
| **Sec. 5.4** | State estimation / Localization (EKF fusing wheel odometry + IMU, compared vs raw odometry) | **Complete** | `ekf.yaml` (`robot_localization::ekf_node` @ 50 Hz, sole `odom -> base_footprint` TF owner), `encoder_filter_node.py`, `imu_gyro_calib.py`, Gazebo EKF vs raw ground-truth RMSE plots. |
| **Sec. 5.5** | Closed-loop motion control (Stanley/PID, S-curve switching, safety monitors, E-stop) | **Complete** | `control_node.py`, ESP32 50 Hz gyro-lead inner yaw loop (`amr_esp32_firmware.ino`), `run_gui.py`, `goto_pose_node.py`. |
| **Sec. 5.6** | Modular ROS 2 architecture (interfaces, robot, sim separation; launch files; topic contract) | **Complete** | 3-package layout (`amr_interfaces`, `amr_robot`, `amr_sim`), shared `core.launch.py`, `real.launch.py`, `sim.launch.py`, 43 passing automated `pytest` tests. |
| **Sec. 5.7 (Bonus)** | Optional MATLAB/Simulink modeling, tuning, stability analysis & comparison | **Complete (Offline)** | `matlab_simulink/matlab_simulink_bonus/` (`task1_lane_follow.slx`, `task2_avoidance.slx`, 66 offline runs, Bode/GM/PM/DM stability analysis, proposed `integration_parameters/`). Live ROS 2 integration not tested (explicitly documented). |
| **Sec. 7.1–7.4** | Competition benchmarking (3 runs/task, best & avg times, combined score, 0 tape touches, Safe vs Fast) | **Gazebo Complete · Final HW Pending** | Finalized Gazebo 3-run benchmarks in `docs/simulation/SIMULATION_RESULTS_AND_ANALYSIS.md` & `benchmark_summary_final.csv`. Physical 3-run 10 m protocol prepared in `docs/hardware_validation/FINAL_PHYSICAL_EXPERIMENT_GUIDE.md`. |
| **Sec. 8** | Viva & demonstration readiness (live RViz2, disturbance recovery, sensor-triggered shifted obstacles) | **Complete** | One-click `./launch_sim_gui.sh`, `./launch_run_gui.sh`, `./launch_hw_gui.sh`, `docs/RUN_MANUAL.md`, `docs/MCT443s_AMR_Complete_Guide_Arabic.pdf`. |
| **Sec. 9.1** | Final Technical Report (Sections 1–11) | **Deliverable Pending** | All technical source material, equations, tables, and figures are ready in `docs/`; final formatted PDF/Word report compilation is tracked separately. |
| **Sec. 9.2** | Clean GitHub repository (private until deadline, switched to public at submission) | **PR Ready · Visibility Unchanged** | All changes prepared on branch `chore/final-consistency-validation-review` via Pull Request; repository visibility left unchanged per policy. |
| **Sec. 9.3** | Project Video (5–10 min, 1080p, robot + Gazebo/RViz2 + `rqt_graph` + Tasks 1 & 2) | **Deliverable Pending** | Tracked separately (do not commit raw `.mp4`/`.mov` files to Git). |
| **Sec. 9.4** | Signed Team Responsibility Sheet | **Deliverable Pending** | Tracked separately for all 8 team members. |

---

## 2. Mechanical & Technical Flags for Review

1. **4WD Skid-Steer Architecture (Instructor Confirmation Required):** The physical robot uses 4 independent driven wheels (`4× GA25-370`) with no passive caster (`29.5 cm` width ≤ `30.0 cm` spec). Flag this explicitly to the course instructor rather than modifying the built chassis.
2. **Task 2 `hard_estop_dist_m` in Hardware `fast_mode.yaml`:** Currently `0.0 m` (disabled) in `ros2_ws/src/amr_robot/config/fast_mode.yaml` to avoid false triggers during grazing passes. Both Gazebo Harmonic (`sim_fast_mode.yaml`) and MATLAB/Simulink (`fast_tuned`) validated **`0.18 m`** with **0 false E-stops** across 22 cm and 40 cm obstacles; consider testing `0.18 m` during your supervised physical practice run before race day.
3. **Optional Simulink-Proposed Refinements (`integration_parameters/`):** `k_soft: 0.15 → 0.40`, `k_e_switch: 1.5 → 3.0`, `switch_blend_start_u: 0.50 → 0.40`, `target_lane_blocked_dist_m: 0.35 → 0.45`, and `hard_estop_dist_m: 0.0 → 0.18` remain strictly proposed until validated on the physical floor.
4. **Arabic Viva Guide PDF (`docs/MCT443s_AMR_Complete_Guide_Arabic.pdf`):** Static pre-rendered PDF from an earlier milestone (no editable `.tex`/`.docx` source in repo); note any updated numbers (finalized Gazebo `0.55/0.80` benchmarks and MATLAB bonus completion) verbally during the viva or regenerate from its external source document before final submission.

---

## 3. Remaining Non-Code Submission Deliverables Checklist

- [ ] Execute final 3-run physical experiments per task on the 10.0 m track using [`FINAL_PHYSICAL_EXPERIMENT_GUIDE.md`](hardware_validation/FINAL_PHYSICAL_EXPERIMENT_GUIDE.md) and run `scripts/analyze_physical_runs.py`.
- [ ] Compile final formatted Technical Report (Section 9.1) incorporating the finalized Gazebo + physical 10 m results.
- [ ] Record 5–10 min 1080p Project Video (Section 9.3).
- [ ] Collect signed Team Responsibility Sheet (Section 9.4).
- [ ] Merge verified PR into `main` and switch GitHub repository visibility from Private → Public at the Week 15 submission deadline (Section 9.2).
