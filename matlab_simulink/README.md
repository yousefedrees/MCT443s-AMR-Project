# MATLAB / Simulink Bonus (Section 5.7)

The optional **MATLAB/Simulink bonus** (Official Project Specification Sections 1, 5.7, 7.4, and 9.2) has been **fully implemented** inside [`matlab_simulink_bonus/`](matlab_simulink_bonus/README.md).

> **Execution Scope & Environment Note:**
> - All Simulink models, tuning sweeps, linearized stability analyses, CSV tables, and figures in `matlab_simulink_bonus/` were generated and verified offline in **MATLAB R2024b** using **base MATLAB + Simulink only** (no Stateflow, ROS Toolbox, or Control System Toolbox license required to open/run the `.slx` models).
> - **Live ROS 2 DDS / Gazebo / hardware co-simulation was NOT tested** (`common/ros2_adapter_template.m` is an offline integration template only).
> - Controller refinements inside `matlab_simulink_bonus/integration_parameters/` (`safe_tuned`, `fast_tuned`) are **Simulink-proposed refinements** kept separate from the **hardware-validated** ROS 2 configs in `ros2_ws/src/amr_robot/config/{safe,fast}_mode.yaml`.

---

## Delivered Package Overview (`matlab_simulink_bonus/`)

| Component | Path | Description |
|---|---|---|
| **Full Technical README** | [`matlab_simulink_bonus/README.md`](matlab_simulink_bonus/README.md) | 15-section documentation covering architecture, equations, stability margins, scenarios, and verified results |
| **Master Pipeline** | [`matlab_simulink_bonus/run_all.m`](matlab_simulink_bonus/run_all.m) | 7-stage reproducible runner regenerating all CSVs, MAT files, figures, and Simulink block-diagram PNGs |
| **Task 1 Simulink Model** | [`matlab_simulink_bonus/task1_lane_follow/task1_lane_follow.slx`](matlab_simulink_bonus/task1_lane_follow/task1_lane_follow.slx) | Closed-loop 10 m single-lane following (`ode4`, 300 Hz fixed step; selectable Stanley + `k_d_yaw` vs. classical PD / PID / PD+Heading; 33 automated runs) |
| **Task 2 Simulink Model** | [`matlab_simulink_bonus/task2_obstacle_avoidance/task2_avoidance.slx`](matlab_simulink_bonus/task2_obstacle_avoidance/task2_avoidance.slx) | Closed-loop 10 m two-lane obstacle avoidance with 9-ray virtual ToF cone, `ObstacleFilter`, skewed-cosine S-curve, and 9-state supervisory FSM (33 automated runs) |
| **Shared Plant & Buses** | [`matlab_simulink_bonus/common/`](matlab_simulink_bonus/common/) | `load_amr_params.m`, `add_amr_plant_subsystem.m` (4WD skid-steer IK/FK + FOPDT lag), `define_ros2_buses.m`, exact 2D OBB clearance (`compute_obb_clearance.m`) |
| **Analysis & Tuning** | [`matlab_simulink_bonus/analysis/`](matlab_simulink_bonus/analysis/) | FOPDT lag ID from hardware CSVs, ITAE controller tuning, linearized Bode/GM/PM/DM stability analysis, and cross-platform comparison |
| **Proposed Parameter Handoff** | [`matlab_simulink_bonus/integration_parameters/`](matlab_simulink_bonus/integration_parameters/) | Proposed `safe_mode.yaml` (`safe_tuned`), `fast_mode.yaml` (`fast_tuned`), and rationale in [`PARAMETER_HANDOFF_NOTES.md`](matlab_simulink_bonus/integration_parameters/PARAMETER_HANDOFF_NOTES.md) |
| **Figures & Diagrams** | [`matlab_simulink_bonus/figures/`](matlab_simulink_bonus/figures/) | 10 high-DPI engineering figures + 6 exported Simulink model/subsystem PNGs |

---

## Relationship Between Simulink Parameters and Finalized ROS 2 Configs

| Parameter | Validated HW ROS 2 (`amr_robot/config/`) | Finalized Gazebo Sim (`amr_sim/config/`) | Simulink Proposed (`integration_parameters/`) | Notes |
|---|---|---|---|---|
| **Safe Mode `v_cruise / v_switch`** | `0.55 / 0.36 m/s` | `0.55 / 0.36 m/s` | `0.55 / 0.36 m/s` | Identical speeds across all 3 platforms |
| **Fast Mode `v_cruise / v_switch`** | `0.80 / 0.65 m/s` *(0.74/0.58 validated baseline)* | `0.80 / 0.65 m/s` | `0.74 / 0.58 m/s` | Simulink evaluated the 8 m/10 m Run #15–24 validated baseline (`0.74/0.58`); ROS 2 later bumped defaults to `0.80/0.65` with CLI overrides |
| **Stanley `k_soft`** | `0.15 m/s` | `0.20 m/s` | `0.40 m/s` *(proposed)* | Proposed `0.40` increases phase margin (`59.8° → 64.3°`) and removes startup dip on `-4 cm` offset; **pending physical track test** |
| **Task 2 `hard_estop_dist_m` (Fast)** | `0.0 m` *(disabled)* | `0.18 m` *(validated in Gazebo)* | `0.18 m` *(proposed)* | Verified with zero false trips in both Simulink and finalized Gazebo 22 cm & 40 cm benchmarks; **recommended for physical validation** |
| **Task 2 `k_e_switch` (Fast)** | `1.5` | `2.4` | `3.0` *(proposed w/ `k_soft=0.40`)* | Scaled in Simulink to compensate `k_soft = 0.40`; **pending physical track test** |

See [`matlab_simulink_bonus/README.md`](matlab_simulink_bonus/README.md) and [`docs/simulation/SIMULATION_RESULTS_AND_ANALYSIS.md`](../docs/simulation/SIMULATION_RESULTS_AND_ANALYSIS.md) for the updated cross-platform comparison including the finalized Gazebo Harmonic benchmarks.
