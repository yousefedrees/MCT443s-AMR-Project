# Project Documentation & Validation Logs

## Completed Simulation, Software & Hardware-Prep Documentation
- **[Complete Run & Operations Manual](RUN_MANUAL.md)** — Step-by-step guide covering `./launch_sim_gui.sh`, `./launch_run_gui.sh` (Competition Run & Monitor GUI + on-Pi `goto_pose_node`), `./launch_hw_gui.sh`, every CLI launch option (`sim.launch.py`, `real.launch.py`, `display.launch.py`), viva inspection commands, calibration CLIs, and troubleshooting fixes.
- **[Step-by-Step Hardware Calibration Guide (`hw_gui`)](HW_GUI_CALIBRATION_GUIDE.md)** — End-to-end Laptop ↔ Headless Raspberry Pi 4 guide covering Wi-Fi/SSH setup, wheels-lifted bench polarity checks, IMU calibration, 4WD encoder (`r_eff`/`b_eff`) calibration, ToF spot-check/recalibration, 30-second hall lighting/BEV tuning, YAML `scp` sync, and first safe track run.
- **[Complete Arabic Project & Viva Guide (PDF)](MCT443s_AMR_Complete_Guide_Arabic.pdf)** — 17-page illustrated Arabic guide covering the entire project from zero + 22 professor discussion Q&As.
- **[Mathematical Modeling, Control Design & ROS 2 Architecture](MATHEMATICAL_MODELING_AND_ARCHITECTURE.md)** — Covers Sections 5.1–5.6 and Technical Report Sections 1–8 (4WD skid-steer kinematics, motion equations, URDF mass/inertia budget, perception/BEV math, EKF formulation, Stanley & skewed-cosine S-curve control laws, 9-state FSM, and live Gazebo + RViz2 demo commands).
- **[Simulation Results, Plots & Performance Analysis](simulation/SIMULATION_RESULTS_AND_ANALYSIS.md)** — Covers Sections 7.1–7.4 and Technical Report Sections 4, 9–11 (3-run competition benchmarks, 5 engineering plots, 3 live BEV camera overlays, EKF vs. raw odometry analysis, and [benchmark_summary.csv](simulation/benchmark_summary.csv)).
- **[Task 1 Hardware Commissioning & Validation Report](hardware_validation/TASK1_HARDWARE_VALIDATION_REPORT.md)** — Confirmed 4WD channel remapping (`M1=RL, M2=RR, M3=FL, M4=FR`), full 4-sensor calibration, EKF validation, and physical Task 1 track trials (`0.22–0.75 m/s`, `0` tape touches).
- **[Task 2 Hardware Optimization & Validation Report](hardware_validation/TASK2_HARDWARE_VALIDATION_REPORT.md)** — ESP32 50 Hz MPU6050 gyro-lead inner yaw loop, S-curve + early EKF→camera handover, 3-tape auto-lane detection, smooth straight-line finish braking, and validated physical runs (`13.58–13.75 s` over `8.0 m` and `16.11–16.55 s` over the full `10.02 m` track with 2× `40 cm` obstacles, `0` hits, `0.84–0.98 cm` RMSE).
- **[CAD & URDF Validation Report](urdf/VALIDATION_REPORT.md)** — SolidWorks `Assem2.SLDASM` dimensions, mass/inertia validation (`3.553 kg`), TF tree, and orthographic/isometric views.
- **[Final Physical Experiment Guide & Observation Kit](hardware_validation/FINAL_PHYSICAL_EXPERIMENT_GUIDE.md)** — Repeatable 3-run 10.0 m competition protocol, pre-run hardware checklist, localhost 50 Hz CSV recorder (`scripts/record_physical_run.py`), automated metric/plot extractor (`scripts/analyze_physical_runs.py`), and recording template (**Pending Final Physical Validation**).
- **[Final Requirements Audit](FINAL_REQUIREMENTS_AUDIT.md)** — Complete compliance matrix against the official MCT443s project description, 4WD instructor confirmation flag, and remaining submission deliverables.
- **[MATLAB/Simulink Bonus (Sec. 5.7 — Completed Offline)](../matlab_simulink/README.md)** — Full Simulink Task 1 & Task 2 models, 66 offline runs, Bode/GM/PM/DM stability analysis, and proposed parameter handoff (`matlab_simulink_bonus/`).
- **Automated Regression Suite:** `colcon test` / `pytest` (**`43/43`** passing tests across `amr_robot` & `amr_sim`).
- **Hardware Preparation & 4-Sensor Calibration Guide:** See [hardware/README.md](../hardware/README.md).

## Remaining Final Submission Deliverables (Sections 9.1–9.4)
- **Final 10.0 m Physical Validation Runs:** Execute 3-run sets per task using [FINAL_PHYSICAL_EXPERIMENT_GUIDE.md](hardware_validation/FINAL_PHYSICAL_EXPERIMENT_GUIDE.md).
- **Final Technical Report (Sec. 9.1):** Compile formatted PDF/Word report from the validated docs and figures.
- **Project Video (Sec. 9.3):** 5–10 min 1080p video showing the robot, Gazebo + RViz2 simulation (`rviz:=true`), ROS 2 architecture (`rqt_graph`), execution of Tasks 1 & 2, and observations *(do not commit raw `.mp4`/`.mov` files to Git)*.
- **Team Responsibility Sheet (Sec. 9.4):** Final signed contribution sheet for all 8 team members.
- **Repository Visibility (Sec. 9.2):** Keep Private until the Week 15 submission deadline, then switch to Public.
