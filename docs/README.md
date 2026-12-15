# Project Documentation & Validation Logs

## Completed Simulation & Software Milestone Documentation
- **[Mathematical Modeling, Control Design & ROS 2 Architecture](MATHEMATICAL_MODELING_AND_ARCHITECTURE.md)** — Covers Sections 5.1–5.6 and Technical Report Sections 1–8 (4WD skid-steer kinematics, motion equations, URDF mass/inertia budget, perception/BEV math, EKF formulation, Stanley & skewed-cosine S-curve control laws, 9-state FSM, and live Gazebo + RViz2 demo commands).
- **[Simulation Results, Plots & Performance Analysis](simulation/SIMULATION_RESULTS_AND_ANALYSIS.md)** — Covers Sections 7.1–7.4 and Technical Report Sections 4, 9–11 (3-run competition benchmarks, 5 engineering plots, 3 live BEV camera overlays, EKF vs. raw odometry analysis, and [benchmark_summary.csv](simulation/benchmark_summary.csv)).
- **[CAD & URDF Validation Report](urdf/VALIDATION_REPORT.md)** — SolidWorks `Assem2.SLDASM` dimensions, mass/inertia validation (`3.553 kg`), TF tree, and orthographic/isometric views.
- **Automated Regression Suite:** `colcon test` (`8/8` passing `pytest` tests across `amr_robot` & `amr_sim`).
- **Hardware Preparation & 4-Sensor Calibration Guide:** See [hardware/README.md](../hardware/README.md).

## Remaining Final Submission Deliverables (Sections 5.7, 9.3, 9.4)
- **Project Video (Sec. 9.3):** 5–10 min 1080p video showing the robot, Gazebo + RViz2 simulation (`rviz:=true`), ROS 2 architecture (`rqt_graph`), execution of Tasks 1 & 2, and observations *(do not commit raw `.mp4`/`.mov` files to Git)*.
- **Team Responsibility Sheet (Sec. 9.4):** Final signed contribution sheet for all team members.
- **MATLAB/Simulink (Sec. 5.7 — Optional Bonus):** Placeholder in [matlab_simulink/README.md](../matlab_simulink/README.md).
