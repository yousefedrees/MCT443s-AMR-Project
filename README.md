# MCT443s Autonomous Mobile Robot (AMR) Project

> **Course:** MCT443s Design of Autonomous Systems  
> **Team Size:** 8 Students (4 Subteams)  
> **Platform:** Differential Drive · Raspberry Pi 4 (4GB) + ESP32  
> **Software Stack:** Ubuntu 24.04 · ROS 2 Jazzy Jalisco · Gazebo Sim 8.15 (Harmonic) · MATLAB/Simulink (Bonus)  
> **Repository Visibility Policy (Section 9.2):** Keep this repository **Private** until the Week 15 submission deadline, then switch to **Public** at submission.

---

## Repository Structure

```text
MCT443s-AMR-Project/
├── ros2_ws/
│   └── src/                # ROS 2 Jazzy packages (Subteams A, B, C)
│       ├── amr_description/    # URDF/Xacro robot model (M1)
│       ├── amr_gazebo/         # Gazebo Harmonic Task 1 & 2 worlds + bridge (M1)
│       ├── amr_bringup/        # Sim & hardware launch files + YAML profiles (M1)
│       ├── amr_perception/     # Camera lane detector + obstacle detector (M2, M5)
│       ├── amr_localization/   # Odometry + IMU EKF state estimation (M4, M1)
│       ├── amr_control/        # Motion controller + Task 1/2 sensor-triggered FSM (M3, M6)
│       └── amr_hardware/       # ESP32 Serial bridge + sensor drivers (M1, M2, M7)
├── esp32_firmware/         # Low-level ESP32 code: encoders, IMU, motor PID, serial (M7)
├── matlab_simulink/        # Optional MATLAB/Simulink bonus models & analysis (M4, M6)
├── hardware/               # CAD mounts, wheel/caster mod docs, wiring & power (M8, M7)
├── docs/                   # Technical report drafts, test logs, video assets (M8 + All)
├── .gitignore
└── README.md
```

---

## Subteams & Ownership

| Subteam | Members | Focus Area | Branch |
|---|---|---|---|
| **Subteam A** | M1 (ROS 2), M4 (MATLAB) | ROS 2 Architecture, Gazebo Sim, Math Modeling & State Estimation | `subteam-a-sim-arch` |
| **Subteam B** | M2 (ROS 2), M5 (OpenCV) | Perception & Sensing (Black-Tape Lane Vision + Obstacle Detection) | `subteam-b-perception` |
| **Subteam C** | M3 (ROS 2), M6 (MATLAB) | Motion Control, Sensor-Triggered Task FSM, Simulink Bonus & Speed Tuning | `subteam-c-control` |
| **Subteam D** | M7 (ESP32), M8 (Mech/Docs) | ESP32 Firmware, Mechanical Mods, 10 m Track Testing, Report & Video | `subteam-d-hardware-docs` |

---

## Git Workflow

1. **Never push untested work directly to `main`.**
2. Work on your subteam branch (or a feature branch off it) and open a Pull Request to `main` with the matching subteam label and milestone (`M1`–`M5`).
3. Use `Issues` + `Milestones` (`M1`–`M5`) to track weekly exit gates.

---

## How to Build & Run *(To Be Populated)*

- **ROS 2 Jazzy + Gazebo Harmonic Simulation:** *(Commands will be added in Week 11–12)*
- **Raspberry Pi 4 + ESP32 Hardware Deployment:** *(Commands will be added in Week 12–13)*
- **MATLAB/Simulink Bonus Models:** *(Instructions will be added in Week 11–12)*
