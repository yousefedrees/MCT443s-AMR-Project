# MCT443s Autonomous Mobile Robot (AMR) Project

> **Course:** MCT443s Design of Autonomous Systems
> **Team Size:** 8 Students (4 Subteams · 3 ROS 2 + 5 Specialists)
> **Platform:** 4WD Skid-Steer (`38.5 × 29.5 × 24.15 cm`, `29.5 cm ≤ 30 cm`, `3.553 kg`) · Raspberry Pi 4 (8GB) + ESP32 + Hiwonder 4-Ch SA8870C I2C Motor Driver (`0x34`) + 4× GA25-370 (12V, 250 RPM) Motors
> **Sensors:** OV5647 5MP 130° CSI Camera · VL53L0X (or VL53L1X) 1D ToF LiDAR (`0x29`) · MPU6050 6-DOF IMU (`0x68`) · 4× Wheel Encoders (`1500 PPR`, side-averaged)
> **Software Stack:** Ubuntu 24.04 · ROS 2 Jazzy Jalisco · Gazebo Sim 8 (Harmonic) · MATLAB/Simulink (Optional Bonus)
> **Visibility Policy (Section 9.2):** Keep this repository **Private** until the Week 15 submission deadline, then switch to **Public** at submission.

---

## Repository Structure

```text
MCT443s-AMR-Project/
├── ros2_ws/
│   └── src/
│       ├── amr_interfaces/     # [ament_cmake · Laptop + Pi 4] LaneState.msg, ObstacleState.msg
│       ├── amr_robot/          # [ament_python · Laptop + Pi 4] Core ROS 2 nodes, pure URDF, configs, launch, unit tests
│       │   ├── amr_robot/      #   lane_node.py, obstacle_node.py, control_node.py, env_viz_node.py,
│       │   │                   #   esp32_bridge_node.py, imu_gyro_calib.py, tof_calib_node.py, encoder_filter_node.py,
│       │   │                   #   goto_pose_node.py, hw_gui.py, run_gui.py
│       │   ├── urdf/           #   amr.urdf.xacro (pure ROS 2 4WD skid-steer CAD model, no Gazebo plugins)
│       │   ├── config/         #   lane_vision.yaml, safe_mode.yaml, fast_mode.yaml, ekf.yaml,
│       │   │                   #   camera_calib.yaml, imu_calib.yaml, tof_calib.yaml, encoder_calib.yaml, robot_physical_parameters.yaml
│       │   ├── launch/         #   core.launch.py (shared), real.launch.py (Pi 4), display.launch.py (RViz URDF)
│       │   └── test/           #   pytest unit tests (ObstacleFilter, EncoderOdomFilter, serial protocol, S-curve)
│       └── amr_sim/            # [ament_python · Laptop Only — COLCON_IGNORE on Pi 4]
│           ├── urdf/           #   amr_gz.urdf.xacro (includes amr_robot URDF + Gazebo physics & sensor plugins)
│           ├── worlds/         #   Gazebo Harmonic Task 1 (1-lane) & Task 2 (2-lane + obstacles) worlds
│           ├── config/         #   gz_bridge.yaml
│           ├── rviz/           #   sim_demo.rviz (live 3D environment markers, EKF vs raw path, BEV camera overlay)
│           ├── launch/         #   sim.launch.py (Gazebo + ros_gz_bridge + core + optional RViz2), gazebo_empty.launch.py
│           ├── amr_sim/        #   sim_gui.py (PyQt5 Simulation Mission Control & Viva Demo Studio)
│           └── test/           #   pytest asset & topic-contract regression tests
├── esp32_firmware/             # Arduino IDE 4WD ESP32 firmware (Hiwonder 0x34, MPU6050 0x68, VL53L0X/L1X 0x29, 230400-baud Serial)
├── matlab_simulink/            # Optional MATLAB/Simulink bonus (Section 5.7)
├── hardware/                   # 4WD mechanical spec, mounts, power/E-Stop, and 4-sensor calibration checklist
├── docs/                       # Run manual, hardware calibration guide, Arabic viva PDF, math model, URDF & simulation plots
│   ├── RUN_MANUAL.md
│   ├── HW_GUI_CALIBRATION_GUIDE.md
│   ├── MCT443s_AMR_Complete_Guide_Arabic.pdf
│   ├── MATHEMATICAL_MODELING_AND_ARCHITECTURE.md
│   ├── simulation/             #   SIMULATION_RESULTS_AND_ANALYSIS.md, benchmark_summary.csv, figures/*.png
│   └── urdf/                   #   VALIDATION_REPORT.md + CAD orthographic/isometric views
├── launch_sim_gui.sh           # One-click Simulation Mission Control GUI (Laptop)
├── launch_hw_gui.sh            # One-click Remote Hardware Calibration & Control Studio GUI (Laptop -> Headless Pi 4)
├── launch_run_gui.sh           # One-click Competition Run & Monitor GUI (Zero-WiFi-DDS Race Mode, Manual 2D ToF Wall Map & On-Pi Go-To Pose)
├── .gitignore
└── README.md
```

---

## Verified Physical Hardware Performance (Historical 2026-12-18/20 Runs · Final 3-Run 10 m Validation Pending)

| Task & Profile | 8.0 m Practice | 10.02 m Track | Lateral `e_y` RMSE | Measured ToF / Stop Gap | Report |
|---|---:|---:|---:|---:|---|
| **Task 1 · Safe Mode** (`0.55 m/s`) | `15.0 s` | `~18.6 s` *(proj.)* | `0.67 cm` (`0` touches) | `49.0 cm` physical E-stop gap | [Task 1 Report](docs/hardware_validation/TASK1_HARDWARE_VALIDATION_REPORT.md) |
| **Task 1 · Fast Mode** (`0.72–0.75 m/s`) | **`11.5–12.0 s`** | **`~14.5 s`** *(proj.)* | `0.86–1.23 cm` (`0` touches) | `21.8 cm` ToF E-stop @ `0.72 m/s` | [Task 1 Report](docs/hardware_validation/TASK1_HARDWARE_VALIDATION_REPORT.md) |
| **Task 2 · Fast Mode** (`0.74/0.58` validated; `0.80/0.65` default; 2× `40 cm` obs) | **`13.58–13.75 s`** *(R & L)* | **`16.11–16.55 s`** *(auto-lane `0.90 s`)* | **`0.84–0.98 cm`** | **`0.55–0.86 m`** *(measured ToF, `0` hits)* | [Task 2 Report](docs/hardware_validation/TASK2_HARDWARE_VALIDATION_REPORT.md) |
| **Final 3-Run 10.0 m Physical Competition Set** (`safe_mode` & `fast_mode`) | — | **Pending Final Physical Validation** | **Pending** | **Pending** | [Experiment Guide](docs/hardware_validation/FINAL_PHYSICAL_EXPERIMENT_GUIDE.md) |

## Verified Simulation Performance (Finalized Gazebo Harmonic · 2026-12-23 · 0 Tape Touches · 0 Collisions)

| Profile | Best Task 1 (10 m) | Best Task 2 (22 cm Obs) | Best Task 2 (40 cm HW Obs) | Combined Best (T1 + T2) | Outer Tape Touches | Min Geom. OBB Clearance (22 cm / 40 cm) |
|---|---:|---:|---:|---:|---:|---:|
| **Final Safe (`0.55 / 0.36 m/s`, `sim_safe_mode.yaml`)** | `18.38 s` *(avg `18.43 s`)* | `21.54 s` *(avg `21.55 s`)* | `21.44 s` | `39.92 s` | `0` | `12.1 cm` / `3.2 cm` |
| **Final Fast (`0.80 / 0.65 m/s`, `sim_fast_mode.yaml`, `hard_estop=0.18`)** | **`12.78 s`** *(avg `12.78 s`)* | **`13.64 s`** *(avg `13.68 s`)* | **`13.64 s`** *(avg `13.72 s`)* | **`26.42 s`** | **`0`** | **`11.1 cm` / `2.3 cm`** |

*(Historical pre-sync Gazebo `0.35/0.25` & `0.95/0.60 m/s` benchmarks are preserved in [SIMULATION_RESULTS_AND_ANALYSIS.md](docs/simulation/SIMULATION_RESULTS_AND_ANALYSIS.md#7-historical-simulation-archive-pre-hardware-sync-035--025--095--060-ms).)*

See [Simulation Results, Plots & 3-Run Benchmarks](docs/simulation/SIMULATION_RESULTS_AND_ANALYSIS.md), [Mathematical Modeling & Architecture](docs/MATHEMATICAL_MODELING_AND_ARCHITECTURE.md), and [Final Requirements Audit](docs/FINAL_REQUIREMENTS_AUDIT.md).

---

## Frozen ROS 2 Topic Interface Contract (Identical in Sim & Real)

| Topic | Message Type | Rate | Publisher (Real / Sim) | Subscriber |
|---|---|---|---|---|
| `/camera/image_raw` | `sensor_msgs/msg/Image` | 30 Hz | `camera_ros` / `ros_gz_bridge` | `lane_node` |
| `/task/active_lane` | `std_msgs/msg/Int8` (`0` Auto / `+1` R / `-1` L) | 20 Hz | `control_node` | `lane_node`, `env_viz_node` |
| `/perception/lane_state` | `amr_interfaces/msg/LaneState` | 30 Hz | `lane_node` | `control_node`, `env_viz_node` |
| `/perception/detected_lane` | `std_msgs/msg/Int8` (`+1` R / `-1` L / `0`) | 30 Hz *(startup only)* | `lane_node` | `control_node` |
| `/tof/range` | `sensor_msgs/msg/Range` | 30–50 Hz | `tof_calib_node` / `ros_gz_bridge` | `obstacle_node`, RViz2 |
| `/perception/obstacle_state` | `amr_interfaces/msg/ObstacleState` | 25 Hz | `obstacle_node` | `control_node`, `env_viz_node` |
| `/wheel/odom_raw` & `/imu/data_raw` | `nav_msgs/msg/Odometry`, `sensor_msgs/msg/Imu` | 50 Hz | `encoder_filter_node` & `esp32_bridge_node` / `ros_gz_bridge` | `ekf_filter_node` |
| `/odometry/filtered` (+ TF) | `nav_msgs/msg/Odometry` | 50 Hz | `ekf_filter_node` (sole `odom -> base_footprint` owner) | `control_node`, `env_viz_node` |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | 50 Hz | `control_node` | `esp32_bridge_node` / `ros_gz_bridge` |
| `/viz/environment_markers`, `/viz/ekf_path`, `/viz/raw_odom_path` | `MarkerArray`, `Path` | 10 Hz | `env_viz_node` (sim/demo) | RViz2 (`sim_demo.rviz`) |

### ESP32 ↔ Raspberry Pi 4 USB Serial Protocol (230400 baud, XOR Checksum `*XX`)
```text
RPi 4 -> ESP32 (50 Hz): CMD,<v_mps>,<w_radps>,<estop_flag>*<XX>
RPi 4 -> ESP32 (bench): MTEST,<ch_1_to_4>,<cmd_int>,<duration_ms>,<apply_sign>*<XX>
ESP32 -> RPi 4 (50 Hz): TEL,<t_ms>,<vL>,<vR>,<ticksL>,<ticksR>,<yaw>,<gz>,<ax>,<tof_mm>[,<ay>,<az>,<gx>,<gy>[,<tM1>,<tM2>,<tM3>,<tM4>,<vM1>,<vM2>,<vM3>,<vM4>]]*<XX>
Motor Channel Mapping:  M1=RL (Rear Left), M2=RR (Rear Right), M3=FL (Front Left), M4=FR (Front Right) | LEFT=M1,M3 | RIGHT=M2,M4
Safety Watchdog:        If no valid CMD packet received for > 300 ms -> all 4 motors = 0 (hard brake)
```

---

## Subteams & Ownership

| Subteam | Members | Focus Area | Branch |
|---|---|---|---|
| **Subteam A** | M1 (ROS 2), M4 (MATLAB) | 3-Package ROS 2 Arch., Gazebo Harmonic Sim, Math Plant & EKF Localization | `subteam-a-sim-arch` |
| **Subteam B** | M2 (ROS 2), M5 (OpenCV) | `camera_ros` CSI Setup, unified OpenCV `lane_node`, `obstacle_node` & ToF Calibration | `subteam-b-perception` |
| **Subteam C** | M3 (ROS 2), M6 (MATLAB) | `control_node` (Stanley + S-Curve Task 1/2 FSM), Simulink Bonus & Speed Tuning | `subteam-c-control` |
| **Subteam D** | M7 (ESP32), M8 (Mech/Docs) | 4WD ESP32 Firmware, CAD/30 mm Couplers, Mounts, 10 m Track, Report & Video | `subteam-d-hardware-docs` |

---

## Git & Multi-Workspace Setup Rules

1. **Clone into a path without spaces** (e.g., `~/MCT443s-AMR-Project`).
2. **Never push directly to `main`.** Use your subteam branch and merge via Pull Request.
3. **Avoid ROS 2 underlay conflicts (one terminal = one workspace):** Keep only `/opt/ros/jazzy/setup.bash` in `~/.bashrc`, add `alias ws_amr='source ~/MCT443s-AMR-Project/ros2_ws/install/setup.bash'`, build with `colcon build --symlink-install` in a fresh terminal, then run `ws_amr` in each terminal.
4. **Raspberry Pi 4:** Create `touch ~/MCT443s-AMR-Project/ros2_ws/src/amr_sim/COLCON_IGNORE` before building.

---

## How to Build, Test & Run

### 1. Build & Run Unit Tests
```bash
cd ~/MCT443s-AMR-Project/ros2_ws
colcon build --symlink-install
source install/setup.bash
colcon test && colcon test-result --all
```

### 2. Simulation Mission Control GUI & Live RViz2 Demo (Laptop)
```bash
# Option A — One-click Mission Control GUI (presets, live BEV camera, 2D EKF vs raw map, FSM & scorecard)
./launch_sim_gui.sh
# (or: source ~/MCT443s-AMR-Project/ros2_ws/install/setup.bash && ros2 run amr_sim sim_gui)

# Option B — Direct CLI launch (mode:=safe or mode:=fast; add rviz:=true for RViz2 demo)
source ~/MCT443s-AMR-Project/ros2_ws/install/setup.bash
ros2 launch amr_sim sim.launch.py task:=1 mode:=fast rviz:=true
ros2 launch amr_sim sim.launch.py task:=2 mode:=fast rviz:=true
# Disturbance recovery test (off-center & angled spawn) or headless benchmarking (headless:=true):
ros2 launch amr_sim sim.launch.py task:=1 mode:=safe spawn_y:=0.03 spawn_yaw:=-0.087 rviz:=true
```

### 3. Competition Runs, Hardware Bringup & Calibration (Headless Raspberry Pi 4 + ESP32)
```bash
# Option A — Competition Run & Monitor GUI (Recommended for Competition & Track Runs — no calibration clutter)
# (Zero-WiFi-DDS Race Mode, Pre-Run Camera Check, 2D track & obstacle map, automatic Manual 2D Free-Space ToF Wall Map
#  with live (X, Y, theta) HUD, pre-run v_cruise/v_switch, editable Pi IP dropdown, gated W/A/S/D Manual Test Drive & on-Pi Go-To Pose)
./launch_run_gui.sh
# (or: source ~/MCT443s-AMR-Project/ros2_ws/install/setup.bash && ros2 run amr_robot run_gui)

# Option B — Remote Hardware Calibration & Control Studio GUI (for bench setup & 4-sensor calibration)
# (Persistent Spacebar E-STOP, gated teleop, 4-sensor calibration wizards, BEV lighting tuner, YAML SCP sync & real.launch.py)
./launch_hw_gui.sh
# (or: source ~/MCT443s-AMR-Project/ros2_ws/install/setup.bash && ros2 run amr_robot hw_gui)

# Option C — Direct SSH CLI on Raspberry Pi 4
touch ~/MCT443s-AMR-Project/ros2_ws/src/amr_sim/COLCON_IGNORE
cd ~/MCT443s-AMR-Project/ros2_ws && colcon build --symlink-install
source install/setup.bash
# Task 1 (safe mode first, then fast mode)
ros2 launch amr_robot real.launch.py mode:=safe
ros2 launch amr_robot real.launch.py mode:=fast enable_lane_switch:=false target_distance_m:=10.02
# Task 2 (hardware-validated fast mode; active_lane:=0 auto-detects R/L from 3-tape BEV; optional v_cruise / v_switch overrides)
ros2 launch amr_robot real.launch.py mode:=fast enable_lane_switch:=true target_distance_m:=10.02 active_lane:=0 obstacle_detect_dist_m:=1.08 obstacle_clear_dist_m:=1.28 v_cruise:=0.80 v_switch:=0.65
```

#### Run control

- **Race setup** shows the selected preset. Editing a parameter clears the highlight when the settings no longer match a preset. Selecting a preset again restores its speeds and distances.
- **Camera check** starts a preview with the motors off. **Launch run** stops the preview before starting the race. **Cancel** or **Space** cancels a pending launch. Space also sends E-STOP while the window has focus.
- **Manual drive** opens the wall map and driving controls. Switching back to Race setup disarms manual drive. The bridge can stay active until stopped or replaced by a race.
- **Turn** sets rotation speed in rad/s. **A** / **Left** turns counterclockwise (CCW, positive) and **D** / **Right** turns clockwise (CW, negative). Changes apply during held or latched turns. Press **X** to stop. Compare the command with the EKF or wheel encoder (ENC) estimate. For Go-To, Turn sets an upper limit (clamped to `0.35–3.50 rad/s` so the 4WD chassis does not stall). The Pi needs the updated `goto_pose_node` for live limit changes.
- **Pi tools** contains the remote workspace path and ROS cleanup command. Use **Test SSH** to check the selected host.
- **Console** and **Scorecard** share a resizable panel below the map. Race mode uses SSH updates and limits the sensor readings available for CSV logging. Enabling live video switches off race mode.

#### Hardware references

- **ESP32 Firmware:** Flash `esp32_firmware/amr_esp32_firmware/amr_esp32_firmware.ino` via Arduino IDE or `arduino-cli` on Pi (see [esp32_firmware/README.md](esp32_firmware/README.md)).
- **Hardware Calibration Checklist (Camera, IMU, ToF, Encoders):** See [hardware/README.md](hardware/README.md).
- **Documentation & Validation:** [Complete Run Manual](docs/RUN_MANUAL.md) · [Hardware GUI Calibration Guide](docs/HW_GUI_CALIBRATION_GUIDE.md) · [Final Physical Experiment Guide](docs/hardware_validation/FINAL_PHYSICAL_EXPERIMENT_GUIDE.md) · [Task 1 Hardware Report](docs/hardware_validation/TASK1_HARDWARE_VALIDATION_REPORT.md) · [Task 2 Hardware Report](docs/hardware_validation/TASK2_HARDWARE_VALIDATION_REPORT.md) · [Arabic Viva Guide (PDF)](docs/MCT443s_AMR_Complete_Guide_Arabic.pdf) · [MATHEMATICAL_MODELING_AND_ARCHITECTURE.md](docs/MATHEMATICAL_MODELING_AND_ARCHITECTURE.md) · [SIMULATION_RESULTS_AND_ANALYSIS.md](docs/simulation/SIMULATION_RESULTS_AND_ANALYSIS.md) · [VALIDATION_REPORT.md](docs/urdf/VALIDATION_REPORT.md) · [Final Requirements Audit](docs/FINAL_REQUIREMENTS_AUDIT.md)
- **MATLAB/Simulink Bonus (Completed Offline):** See [matlab_simulink/README.md](matlab_simulink/README.md) and [matlab_simulink_bonus/README.md](matlab_simulink/matlab_simulink_bonus/README.md).
