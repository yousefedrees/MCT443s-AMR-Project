# MCT443s AMR — Complete Run & Operations Manual

> **Target Stack:** Ubuntu 24.04 LTS · ROS 2 Jazzy Jalisco · Gazebo Harmonic (`gz-sim 8`) · PyQt5  
> **Robot:** 4WD Skid-Steer AMR (`4× GA25-370 12V 250 RPM`, `29.5 cm` wide, `3.553 kg`)

---

## Table of Contents
1. [First-Time Setup, Build & Unit Tests](#1-first-time-setup-build--unit-tests)
2. [Quickest Way: Simulation Mission Control GUI](#2-quickest-way-simulation-mission-control-gui)
3. [Running Simulation from CLI (`sim.launch.py`)](#3-running-simulation-from-cli-simlaunchpy)
4. [URDF Inspection & Empty World Launch](#4-urdf-inspection--empty-world-launch)
5. [Live Monitoring, Viva Demo & Debugging Commands](#5-live-monitoring-viva-demo--debugging-commands)
6. [Hardware Bringup & 4-Sensor Calibration (Raspberry Pi 4 + ESP32)](#6-hardware-bringup--4-sensor-calibration-raspberry-pi-4--esp32)
7. [Troubleshooting Quick Reference](#7-troubleshooting-quick-reference)

---

## 1. First-Time Setup, Build & Unit Tests

### 1.1 Shell Convenience Alias (Recommended)
Keep only `/opt/ros/jazzy/setup.bash` in `~/.bashrc`, and add an alias for the project workspace:
```bash
echo "alias ws_amr='source ~/MCT443s-AMR-Project/ros2_ws/install/setup.bash'" >> ~/.bashrc
source ~/.bashrc
```

### 1.2 Build Workspace (Laptop — All 3 Packages)
Always build in a **clean terminal** (without sourcing another ROS 2 workspace):
```bash
cd ~/MCT443s-AMR-Project/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```
*(Because `--symlink-install` is used, edits to Python nodes, launch files, and YAML configs take effect immediately without rebuilding. Rebuild only when adding new files, new entry points, or editing `.msg` files.)*

### 1.3 Run Automated Unit & Regression Tests (`43` `amr_robot` + `amr_sim` Tests)
```bash
cd ~/MCT443s-AMR-Project/ros2_ws
source install/setup.bash
colcon test && colcon test-result --all
```

---

## 2. Quickest Way: Simulation Mission Control GUI

The built-in **PyQt5 Mission Control Studio** lets you switch tasks, speed profiles, spawn offsets, RViz2, headless mode, live BEV camera feed, 2D EKF vs. raw odometry map, disturbance injection, live OpenCV tuning, and a Section 7.3 run scorecard with one click:

```bash
cd ~/MCT443s-AMR-Project
./launch_sim_gui.sh
```
Or from any sourced terminal:
```bash
ws_amr
ros2 run amr_sim sim_gui
```

**Built-in One-Click GUI Actions:**
- **Presets:** `T1 · Safe (0.55 m/s)`, `T1 · Fast (0.80 m/s)`, `T2 · Safe (0.55/0.36)`, `T2 · Fast (0.80/0.65)`, `Viva Demo (T2+RViz)` (`2_40cm`), `Disturb (+3cm, -5°)`.
- **Lifecycle:** `▶ Launch Sim` · `■ Stop` (clean `SIGINT` teardown) · `↻ Clean Restart Run`.
- **Viva Tools:** `⚡ Inject Disturbance (+3.5 cm, -6°)` mid-run · `🕸 Open rqt_graph` · `👁 Open RViz2` · `🧪 Run colcon test` · `📄 Arabic Viva Guide (PDF)`.
- **Live Vision Tuner:** Adjust `max_tape_gray` and `adaptive_c` on `/lane_node` while running.

---

## 3. Running Simulation from CLI (`sim.launch.py`)

### 3.1 All `sim.launch.py` Arguments & Defaults

| Argument | Default | Allowed Values | Description |
|---|---:|---|---|
| `task` | `1` | `1`, `2`, `2_40cm`, `2_shifted`, `empty` | `1` = 10 m single lane; `2` = 10 m two-lane + 22 cm obs @ 4 m R & 8 m L; `2_40cm` = 40 cm HW-equivalent obs; `2_shifted` = 3.2 m R & 7.1 m L; `empty` = flat arena |
| `mode` | `safe` | `safe`, `fast` | `safe` (`0.55 / 0.36 m/s`) or `fast` (`0.80 / 0.65 m/s`) |
| `profile` | `sim` | `sim`, `hw` | `sim` loads `amr_sim/config/sim_{safe,fast}_mode.yaml`; `hw` loads `amr_robot/config/{safe,fast}_mode.yaml` |
| `active_lane` | `1` | `1`, `-1`, `0` | Initial starting lane (`+1` Right, `-1` Left, `0` auto-detect in Task 2) |
| `target_distance_m` | `10.02` | float `[m]` | Course finish distance |
| `v_cruise` / `v_switch` | `-1.0` | float `[m/s]` | Optional runtime speed overrides (`<= 0` uses profile YAML) |
| `enable_ekf` | `true` | `true`, `false` | `true` = `ekf_filter_node` owns `odom -> base_footprint` TF; `false` = Gazebo bridges raw `/tf` |
| `enable_viz` | `true` | `true`, `false` | Launches `env_viz_node` (`/viz/environment_markers`, `/viz/ekf_path`, `/viz/raw_odom_path`) |
| `rviz` | `false` | `true`, `false` | Opens RViz2 preloaded with `amr_sim/rviz/sim_demo.rviz` |
| `headless` | `false` | `true`, `false` | Runs Gazebo server headless (`-s`, no GUI) for faster batch trials |
| `camera_tilt_deg` | `30.0` | `0.0`, `15.0`, `30.0`, `45.0`, `60.0` | Downward camera pitch in URDF (must match `lane_vision.yaml`) |
| `spawn_x` | `0.0` | float `[m]` | Initial robot X position |
| `spawn_y` | `0.0` | float `[m]` | Initial robot Y lateral offset (`+` left, `-` right) |
| `spawn_z` | `0.005` | float `[m]` | Initial spawn height above ground |
| `spawn_yaw` | `0.0` | float `[rad]` | Initial robot heading (`+` CCW / left; e.g., `-0.087` = `-5°`) |

### 3.2 Ready-to-Run CLI Recipes

```bash
ws_amr

# Task 1 — Safe Mode (0.55 m/s, ~18.38 s)
ros2 launch amr_sim sim.launch.py task:=1 mode:=safe

# Task 1 — Fast Mode (0.80 m/s, ~12.78 s)
ros2 launch amr_sim sim.launch.py task:=1 mode:=fast

# Task 2 — Safe Mode (22 cm obs @ 4m R & 8m L, ~21.54 s)
ros2 launch amr_sim sim.launch.py task:=2 mode:=safe

# Task 2 — Fast Mode (0.80 / 0.65 m/s, ~13.64 s, 0 tape touches, hard_estop=0.18 m)
ros2 launch amr_sim sim.launch.py task:=2 mode:=fast

# Task 2 — Hardware-Equivalent 40 cm Full-Lane Obstacles (~13.64 s Fast, ~21.44 s Safe)
ros2 launch amr_sim sim.launch.py task:=2_40cm mode:=fast rviz:=true

# Task 2 — Sensor-Triggered Proof (Shifted Obstacles @ 3.2m R & 7.1m L, ~13.78 s)
ros2 launch amr_sim sim.launch.py task:=2_shifted mode:=fast

# Disturbance-Recovery Test (spawn +3 cm left & -5 deg heading)
ros2 launch amr_sim sim.launch.py task:=1 mode:=safe spawn_y:=0.03 spawn_yaw:=-0.087 rviz:=true

# Headless Batch Validation (runs full 24-trial Gazebo benchmark suite)
python3 ~/MCT443s-AMR-Project/scripts/run_gazebo_validation.py
```

---

## 4. URDF Inspection & Empty World Launch

### 4.1 Static URDF Viewer in RViz2 (with Wheel Joint Sliders)
```bash
ws_amr
ros2 launch amr_robot display.launch.py camera_tilt_deg:=30.0 gui:=true
```
Arguments: `camera_tilt_deg` (default `30.0`), `gui` (`true` = `joint_state_publisher_gui` sliders, `false` = headless publisher).

### 4.2 Empty Gazebo World (Manual Teleop / Physics Test)
```bash
ws_amr
ros2 launch amr_sim gazebo_empty.launch.py camera_tilt_deg:=30.0 enable_gz_tf:=true
```
Drive manually in a second terminal:
```bash
ws_amr
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}, angular: {z: 0.0}}" -r 20
```

### 4.3 Validate Xacro / URDF / SDF Conversion
```bash
ws_amr
xacro $(ros2 pkg prefix amr_sim)/share/amr_sim/urdf/amr_gz.urdf.xacro > /tmp/amr_gz.urdf
check_urdf /tmp/amr_gz.urdf
gz sdf -p /tmp/amr_gz.urdf > /dev/null && echo "SDF VALID"
```

---

## 5. Live Monitoring, Viva Demo & Debugging Commands

Run any of these in a **second terminal** (`ws_amr`) while `sim.launch.py` is running:

### 5.1 Demonstrate ROS 2 Architecture & Communication (Section 5.6)
```bash
ws_amr
rqt_graph                                                  # Visual node & topic graph
ros2 node list                                             # List all active nodes
ros2 topic list -t                                         # List topics with message types
ros2 topic hz /perception/lane_state /perception/obstacle_state /odometry/filtered /cmd_vel
ros2 topic info /tf -v                                     # Confirm ekf_filter_node owns odom->base_footprint
ros2 topic info /cmd_vel -v                                # Confirm single publisher (control_node)
```

### 5.2 Inspect Live Perception, Control FSM & Odometry
```bash
ws_amr
ros2 topic echo /control/state                             # Live 9-state FSM transitions
ros2 topic echo /task/active_lane                          # +1 Right / -1 Left
ros2 topic echo /perception/lane_state                     # e_y [m], e_psi [rad], confidence
ros2 topic echo /perception/obstacle_state                 # detected, dist_m, raw_m
ros2 run rqt_image_view rqt_image_view /perception/debug_image  # Live Raw + BEV video window
```

### 5.3 Inject a Mid-Run Disturbance in Gazebo (Live Recovery Demo)
```bash
# Perturb robot in Task 1 to x=2.0 m, y=+3.5 cm, yaw=-6 deg
gz service -s /world/task1_lane_world/set_pose \
  --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 2000 \
  --req 'name: "mct443s_amr", position: {x: 2.0, y: 0.035, z: 0.005}, orientation: {x: 0.0, y: 0.0, z: -0.05234, w: 0.99863}'
```

### 5.4 Live OpenCV Threshold Tuning (No Rebuild or Restart!)
```bash
ws_amr
ros2 param set /lane_node max_tape_gray 110
ros2 param set /lane_node adaptive_c 15.0
ros2 param set /lane_node max_tape_chroma 40
```

### 5.5 Record a `ros2 bag` for Post-Run Analysis / Report Plots
```bash
ws_amr
ros2 bag record -o ~/amr_task2_bag \
  /clock /control/state /task/active_lane /perception/lane_state \
  /perception/obstacle_state /odometry/filtered /wheel/odom_raw /imu/data_raw /tof/range /cmd_vel
```

---

## 6. Hardware Bringup & 4-Sensor Calibration (Raspberry Pi 4 + ESP32)

### 6.0a Competition Run & Monitor GUI (Recommended for Track & Competition Runs)
For clean, distraction-free Task 1 / Task 2 competition runs (without calibration tabs) plus safe manual driving & on-Pi Go-To Pose `(x, y, θ)` free testing, launch the dedicated **Competition Run & Monitor Studio**:

```bash
cd ~/MCT443s-AMR-Project
./launch_run_gui.sh
# (or: ws_amr && ros2 run amr_robot run_gui --pi amr@192.168.8.238)
```

**Key Features:**
- **Zero-Wi-Fi-DDS Race Mode (Recommended for 10 m Races):** Runs all ROS 2 traffic strictly on Raspberry Pi `LOCALHOST` (zero Wi-Fi DDS backpressure on `ekf_filter_node` at 7–10 m range) while parsing live FSM state, timer, lane switches, obstacle markers, and final distance `s` over SSH. Optional `Live BEV Camera during motion` switches to `BEST_EFFORT depth=1` DDS mode when desired.
- **Pre-Run Camera Check (Motors OFF):** Starts only `camera_node + lane_node` so you can verify all 3 parallel tapes and auto-lane lock before launching a run; automatically stops cleanly when you click `LAUNCH RUN`.
- **Pre-Run Speed Overrides & Editable Pi IP Dropdown:** Adjust `Cruise Speed` (`0.80 m/s` Fast / `0.55 m/s` Safe) and `Switch Speed` (`0.65 m/s` Fast / `0.36 m/s` Safe) before any run, and switch between saved Pi hosts (`amr@192.168.8.238`, `amr@172.20.10.3`, etc.) with automatic `ROS_STATIC_PEERS` injection.
- **Corridor-Anchored 2D Track Canvas & Manual 2D Free-Space ToF Wall Map:** During autonomous runs, plots true track-aligned trajectory, deduplicated red `OBS` markers, and live dashed amber `ToF!` preview without raw EKF yaw drift. When **Manual Bridge** or **ARM Manual Drive** is activated, the 2D panel automatically switches to an isotropic **2D Free-Space Map & ToF Wall Scanner** with a live `(X, Y, θ)` + velocity + ToF HUD overlay, live `25°` ToF scan cone, spatially hashed wall polyline drawing from ToF hits (with conservative ray-clearing), pan/scroll-zoom, and `Auto-Fit` / `Clear Walls` controls.
- **Safe Gated Manual Test Drive & On-Pi Go-To Pose `(x, y, θ)`:** Launches `Manual Bridge` (`esp32_bridge_node + encoder_filter_node + tof_calib_node + obstacle_node + ekf_filter_node + goto_pose_node`) with `/cmd_vel` created only while armed (`W/A/S/D`, arrow keys, or D-pad; `X` to stop; `Space` for E-STOP; `Zero pose`, `Return to origin`). Adjusting **Turn** (`rad/s`) updates held/latched manual turns (`A` = CCW `+`, `D` = CW `-`) and live Go-To turn limits (`0.35–3.50 rad/s` floor on Go-To to prevent 4WD skid-steer stalling; requires the updated `goto_pose_node` on the Pi). Switching back to **Race setup** automatically disarms manual drive. Go-To Pose executes the 3-phase `ALIGN → DRIVE → SETTLE → FINAL_YAW` loop **directly on the Pi** over localhost DDS with glitch-filtered directional ToF emergency stop (`confirm_samples:=7`, blocks forward motion while allowing reverse & in-place turns).
- **Resizable Console / Scorecard & Pi Tools:** **Console** and **Scorecard** share a resizable bottom tabbed panel; **Pi tools** toggles the remote workspace path and Pi ROS cleanup button; **Race setup** highlights the active preset and clears the highlight when any parameter is edited.
- **Wi-Fi Latency Tip (Pi 4):** After a Pi reboot or Wi-Fi network switch, disabling Pi `wlan0` power save eliminates DDS latency blips in GUI/teleop mode:
  ```bash
  ssh -t amr@192.168.8.238 "sudo iw dev wlan0 set power_save off && iw dev wlan0 get power_save"
  ```

### 6.0b Remote Hardware Calibration & Control Studio GUI (Laptop → Headless Pi 4)
Run the dedicated hardware GUI on your **laptop** over Wi-Fi to control, calibrate, tune lighting, and launch autonomous runs on a headless Raspberry Pi 4 (or directly via Local USB):

```bash
# One-time Wi-Fi & passwordless SSH setup (run once on Laptop):
ssh-copy-id pi@raspberrypi.local          # Replace with your Pi username@IP if different
# Make sure BOTH Laptop and Pi 4 share the same ROS_DOMAIN_ID in ~/.bashrc:
#   export ROS_DOMAIN_ID=42

# Launch Hardware Studio on your Laptop:
cd ~/MCT443s-AMR-Project
./launch_hw_gui.sh
# (or: ws_amr && ros2 run amr_robot hw_gui)
```

**Built-in Hardware Safety & Workflow:**
- **Auto DDS / Hotspot Discovery:** Automatically forwards your laptop's `ROS_DOMAIN_ID`, `ROS_AUTOMATIC_DISCOVERY_RANGE`, and `ROS_STATIC_PEERS` (including your laptop IP) into remote Pi SSH sessions — works reliably even on iPhone hotspots that block UDP multicast.
- **Global Red E-STOP (`SPACE` key):** Latches `/estop = true` immediately to hard-brake all 4 motors.
- **Zero `/cmd_vel` Conflict:** Bench Teleop creates its `/cmd_vel` publisher only while explicitly armed (with a live `1 sub (CONNECTED)` indicator and optional Latch mode) and destroys it automatically when disarmed or before launching `real.launch.py`.
- **4 Tabs:** `1. Bench Test + Teleop` · `2. 4-Sensor Calibration` (IMU, 4WD Encoders, ToF + `scp` YAML sync to Pi) · `3. Hall Lighting + BEV` (live compressed Wi-Fi stream + instant `ros2 param set` + save/sync) · `4. Real Track Run` (`real.launch.py` + live FSM + 3-run scorecard).
- **Step-by-Step Calibration Walkthrough:** See [HW_GUI_CALIBRATION_GUIDE.md](HW_GUI_CALIBRATION_GUIDE.md).

### 6.1 Build on Raspberry Pi 4 (Skip Gazebo `amr_sim`)
```bash
touch ~/MCT443s-AMR-Project/ros2_ws/src/amr_sim/COLCON_IGNORE
cd ~/MCT443s-AMR-Project/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

### 6.2 `real.launch.py` Arguments & Launch Commands

| Argument | Default | Description |
|---|---:|---|
| `mode` | `safe` | `safe` (`0.55 / 0.36 m/s` hw-tuned) or `fast` (`0.80 / 0.65 m/s` competition fast mode) — always test `safe` first! |
| `enable_ekf` | `true` | Launch `ekf_filter_node` |
| `enable_lane_switch` | `false` | `false` = Task 1 (E-stop on obstacle, 1-lane `bev_y_half=0.36`); `true` = Task 2 (2-lane `bev_y_half=0.42`) |
| `target_distance_m` | `10.02` | Course finish distance `[m]` (`10.02` competition track, `8.00` practice track) |
| `active_lane` | `0` | Starting lane: `0` = auto-detect from 3-tape BEV in Task 2 (resolves to `+1` in Task 1); `+1` = Right; `-1` = Left |
| `enable_camera` | `true` | Launch `camera_ros` OV5647 CSI driver (`320×240 @ 30 FPS`) |
| `camera_tilt_deg` | `30.0` | Physical downward camera angle `[deg]` |
| `serial_port` | `/dev/ttyUSB0` | ESP32 USB-UART device (auto-falls back to `/dev/ttyUSB1`, `/dev/ttyACM0`) |
| `baud_rate` | `230400` | ESP32 serial baud rate |
| `apply_imu_calib` | `true` | Apply `imu_calib.yaml` in `esp32_bridge_node` (`false` during raw IMU calibration) |
| `enable_tof_calib` | `true` | Run `tof_calib_node --mode apply` (`/tof/range_raw -> /tof/range`) |
| `enable_encoder_filter` | `true` | Run `encoder_filter_node --mode filter` (`/wheel/odom_unfiltered -> /wheel/odom_raw`) |
| `obstacle_detect_dist_m` | `0.60` | ToF trigger threshold (`0.60` Task 1, `1.08` Task 2 fast mode) |
| `obstacle_clear_dist_m` | `0.80` | ToF clear hysteresis threshold (`0.80` Task 1, `1.28` Task 2 fast mode) |
| `v_cruise` | `-1.0` | Optional runtime override for cruise speed `[m/s]` (`<= 0` keeps YAML value) |
| `v_switch` | `-1.0` | Optional runtime override for lane-switch speed `[m/s]` (`<= 0` keeps YAML value) |

```bash
source /opt/ros/jazzy/setup.bash
source ~/camera_ws/install/setup.bash
ws_amr

# Task 1 (Safe Mode / Fast Mode)
ros2 launch amr_robot real.launch.py mode:=safe
ros2 launch amr_robot real.launch.py mode:=fast enable_lane_switch:=false target_distance_m:=10.02

# Task 2 — Hardware-Validated Fast Mode (auto-detects R/L starting lane when all 3 tapes are visible)
ros2 launch amr_robot real.launch.py mode:=fast enable_lane_switch:=true \
  target_distance_m:=10.02 active_lane:=0 \
  obstacle_detect_dist_m:=1.08 obstacle_clear_dist_m:=1.28

# Explicit starting-lane override (Right: active_lane:=1, Left: active_lane:=-1)

# Trigger Software Emergency Stop anytime from another terminal
ros2 topic pub --once /estop std_msgs/msg/Bool "{data: true}"
```

### 6.3 Hardware Calibration Utilities
```bash
ws_amr

# 1. Stationary IMU gyro bias & noise covariance (10 s still, 500 samples @ 50 Hz)
ros2 run amr_robot imu_gyro_calib --mode stationary --samples 500 \
  --yaml ~/MCT443s-AMR-Project/ros2_ws/src/amr_robot/config/imu_calib.yaml

# 2. IMU gyro Z-axis scale check (rotate 360 deg CCW)
ros2 run amr_robot imu_gyro_calib --mode z-scale --target-deg 360.0 \
  --yaml ~/MCT443s-AMR-Project/ros2_ws/src/amr_robot/config/imu_calib.yaml

# 3. VL53L0X ToF multi-point calibration & independent validation
ros2 run amr_robot tof_calib_node --mode calibrate \
  --yaml ~/MCT443s-AMR-Project/ros2_ws/src/amr_robot/config/tof_calib.yaml
ros2 run amr_robot tof_calib_node --mode validate \
  --yaml ~/MCT443s-AMR-Project/ros2_ws/src/amr_robot/config/tof_calib.yaml

# 4. 4WD Wheel Encoder straight-line radius & in-place skid track-width calibration
#    (Requires esp32_bridge_node running with -p odom_topic:=/wheel/odom_unfiltered)
ros2 run amr_robot encoder_filter_node --mode calibrate-straight --distance-m 2.0 \
  --yaml ~/MCT443s-AMR-Project/ros2_ws/src/amr_robot/config/encoder_calib.yaml
ros2 run amr_robot encoder_filter_node --mode calibrate-rotate --target-deg 360.0 \
  --yaml ~/MCT443s-AMR-Project/ros2_ws/src/amr_robot/config/encoder_calib.yaml
```

---

## 7. Troubleshooting Quick Reference

| Symptom | Cause & Fix |
|---|---|
| Gazebo fails to spawn or hangs on old world | Clean leftover processes: `pkill -f "gz sim"; pkill -f parameter_bridge; pkill -f ekf_node` |
| `control_node` stays in `EMERGENCY_STOP (competing /cmd_vel publisher)` | Another terminal or teleop node is publishing to `/cmd_vel`. Close it and verify `ros2 topic info /cmd_vel -v` shows only `control_node`. |
| `lane_node` shows `conf: 0.00` on real floor | Under bright glare, tune live: `ros2 param set /lane_node max_tape_gray 115` and `adaptive_c 14.0`, then save into `amr_robot/config/lane_vision.yaml`. |
| `colcon build` fails with mixed workspace paths | Open a **fresh terminal**, run `source /opt/ros/jazzy/setup.bash`, and rebuild inside `~/MCT443s-AMR-Project/ros2_ws`. |
| `/dev/ttyUSB0: Permission denied` on Raspberry Pi 4 | Add user to `dialout`: `sudo usermod -aG dialout $USER` and log out/in. |
| `sim_gui` doesn't show BEV video | Ensure `Stream Live BEV Video in GUI` checkbox is checked and simulation is running (`ROS 2 LIVE` indicator is green). |
| `ekf_filter_node` stalls or DDS lags over Wi-Fi at 7–10 m | Enable **`Race Mode: Zero Wi-Fi DDS`** in `./launch_run_gui.sh` (runs DDS strictly on Pi localhost), and disable Pi Wi-Fi power save: `ssh -t amr@<PI_IP> "sudo iw dev wlan0 set power_save off"`. |
| Go-To Pose test (`goto_pose_node`) CLI one-shot on Pi | Run on-Pi localhost mode: `ros2 run amr_robot goto_pose_node --oneshot --goal-x 5.0 --goal-y 0.0 --goal-theta-deg 90.0 --v-max 0.50 --w-max 0.90 --tof-dist 0.35`. |
