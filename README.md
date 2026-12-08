# MCT443s Autonomous Mobile Robot (AMR) Project

> **Course:** MCT443s Design of Autonomous Systems
> **Team Size:** 8 Students (4 Subteams · 3 ROS 2 + 5 Specialists)
> **Platform:** Differential Drive (~24 cm H, 27.8 cm W ≤ 30 cm) · Raspberry Pi 4 (8GB) + ESP32 + Hiwonder 4-Ch SA8870C I2C Motor Driver (`0x34`)
> **Sensors:** OV5647 5MP 130° CSI Camera · VL53L0X / VL53L1X 1D ToF LiDAR (`0x29`) · MPU6050 6-DOF IMU (`0x68`) · Wheel Encoders (`1500 PPR`)
> **Software Stack:** Ubuntu 24.04 · ROS 2 Jazzy Jalisco · Gazebo Sim 8.15 (Harmonic) · MATLAB/Simulink (Bonus)
> **Visibility Policy (Section 9.2):** Keep this repository **Private** until the Week 15 submission deadline, then switch to **Public** at submission.

---

## Repository Structure

```text
MCT443s-AMR-Project/
├── ros2_ws/
│   └── src/
│       ├── amr_interfaces/     # [ament_cmake · Laptop + Pi 4] LaneState.msg, ObstacleState.msg
│       ├── amr_robot/          # [ament_python · Laptop + Pi 4] Core ROS 2 nodes, URDF, YAML configs, launch files
│       │   ├── amr_robot/      #   lane_node.py, obstacle_node.py, control_node.py, esp32_bridge_node.py, imu_gyro_calib.py
│       │   ├── urdf/           #   amr.urdf.xacro (pure ROS 2, no Gazebo plugins)
│       │   ├── config/         #   lane_vision.yaml, safe_mode.yaml, fast_mode.yaml, camera_calib.yaml, imu_calib.yaml, ekf.yaml, ...
│       │   └── launch/         #   core.launch.py (shared), real.launch.py (Pi 4: RSP + esp32_bridge + camera_ros + core)
│       └── amr_sim/            # [ament_python · Laptop Only — COLCON_IGNORE on Pi 4]
│           ├── urdf/           #   amr_gz.urdf.xacro (includes amr_robot URDF + Gazebo plugins)
│           ├── worlds/         #   Gazebo Harmonic Task 1 & Task 2 worlds
│           ├── config/         #   gz_bridge.yaml
│           └── launch/         #   sim.launch.py (Gazebo + ros_gz_bridge + core)
├── esp32_firmware/             # Arduino IDE ESP32 firmware (Hiwonder 0x34, MPU6050 0x68, VL53L0X/L1X 0x29, 230400-baud Serial)
├── matlab_simulink/            # Optional MATLAB/Simulink bonus (Section 5.7): plant, EKF, Task 1 & Task 2 models
├── hardware/                   # Caster swap (H1), OV5647 & ToF mounts (H2–H3), isolated 5V/3A power & E-Stop (H4)
├── docs/                       # 11-section technical report drafts, 10 m track logs, 5–10 min video assets
├── .gitignore
└── README.md
```
*(Note: Additional packages can be added to `ros2_ws/src/` whenever needed; the core 3-package split above is just the default organization.)*

---

## Frozen ROS 2 Topic Interface Contract (Identical in Sim & Real)

| Topic | Message Type | Rate | Publisher (Real / Sim) | Subscriber |
|---|---|---|---|---|
| `/camera/image_raw` | `sensor_msgs/msg/Image` | 30 Hz | `camera_ros` / `ros_gz_bridge` | `lane_node` |
| `/task/active_lane` | `std_msgs/msg/Int8` (`+1` R / `-1` L) | 20 Hz | `control_node` | `lane_node` |
| `/perception/lane_state` | `amr_interfaces/msg/LaneState` | 25–30 Hz | `lane_node` | `control_node` |
| `/tof/range` | `sensor_msgs/msg/Range` | 30–50 Hz | `esp32_bridge_node` / `ros_gz_bridge` | `obstacle_node` |
| `/perception/obstacle_state` | `amr_interfaces/msg/ObstacleState` | 20–30 Hz | `obstacle_node` | `control_node` |
| `/wheel/odom_raw` & `/imu/data_raw` | `nav_msgs/msg/Odometry`, `sensor_msgs/msg/Imu` | 50 Hz | `esp32_bridge_node` / `ros_gz_bridge` | EKF (`robot_localization`) |
| `/odometry/filtered` (+ TF) | `nav_msgs/msg/Odometry` | 50 Hz | EKF node | `control_node` |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | 30–50 Hz | `control_node` | `esp32_bridge_node` / `ros_gz_bridge` |

### ESP32 ↔ Raspberry Pi 4 USB Serial Protocol (230400 baud, XOR Checksum `*XX`)
```text
RPi 4 -> ESP32 (50 Hz): CMD,<v_mps>,<w_radps>,<estop_flag>*<chk>
ESP32 -> RPi 4 (50 Hz): TEL,<t_ms>,<vL>,<vR>,<ticksL>,<ticksR>,<yaw>,<gz>,<ax>,<tof_mm>[,<ay>,<az>,<gx>,<gy>]*<chk>
Safety Watchdog:        If no valid CMD packet received for > 300 ms -> motors = 0 (hard brake)
```

---

## Subteams & Ownership

| Subteam | Members | Focus Area | Branch |
|---|---|---|---|
| **Subteam A** | M1 (ROS 2), M4 (MATLAB) | 3-Package ROS 2 Arch., Gazebo Harmonic Sim, Math Plant & EKF Localization | `subteam-a-sim-arch` |
| **Subteam B** | M2 (ROS 2), M5 (OpenCV) | `camera_ros` CSI Setup (W11), unified OpenCV `lane_node` & `obstacle_node` | `subteam-b-perception` |
| **Subteam C** | M3 (ROS 2), M6 (MATLAB) | `control_node` (Stanley/PID + Sensor-Triggered Task 1/2 FSM), Simulink Bonus & Speed Tuning | `subteam-c-control` |
| **Subteam D** | M7 (ESP32), M8 (Mech/Docs) | ESP32 Firmware, Omni→Caster Swap, Camera/ToF Mounts, 10 m Track, Report & Video | `subteam-d-hardware-docs` |

---

## Git & Multi-Workspace Setup Rules

1. **Clone into a path without spaces** (e.g., `~/MCT443s-AMR-Project`).
2. **Never push directly to `main`.** Use your subteam branch and merge via Pull Request.
3. **Avoid ROS 2 underlay conflicts (one terminal = one workspace):** Keep only `/opt/ros/jazzy/setup.bash` in `~/.bashrc` (do not auto-source another workspace), add `alias ws_amr='source ~/MCT443s-AMR-Project/ros2_ws/install/setup.bash'`, build with `colcon build --symlink-install` in a fresh terminal, then run `ws_amr` in each terminal using AMR nodes/topics.
4. **Raspberry Pi 4:** Create `touch ~/MCT443s-AMR-Project/ros2_ws/src/amr_sim/COLCON_IGNORE` before building.

## How to Build & Run
- **Simulation (Laptop):**
  ```bash
  cd ~/MCT443s-AMR-Project/ros2_ws && colcon build --symlink-install
  source install/setup.bash
  ros2 launch amr_sim sim.launch.py task:=1 mode:=safe
  ```
- **Hardware (RPi 4 + ESP32):**
  ```bash
  touch ~/MCT443s-AMR-Project/ros2_ws/src/amr_sim/COLCON_IGNORE
  cd ~/MCT443s-AMR-Project/ros2_ws && colcon build --symlink-install
  source install/setup.bash
  ros2 launch amr_robot real.launch.py mode:=safe
  ```
- **ESP32 Firmware:** Flash `esp32_firmware/amr_esp32_firmware/amr_esp32_firmware.ino` via Arduino IDE or `arduino-cli` (see `esp32_firmware/README.md`).
- **MATLAB/Simulink Bonus:** See `matlab_simulink/`.
