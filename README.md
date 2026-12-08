# MCT443s Autonomous Mobile Robot (AMR) Project

> **Course:** MCT443s Design of Autonomous Systems
> **Team Size:** 8 Students (4 Subteams · 3 ROS 2 + 5 Specialists)
> **Platform:** Differential Drive (~17 cm H, ≤ 30 cm W, target 22–26 cm) · Raspberry Pi 4 (4GB) + ESP32
> **Sensors:** OV5647 5MP 130° CSI Camera · 1× VL53L1X 1D ToF LiDAR (narrowed SPAD ROI) · I2C IMU · Quadrature Wheel Encoders
> **Software Stack:** Ubuntu 24.04 · ROS 2 Jazzy Jalisco · Gazebo Sim 8.15 (Harmonic) · MATLAB/Simulink (Bonus)
> **Visibility Policy (Section 9.2):** Keep this repository **Private** until the Week 15 submission deadline, then switch to **Public** at submission.

---

## Streamlined 3-Package Repository Structure

```text
MCT443s-AMR-Project/
├── ros2_ws/
│   └── src/
│       ├── amr_interfaces/     # [ament_cmake · Laptop + Pi 4] LaneState.msg, ObstacleState.msg
│       ├── amr_robot/          # [ament_python · Laptop + Pi 4] All nodes, pure ROS 2 URDF, YAML configs, core & real launch
│       │   ├── amr_robot/      #   lane_node.py (unified OpenCV + ROS 2), obstacle_node.py, control_node.py, esp32_bridge_node.py
│       │   ├── urdf/           #   amr.urdf.xacro (pure ROS 2, no Gazebo plugins)
│       │   ├── config/         #   lane_vision.yaml, safe_mode.yaml, fast_mode.yaml, camera_calib.yaml, ekf.yaml
│       │   └── launch/         #   core.launch.py (shared), real.launch.py (Pi 4: camera_ros + esp32_bridge)
│       └── amr_sim/            # [ament_python · Laptop Only — COLCON_IGNORE on Pi 4]
│           ├── urdf/           #   amr_gz.urdf.xacro (includes amr_robot URDF + Gazebo plugins)
│           ├── worlds/         #   Gazebo Harmonic Task 1 & Task 2 worlds
│           ├── config/         #   gz_bridge.yaml
│           └── launch/         #   sim.launch.py (Gazebo + ros_gz_bridge + core)
├── esp32_firmware/             # Low-level ESP32 firmware: PCNT encoders, IMU, VL53L1X (non-blocking I2C), motor PID, 230400-baud Serial
├── matlab_simulink/            # Optional MATLAB/Simulink bonus (Section 5.7): plant, EKF, Task 1 & Task 2 models
├── hardware/                   # Caster swap (H1), OV5647 & VL53L1X mounts (H2–H3), isolated 5V/3A power & E-Stop (H4)
├── docs/                       # 11-section technical report drafts, 10 m track logs, 5–10 min video assets
├── .gitignore
└── README.md
```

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
ESP32 -> RPi 4 (50 Hz): TEL,<t_ms>,<vL>,<vR>,<ticksL>,<ticksR>,<yaw>,<gz>,<ax>,<tof_mm>*<chk>
Safety Watchdog:        If no valid CMD packet received for > 300 ms -> PWM = 0 (hard brake)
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

## How to Build & Run *(To Be Populated)*
- **Simulation (Laptop):** *(Weeks 11–12)*
- **Hardware (RPi 4 + ESP32):** *(Weeks 11–13)*
- **MATLAB/Simulink Bonus:** *(Weeks 11–12)*
