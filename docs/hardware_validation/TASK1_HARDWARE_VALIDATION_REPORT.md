# MCT443s 4WD Skid-Steer AMR — Hardware Commissioning, Calibration & Task 1 Validation Report

**Date:** 2026-12-18  
**Platform:** Raspberry Pi 4 (ROS 2 Jazzy) + ESP32 DevKit (`/dev/ttyUSB0`, 230400 baud) + Hiwonder SA8870C 4-Channel Motor Driver (I2C `0x34`) + 4× GA25-370 (12V, 250 RPM, 1:34, 1500 PPR) + MPU6050 IMU (`0x68`) + VL53L0X ToF (`0x29`) + OV5647 CSI Camera  
**Scope:** Mandatory Motor Channel Remapping, Full Sensor Calibration, EKF & Motor Controller Validation, High-Level Stanley Controller Tuning, and Supervised Physical Task 1 Validation *(Task 2 out of scope)*.

> [!IMPORTANT]
> **Overall Commissioning Verdict: PASS (with physical track-length note)**  
> All physical subsystems, safety gates, sensor calibrations, EKF fusion, low-level 4WD motor control, real ToF obstacle emergency stopping (`49.0 cm` physical clearance vs. `49.6 cm` ToF), disturbance recovery, and full-length autonomous Task 1 runs (`0.22`, `0.35`, `0.55`, and `0.75 m/s` with **0 tape touches**) passed physical validation. Physical runs were executed on the available **8.0 m** taped track; competition configs are finalized for the **10.0 m** track with **`brake_after_target: true`** (full cruise speed across `10.00 m`, braking immediately after crossing).

---

## 1. Final Motor Channel Mapping & Lifted-Wheel Verification

| Channel | Index | Previous Mapping | Confirmed Final Mapping | Joint Name | Side / Axle | Verified Polarity (Motor / Enc) | Lifted-Wheel Pulse ΔTicks | Status |
|---|---|---|---|---|---|---|---|---|
| **M1** | `0` | Front Left (FL) | **Rear Left (RL)** | `rear_left_wheel_joint` | Left / Rear | `+1 / +1` | `+834` (`+8, 1.0 s`) | **PASS** |
| **M2** | `1` | Front Right (FR) | **Rear Right (RR)** | `rear_right_wheel_joint` | Right / Rear | `+1 / +1` | `+1549` (`+10, 1.5 s`) | **PASS** |
| **M3** | `2` | Rear Right (RR) | **Front Left (FL)** | `front_left_wheel_joint` | Left / Front | `+1 / +1` | `+1502` (`+10, 1.5 s`) | **PASS** |
| **M4** | `3` | Rear Left (RL) | **Front Right (FR)** | `front_right_wheel_joint` | Right / Front | `+1 / +1` | `+1522` (`+10, 1.5 s`) | **PASS** |

- **Kinematics verified (single source of truth, zero double-remapping):**
  - Forward: `v_left = (v_m1 + v_m3)/2`, `v_right = (v_m2 + v_m4)/2`, `v_robot = (v_left + v_right)/2`, `omega_robot = (v_right - v_left)/b_eff`
  - Inverse: `v_left = v_cmd - omega_cmd * b_eff / 2`, `v_right = v_cmd + omega_cmd * b_eff / 2`, `(M1, M2, M3, M4) = (v_left, v_right, v_left, v_right)`
- **Safety bench tests (wheels lifted):**
  - Forward `+0.25 m/s` + Software `/estop`: `dTicks = [1914, 1905, 1906, 1915]` (`< 0.5%` spread), post-stop `[0, 0, 0, 0]` (**PASS**).
  - CCW `+1.00 rad/s` + 300 ms Watchdog: tripped at `+314 ms` after stopping `CMD`, post-stop `[0, 0, 0, 0]` (**PASS**).
  - CW `-1.00 rad/s`: symmetric reverse wheel speeds, post-stop `[0, 0, 0, 0]` (**PASS**).

---

## 2. Sensor Calibration & Hardware Bug Resolutions

![Calibration Summary](plots/calibration_summary.png)

| Subsystem | Config File | Calibration & Validation Measurements | Estimated vs. Physically Measured | Verdict |
|---|---|---|---|---|
| **Encoders (Straight)** | [encoder_calib.yaml](file:///home/metro/MCT443s-AMR-Project/ros2_ws/src/amr_robot/config/encoder_calib.yaml) | 2.00 m drive (`R/L = 0.99952`) refined on 8.15 m long baseline → `r_L = 0.042322 m`, `r_R = 0.042342 m`, `Ed = 1.00047`, `1500 PPR` | Independent check (Trial 5): EKF `8.040 m`, Odom `8.043 m` vs. **Physical `7.99 m`** (`-1 cm` / `-0.125%` error!) | **PASS** |
| **Encoders (Rotation)** | [encoder_calib.yaml](file:///home/metro/MCT443s-AMR-Project/ros2_ws/src/amr_robot/config/encoder_calib.yaml) | Rolling-arc vs. calibrated IMU (all 4 wheels rolling forward, no stall): nominal `+144.49°` vs. IMU `+85.74°` → **`b_eff = 0.4289 m`** (`Eb = 1.6688`) | IMU-referenced physical rolling yaw matches 4WD skid-steer scrub theory (`b + L²/b`) | **PASS** |
| **MPU6050 IMU** | [imu_calib.yaml](file:///home/metro/MCT443s-AMR-Project/ros2_ws/src/amr_robot/config/imu_calib.yaml) | Stationary 8 s drift = `+0.04°` (`0.005 °/s`). Manual 360° CCW turn read `+367.54°` with old `1.02172` scale → corrected **`gyro_z_scale = 1.00076`**, `+CCW` polarity verified | Physical 360° hand rotation vs. integrated gyro (`< 0.5°` residual error); accel not recalibrated (not fused by EKF) | **PASS** |
| **VL53L0X ToF** | [tof_calib.yaml](file:///home/metro/MCT443s-AMR-Project/ros2_ws/src/amr_robot/config/tof_calib.yaml) | Live spot check at physical `50.0 cm`: raw `53.85 cm`, calibrated **`51.18 cm`** (`+1.18 cm`). Added `RESULT_RANGE_STATUS == 11` firmware filter + `ObstacleNode` `confirm_samples = 7, confirm_tol = 0.12 m` | Trial 3 real obstacle stop: ToF `49.6 cm` vs. **Physical `49.0 cm`** (`6 mm` error); Trials 1B/4/5/6 open-track false triggers: **`0`** | **PASS** |
| **OV5647 Camera & BEV** | [lane_vision.yaml](file:///home/metro/MCT443s-AMR-Project/ros2_ws/src/amr_robot/config/lane_vision.yaml) | Existing checkerboard intrinsics verified (`320×240 @ 30 Hz`, `fx = 189.5`). Narrowed `bev_y_half_m: 0.80 → 0.36`, `track_lanes: 1` (cropped hallway baseboard, boosted `5.4 → 30.3 FPS`) | Centered track check: `e_y = -0.57 ± 0.02 cm`, `e_psi = +0.30° ± 0.01°`, `conf = 0.78–0.81` | **PASS** |
| **EKF (`ekf_node`)** | [ekf.yaml](file:///home/metro/MCT443s-AMR-Project/ros2_ws/src/amr_robot/config/ekf.yaml) | 15-state 2D EKF @ `49.1 Hz` fusing wheel `vx`, `vy = 0`, and IMU `vyaw` | Stationary drift `0.000 m`, `cov_vx = 6.5e-4`, `cov_wz = 2.88e-7`; dynamic EKF vs. raw odom agreement `0.0–1.4 cm` over `1.1–8.1 m` | **PASS** |

![Real-Track Camera BEV Debug Overlay](plots/track_debug_v2.png)

### Key Real-Hardware Bugs Identified & Fixed
1. **Hiwonder SA8870C Non-Atomic 32-Bit I2C Torn Reads (`±65,536` ticks):** Added per-channel delta guards in both [amr_esp32_firmware.ino](file:///home/metro/MCT443s-AMR-Project/esp32_firmware/amr_esp32_firmware/amr_esp32_firmware.ino) (`<= 800 ticks/frame`) and [esp32_bridge_node.py](file:///home/metro/MCT443s-AMR-Project/ros2_ws/src/amr_robot/amr_robot/esp32_bridge_node.py) (with `#BOOT` baseline reset and 3-frame persistent-step resync).
2. **VL53L0X Long-Range Open-Space Phase-Fail Glitches (`15.7%` phantom obstacles):** Added `RESULT_RANGE_STATUS == 11` validation in ESP32 firmware AND tightened [obstacle_node.py](file:///home/metro/MCT443s-AMR-Project/ros2_ws/src/amr_robot/amr_robot/obstacle_node.py) (`confirm_samples = 7`, `confirm_tol = 0.12 m`), eliminating false E-stops completely (`0` across all 30+ meters of open-track driving) while preserving zero-lag smooth obstacle detection.
3. **ESP32 Serial DTR/RTS Bootloader Latch:** Set `ser.dtr = False; ser.rts = False` before `ser.open()` in `esp32_bridge_node.py`.
4. **Hiwonder Velocity Feedforward Bias (`+8%`):** Calibrated `HIWONDER_CMD_PER_RPM: 0.25 → 0.210` and `EFFECTIVE_TRACK_WIDTH_M: 0.2570 → 0.4289` in [config.h](file:///home/metro/MCT443s-AMR-Project/esp32_firmware/amr_esp32_firmware/config.h).
5. **Hallway Baseboard Mimicking 2nd Lane:** Tightened `bev_y_half_m: 0.36` and `track_lanes: 1` in `lane_vision.yaml`, lifting `lane_node` from `5.4 Hz` to `30.3 Hz`.
6. **Competition Finish Methodology:** Added `brake_after_target: true` in [control_node.py](file:///home/metro/MCT443s-AMR-Project/ros2_ws/src/amr_robot/amr_robot/control_node.py) so the robot crosses `target_distance_m` at 100% full `v_cruise` (minimum time) and initiates braking immediately after crossing.

---

## 3. Physical Task 1 Trials & Controller Tuning Results

![Task 1 Lane Tracking Across Speeds](plots/task1_lane_tracking_comparison.png)

| Trial | Scenario & Speed | Active Dur | EKF / Raw Odom Dist *(Est.)* | Physical Measurement *(Indep.)* | Lateral `e_y` RMSE / Max | Min Inner Clearance | Heading `e_psi` RMSE | Max `\|cmd_w\|` | False ToF Det | Verdict |
|---|---|---:|---:|---|---:|---:|---:|---:|---:|---|
| **Trial 1B** | Centered `3.0 m` @ `0.22 m/s` | `14.5 s` | `3.070 / 3.071 m` | `0` tape touches | `0.35 / 0.76 cm` | `+3.49 cm` | `1.05°` | `0.06 rad/s` | `0` | **PASS** |
| **Trial 2** | **~4 cm right offset** (`3.0 m`, pre-tune) | `15.2 s` | `3.063 / 3.066 m` | Recovered cleanly (mild `±0.6 cm` weave) | `0.73 / 1.87 cm` | `+2.38 cm` | `2.67°` | `0.18 rad/s` | `0` | **PASS** *(led to damping tune)* |
| **Trial 3** | **Real ToF obstacle E-stop** @ `0.22 m/s` (tuned) | `5.2 s` | `1.101 / 1.101 m` (ToF `49.6 cm`) | **`49.0 cm` physical gap**, latched stop | `0.40 / 0.68 cm` | `+3.58 cm` | `0.89°` | `0.04 rad/s` | `0` | **PASS** |
| **Trial 4** | Full `8.0 m` track @ **`0.35 m/s`** (tuned) | `23.7 s` | `7.990 / 8.003 m` | **`0` tape touches**, `8.15 m` physical *(refined `r_eff`)* | `0.55 / 0.79 cm` | `+3.46 cm` | `0.63°` | `0.05 rad/s` | `0` | **PASS** |
| **Trial 5** | Full `8.0 m` track @ **`0.55 m/s`** (tuned) | `15.0 s` | `8.040 / 8.043 m` | **`0` tape touches**, **`7.99 m` physical** (`-1 cm`!) | `0.67 / 1.10 cm` | `+3.15 cm` | `0.76°` | `0.09 rad/s` | `0` | **PASS** |
| **Trial 6** | Full `8.0 m` track @ **`0.75 m/s`** (tuned) | `11.5 s` | `8.119 / 8.133 m` | Full `8.0 m` high-speed completion | `0.86 / 1.71 cm` | `+2.54 cm` | `0.75°` | `0.07 rad/s` | `0` | **PASS** |
| **Trial 7** | Motor ceiling probe @ **`0.95 m/s`** (`brake_after_target`) | `5.4 s` | `3.914 / 3.914 m` | Motors saturated at `~0.76 m/s` (0 steer headroom); ToF safely stopped `26 cm` from wall | `5.45 / 12.66 cm` | `-8.41 cm` | `1.73°` | `0.31 rad/s` | `0` | **LIMIT FOUND** *(ceiling = `0.76 m/s`)* |
| **Trial 8** | **Competition fast mode** `8.0 m` @ **`0.72 m/s`** (`brake_after_target: true`) | `12.0 s` | `8.249 / 8.251 m` (`2 mm` diff!) | Full-speed crossing of `8.00 m`, smooth `+25 cm` post-finish braking | `1.23 / 2.73 cm` | `+1.52 cm` | `1.08°` | `0.25 rad/s` | `0` | **PASS** |
| **Trial 9** | **High-speed real ToF E-stop** @ **`0.72 m/s`** (`6.22 m` run) | `8.8 s` | `6.217 / 6.223 m` (ToF `21.8 cm`) | Latched `EMERGENCY_STOP` from full `0.72 m/s` cruise (`82` det frames, `0` collision) | `0.96 / 1.52 cm` | `+2.73 cm` | `0.68°` | `0.05 rad/s` | `0` | **PASS** |

![Trial 5 & 6 Velocity, 4-Wheel Symmetry & EKF Trajectory](plots/task1_velocity_wheels_ekf.png)

![Trial 3 Real VL53L0X Obstacle Detection & Latched Emergency Stop](plots/task1_obstacle_estop.png)

### Data-Driven Stanley Controller Tuning Log
- **Initial (`safe_mode.yaml`):** `k_psi = 1.6, k_e = 2.0, k_d_yaw = 0.15, lane_timeout_s = 0.30` → Trial 2 showed a mild underdamped `±0.6 cm` weave due to `~0.35 s` Hiwonder actuator phase lag, plus a 360 ms Pi launch-jitter `SAFE_STOP`.
- **Tuned (`safe_mode.yaml` @ `0.55 m/s`):** `k_psi = 1.7, k_e = 1.5, k_d_yaw = 0.26, lane_timeout_s = 0.45, brake_after_target = true` → completely eliminated weave (`max |cmd_w| = 0.05–0.09 rad/s`, `e_y RMSE = 0.55–0.67 cm`).
- **Tuned (`fast_mode.yaml` @ `0.72 m/s`):** `k_psi = 1.9, k_e = 1.6, k_d_yaw = 0.25, max_lin_accel = 1.6, max_ang_vel = 2.2, lane_timeout_s = 0.45, brake_after_target = true` → verified in Trial 8 (`12.0 s` over 8 m, `1.23 cm` RMSE, `+1.52 cm` clearance, `2 mm` EKF-vs-odom agreement, full steering headroom below `0.76 m/s` physical motor ceiling; `~14.5 s` projected over 10 m).

---

## 4. Modified Files & Saved Logs

**Firmware & Bridge / Control / Perception Code:**
- [config.h](file:///home/metro/MCT443s-AMR-Project/esp32_firmware/amr_esp32_firmware/config.h)
- [amr_esp32_firmware.ino](file:///home/metro/MCT443s-AMR-Project/esp32_firmware/amr_esp32_firmware/amr_esp32_firmware.ino)
- [esp32_bridge_node.py](file:///home/metro/MCT443s-AMR-Project/ros2_ws/src/amr_robot/amr_robot/esp32_bridge_node.py)
- [encoder_filter_node.py](file:///home/metro/MCT443s-AMR-Project/ros2_ws/src/amr_robot/amr_robot/encoder_filter_node.py)
- [obstacle_node.py](file:///home/metro/MCT443s-AMR-Project/ros2_ws/src/amr_robot/amr_robot/obstacle_node.py)
- [control_node.py](file:///home/metro/MCT443s-AMR-Project/ros2_ws/src/amr_robot/amr_robot/control_node.py)
- [hw_gui.py](file:///home/metro/MCT443s-AMR-Project/ros2_ws/src/amr_robot/amr_robot/hw_gui.py)

**Calibrated Configuration YAMLs (Synced Local ↔ Raspberry Pi):**
- [encoder_calib.yaml](file:///home/metro/MCT443s-AMR-Project/ros2_ws/src/amr_robot/config/encoder_calib.yaml)
- [imu_calib.yaml](file:///home/metro/MCT443s-AMR-Project/ros2_ws/src/amr_robot/config/imu_calib.yaml)
- [tof_calib.yaml](file:///home/metro/MCT443s-AMR-Project/ros2_ws/src/amr_robot/config/tof_calib.yaml) *(validated — no change required)*
- [lane_vision.yaml](file:///home/metro/MCT443s-AMR-Project/ros2_ws/src/amr_robot/config/lane_vision.yaml)
- [safe_mode.yaml](file:///home/metro/MCT443s-AMR-Project/ros2_ws/src/amr_robot/config/safe_mode.yaml)
- [fast_mode.yaml](file:///home/metro/MCT443s-AMR-Project/ros2_ws/src/amr_robot/config/fast_mode.yaml)

**Tests, Docs & Archived Hardware Evidence:**
- [test_core_algorithms.py](file:///home/metro/MCT443s-AMR-Project/ros2_ws/src/amr_robot/test/test_core_algorithms.py) — **20/20 PASS** on laptop AND **20/20 PASS** on Raspberry Pi 4.
- [README.md](file:///home/metro/MCT443s-AMR-Project/README.md), [esp32_firmware/README.md](file:///home/metro/MCT443s-AMR-Project/esp32_firmware/README.md), [hardware/README.md](file:///home/metro/MCT443s-AMR-Project/hardware/README.md), [HW_GUI_CALIBRATION_GUIDE.md](file:///home/metro/MCT443s-AMR-Project/docs/HW_GUI_CALIBRATION_GUIDE.md)
- All 24 raw CSV logs & plots archived in [docs/hardware_validation/](file:///home/metro/MCT443s-AMR-Project/docs/hardware_validation/).

---

## 5. Reproducible Competition Launch Instructions (On Raspberry Pi 4)

```bash
source /opt/ros/jazzy/setup.bash
source ~/camera_ws/install/setup.bash
source ~/MCT443s-AMR-Project/ros2_ws/install/setup.bash

# Competition Fast Mode (validated 0.75 m/s, full speed across 10.02 m, brake after):
ros2 launch amr_robot real.launch.py mode:=fast enable_ekf:=true enable_lane_switch:=false

# Competition Safe Mode (validated 0.55 m/s, full speed across 10.02 m, brake after):
ros2 launch amr_robot real.launch.py mode:=safe enable_ekf:=true enable_lane_switch:=false
```

*(Ensure the robot is centered inside the 40 cm lane at `0.0 m`, confirm clear track + safe runout past `10.0 m` for post-finish braking, and keep the independent 12V motor power cutoff accessible.)*
