# Hardware Architecture & Sensor Calibration Guide (4WD Skid-Steer AMR)

## 1. Adopted Mechanical & Electrical Platform (`Assem2.SLDASM`)
- **Drivetrain:** 4WD skid-steer with **4× GA25-370 (12V, 250 RPM, 1:34, 1500 PPR)** DC gearmotors driven by Hiwonder 4-Ch SA8870C (`0x34`), fitted with **4× 30 mm brass hex couplers** and **85 mm rubber studded wheels** (`84 mm` loaded effective OD).
- **Envelope & Compliance:** `38.5 cm (L) × 29.5 cm (W) × 24.15 cm (H)` (`29.5 cm ≤ 30.0 cm` limit), wheelbase `18.0 cm`, wheel separation `25.7 cm`, ground clearance `2.15 cm`, estimated mass `3.553 kg`.
- **Sensors & Mounts:**
  - **OV5647 5MP 130° CSI Camera** in adjustable indexed tilt bracket (`30°` downward default, `z = 20.38 cm`).
  - **VL53L0X 1D ToF LiDAR (`0x29`)** in front `TOF_HOLDER-2` (`x = 18.2 cm, z = 17.5 cm`, facing `+X`).
  - **MPU6050 6-DOF IMU (`0x68`)** mounted flat on middle acrylic shelf centerline (`z = 11.5 cm`).
- **Power & Safety:** Isolated 5V/3A buck rail for Raspberry Pi 4, 12V battery for motors, 300 ms ESP32 serial watchdog, and physical E-Stop switch.

---

## 2. Four-Sensor Hardware Calibration Status & Commands

| Sensor | Config File | Tool / Runtime Node | Current Status |
|---|---|---|---|
| **Camera (OV5647)** | `amr_robot/config/camera_calib.yaml` | `camera_ros` + `lane_node` | **CALIBRATED** (122 frames, `plumb_bob`) |
| **IMU (MPU6050)** | `amr_robot/config/imu_calib.yaml` | `imu_gyro_calib` + `esp32_bridge_node` | **CALIBRATED** (gyro bias + `gyro_z_scale = 1.02172`) |
| **ToF (VL53L0X)** | `amr_robot/config/tof_calib.yaml` | `tof_calib_node` (`--mode apply`) | **CALIBRATED & VALIDATED** (`offset_only = -26.6 mm`, 47.9% RMSE reduction) |
| **4WD Encoders** | `amr_robot/config/encoder_calib.yaml` | `encoder_filter_node` (`--mode filter` / `calibrate-*`) | **PENDING PHYSICAL FLOOR TEST** |

### Running Encoder Calibration on the Physical Robot
Start the bridge alone with wheels on the floor (`apply_imu_calib:=true`):
```bash
# Terminal 1
ros2 run amr_robot esp32_bridge_node --ros-args -p odom_topic:=/wheel/odom_unfiltered

# Terminal 2 — Step A: Straight-line effective wheel radius calibration (push/drive 2.0 m)
ros2 run amr_robot encoder_filter_node --mode calibrate-straight --distance-m 2.0 \
  --yaml ~/MCT443s-AMR-Project/ros2_ws/src/amr_robot/config/encoder_calib.yaml

# Terminal 2 — Step B: 4WD skid-steer effective track width calibration (rotate 360 deg in place)
ros2 run amr_robot encoder_filter_node --mode calibrate-rotate --target-deg 360.0 \
  --yaml ~/MCT443s-AMR-Project/ros2_ws/src/amr_robot/config/encoder_calib.yaml
```
In `real.launch.py`, `encoder_filter_node` runs automatically by default (`enable_encoder_filter:=true`), filtering `/wheel/odom_unfiltered -> /wheel/odom_raw` with I2C glitch/spike rejection, 3-sample median + light EMA (`α = 0.65`), stationary deadband, and turn-slip-aware covariance before `ekf_filter_node`.

> **Real-Hardware Speed Note:** GA25-370 (12V, 250 RPM, 1:34) motors have a no-load top speed of `1.10 m/s` (`0.95 m/s` loaded cruise, `1.05 m/s` cap in `fast_mode.yaml`). Always validate physical track runs in `mode:=safe` (`0.35 m/s`) first before switching to `mode:=fast`.
