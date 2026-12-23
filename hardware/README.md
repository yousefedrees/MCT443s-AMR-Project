# Hardware Architecture & Sensor Calibration Guide (4WD Skid-Steer AMR)

## 1. Adopted Mechanical & Electrical Platform (`Assem2.SLDASM`)
- **Drivetrain:** 4WD skid-steer with **4× GA25-370 (12V, 250 RPM, 1:34, 1500 PPR)** DC gearmotors driven by Hiwonder 4-Ch SA8870C (`0x34`), fitted with **4× 30 mm brass hex couplers** and **85 mm rubber studded wheels** (`84 mm` loaded effective OD).
  - **Confirmed Final Motor Channel Mapping** *(front = camera-facing direction)*: `M1 = Rear Left (RL)`, `M2 = Rear Right (RR)`, `M3 = Front Left (FL)`, `M4 = Front Right (FR)` (`LEFT = M1 & M3`, `RIGHT = M2 & M4`, `FRONT = M3 & M4`, `REAR = M1 & M2`).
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
| **IMU (MPU6050)** | `amr_robot/config/imu_calib.yaml` | `imu_gyro_calib` + `esp32_bridge_node` | **CALIBRATED** (gyro bias + `gyro_z_scale = 1.00076`) |
| **ToF (VL53L0X)** | `amr_robot/config/tof_calib.yaml` | `tof_calib_node` (`--mode apply`) | **CALIBRATED & VALIDATED** (`offset_only = -26.6 mm`, 47.9% RMSE reduction) |
| **4WD Encoders** | `amr_robot/config/encoder_calib.yaml` | `encoder_filter_node` (`--mode filter` / `calibrate-*`) | **CALIBRATED** (`r_L = 0.042322 m`, `r_R = 0.042342 m`, `b_eff = 0.4289 m`, `Eb = 1.6688`) |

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

> **Real-Hardware Speed Note:** GA25-370 (12V, 250 RPM, 1:34) motors have a no-load top speed of `1.10 m/s` (`~0.76 m/s` measured loaded floor ceiling under `3.553 kg` chassis load). Always validate physical track runs in `mode:=safe` (`0.55 / 0.36 m/s`) first before switching to `mode:=fast` (`0.74 / 0.58 m/s` validated baseline, `0.80 / 0.65 m/s` competition default).

---

## 3. Remote Hardware Calibration & Control Studio GUI (Laptop ↔ Headless Pi 4)

Because the Raspberry Pi 4 runs headless on the robot, you can calibrate, tune lighting, teleop-test, and launch autonomous runs from your **laptop over Wi-Fi** using `hw_gui`:

```bash
# One-time setup (same Wi-Fi / hotspot on Laptop & Pi 4):
ssh-copy-id pi@raspberrypi.local          # Passwordless SSH + SCP for GUI buttons
export ROS_DOMAIN_ID=42                   # Put the same ID in ~/.bashrc on BOTH laptop and Pi 4

# Launch the Hardware Calibration & Control Studio on your Laptop:
cd ~/MCT443s-AMR-Project
./launch_hw_gui.sh
```

**What the 4 Tabs Cover:**
1. **Bench Test + Teleop:** Start `esp32_bridge_node` (+ `encoder_filter_node`) on the Pi over SSH, verify live Hz & polarity of all sensors, and test wheels-lifted hold-to-move teleop (gated `/cmd_vel` publisher automatically destroyed before autonomous runs so `control_node` never sees a competing publisher).
2. **4-Sensor Calibration:** Guided IMU stationary bias & 360° Z-scale (`imu_calib.yaml`), 4WD straight wheel radius `r_eff` & 360° skid track-width `b_eff` (`encoder_calib.yaml`), VL53L0X ToF spot-check + multi-point calibration launchers (`tof_calib.yaml`), and one-click `scp` YAML push/pull to the Pi 4.
3. **Hall Lighting + BEV:** Streams Wi-Fi-friendly `/perception/debug_image/compressed` from the Pi 4, hot-tunes `max_tape_gray`, `adaptive_c`, `max_tape_chroma`, `camera_tilt_deg`, and BEV bounds on `/lane_node` live without restarting, and saves + syncs `lane_vision.yaml`.
4. **Real Track Run:** Launches `real.launch.py` remotely via SSH with auto-updated Task 1 / Task 2 ToF thresholds, live color-coded 9-state FSM banner, track progress bar, persistent **Spacebar E-STOP** (`/estop = true`), and a 3-run hardware competition scorecard.

> **Full Step-by-Step Walkthrough:** Follow [docs/HW_GUI_CALIBRATION_GUIDE.md](../docs/HW_GUI_CALIBRATION_GUIDE.md) to calibrate every sensor (IMU, 4WD Encoders, VL53L0X ToF, OV5647 Hall Lighting/BEV) and sync all YAMLs to the Raspberry Pi 4 from start to finish.
