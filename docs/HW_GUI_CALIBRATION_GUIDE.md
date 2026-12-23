# MCT443s AMR — Step-by-Step Hardware Calibration Guide (`hw_gui`)

> **Setup:** Local Laptop (running `./launch_hw_gui.sh`) ↔ Headless Raspberry Pi 4 (over Wi-Fi + SSH) ↔ ESP32 (USB Serial @ 230400 baud)  
> **Platform:** 4WD Skid-Steer AMR (`4× GA25-370 12V 250 RPM`, `29.5 cm` wide, `3.553 kg`)

---

## Calibration Overview & Recommended Order

Follow these phases **in exact order**. Each phase builds on the previous one (for example, IMU yaw is used as a cross-check during 4WD encoder rotation calibration, and all sensor YAMLs are synced to the Raspberry Pi 4 before running EKF & autonomy).

| Phase | Subsystem | Config File Updated | Current Repo Status | Est. Time |
|---|---|---|---|---:|
| **Phase 0** | Laptop ↔ Headless Pi 4 Wi-Fi / SSH / DDS | `~/.bashrc` | One-time setup | 5 min |
| **Phase 1** | Wheels-Lifted Bench Safety, Polarity & E-STOP | *(Verification only)* | **Do before every first power-on** | 3 min |
| **Phase 2** | MPU6050 6-DOF IMU (Gyro Bias + 360° Z-Scale) | `config/imu_calib.yaml` | **Calibrated** (`gyro_z_scale = 1.00076`; re-verify if remounted) | 3 min |
| **Phase 3** | 4WD Wheel Encoders (`r_eff` + Skid-Steer `b_eff`) | `config/encoder_calib.yaml` | **Calibrated** (`r_L/r_R = 0.04232/0.04234 m`, `b_eff = 0.4289 m`) | 5 min |
| **Phase 4** | VL53L0X 1D ToF LiDAR (Spot-Check / 9-Point Calib) | `config/tof_calib.yaml` | **Calibrated** (`-26.6 mm`, `-47.9%` RMSE) | 2–10 min |
| **Phase 5** | OV5647 Camera Hall Lighting & BEV Ground-Plane | `config/lane_vision.yaml` | **Calibrated** *(re-check 30 s under competition hall lighting)* | 3 min |
| **Phase 6** | Final Sync & Safe-Mode Track Verification | All YAMLs on Pi 4 | Ready after Phases 1–5 | 5 min |

> **What You Need Physically:**
> - A flat box/stand to lift all 4 wheels off the desk (Phase 1)
> - Measuring tape (`≥ 2.5 m`) + masking tape for floor start/end marks (Phases 2–4)
> - Flat matte cardboard target (`≥ 30 × 30 cm`, like the competition obstacle box) for ToF check (Phase 4)
> - A short section of the real black-tape track under competition hall lighting (Phase 5)

---

## Phase 0: One-Time Laptop ↔ Headless Raspberry Pi 4 Setup

Because the Raspberry Pi 4 has no monitor, your laptop acts as the control station over Wi-Fi (or a phone hotspot).

### 0.1 Put Both Devices on the Same Network & `ROS_DOMAIN_ID`
Run on **both** your **Laptop** and via SSH on the **Raspberry Pi 4**:
```bash
echo "export ROS_DOMAIN_ID=42" >> ~/.bashrc
source ~/.bashrc
```
*(Avoid `ROS_LOCALHOST_ONLY=1` — make sure it is NOT set in `~/.bashrc`, otherwise ROS 2 topics will not cross Wi-Fi.)*

### 0.2 Enable Passwordless SSH & SCP (Required for GUI Buttons)
Run **once** on your **Laptop** (replace `pi@raspberrypi.local` with your Pi's `user@ip`, e.g., `ubuntu@192.168.1.50`):
```bash
ssh-keygen -t ed25519 -N "" -f ~/.ssh/id_ed25519   # Skip if you already have an SSH key
ssh-copy-id pi@raspberrypi.local
```

### 0.3 Build `amr_robot` on the Raspberry Pi 4 (Skip Gazebo)
SSH into the Pi once and build with `--symlink-install` (so synced YAML configs take effect immediately without rebuilding):
```bash
ssh pi@raspberrypi.local
touch ~/MCT443s-AMR-Project/ros2_ws/src/amr_sim/COLCON_IGNORE
cd ~/MCT443s-AMR-Project/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
exit
```

### 0.4 Launch the Hardware Studio GUI on Your Laptop
```bash
cd ~/MCT443s-AMR-Project
./launch_hw_gui.sh
```
In the **top bar** of `hw_gui`:
1. Set **Target** to `Remote Pi 4 (SSH)` *(or `Local USB` if the ESP32 is plugged directly into your laptop)*.
2. Confirm your Pi address in **Pi SSH** (default `amr@172.20.10.3`) and workspace path in **Pi WS** (`~/MCT443s-AMR-Project/ros2_ws`).
   - *Note (Phone Hotspots):* `hw_gui` automatically forwards your laptop's active `ROS_DOMAIN_ID`, `ROS_AUTOMATIC_DISCOVERY_RANGE`, and `ROS_STATIC_PEERS` (including your laptop's own IP) into every SSH command on the Pi, so ROS 2 DDS discovery works seamlessly even on iPhone hotspots that block UDP multicast.
3. Click **`Test SSH`**.
   - **Pass:** Console prints `[SSH] Connected OK: <hostname> / aarch64`.

---

## Phase 1: Wheels-Lifted Bench Safety & Polarity Check (`Tab 1`)

> **SAFETY FIRST:** Place the robot on a stand so **all 4 wheels spin freely in the air** before turning on 12V motor power. Keep your hand near the physical E-STOP switch and your thumb ready on the laptop **`SPACE` bar** (instant software E-STOP).

1. Open **Tab 1 — `1. Bench Test + Teleop`**.
2. Confirm **Serial Port** is `/dev/ttyUSB0` *(the bridge auto-falls back to `/dev/ttyUSB1` and `/dev/ttyACM0` if needed)*.
3. Keep all 3 checkboxes checked for this initial check:
   - `[x] Apply imu_calib.yaml`
   - `[x] Run encoder_filter_node alongside bridge`
   - `[x] Run tof_calib_node (--mode apply) alongside bridge`
4. Click **`▶ Start ESP32 Bridge`** *(this automatically clears E-STOP)*.
5. Check the **Live Sensor Health Strip** at the top of the window:
   - **Pass:** `● Encoders/Odom: ~50 Hz`, `● IMU: ~50 Hz`, and `● ToF: ~30–50 Hz` all turn **green** *(note: `EKF`, `Camera/Lane`, and `Obstacle` remain `--` in Bench Bridge mode and turn green in Tab 4 when running `real.launch.py`)*.
6. **Verify Stationary Sensor Readouts** (right-hand panel of Tab 1):
   - `Wheel Filtered vx`: `0.000 m/s`, `Wheel Filtered ωz`: `0.000 rad/s`
   - `IMU Gyro gz (+CCW)`: near `0.0000 rad/s` (within `±0.02 rad/s`)
   - `IMU Accel (ax, ay, az)`: `az ≈ +9.81 m/s²` (`ax, ay ≈ 0`)
   - `ToF Raw` & `ToF Calibrated`: reads `Clear (> 1.2 m)` in open air; hold your hand ~30 cm in front of the VL53L0X lens and verify both drop smoothly to ~`0.30–0.34 m` (raw) and ~`0.28–0.31 m` (calibrated).
7. **Verify IMU Yaw Sign:** Gently twist the robot counter-clockwise (CCW, looking from above).
   - **Pass:** `IMU Gyro gz (+CCW)` goes **positive (`+`)**. If negative, flip the gyro Z sign in ESP32 firmware before proceeding.
8. **Verify Individual Motor Mapping & Encoder Polarity (Wheels Still Lifted!):**
   - Confirmed final hardware mapping *(front = camera-facing direction)*: **`M1 = Rear Left (RL)`**, **`M2 = Rear Right (RR)`**, **`M3 = Front Left (FL)`**, **`M4 = Front Right (FR)`** (`LEFT = M1 & M3`, `RIGHT = M2 & M4`).
   - Check **`[x] ARM Bench Teleop`** (yellow warning checkbox) and wait ~1 s until the status line below the pad turns green: **`Teleop: ARMED [1 sub (CONNECTED)]`**.
   - First use the **Individual Motor Bench Diagnostics** panel (`+Fwd` / `-Rev` 600 ms low-speed pulses) on each of `M1 (RL)`, `M2 (RR)`, `M3 (FL)`, `M4 (FR)` and verify:
     1. Only the expected physical wheel spins, and `+Fwd` spins it **forward** (`+X`).
     2. Only the corresponding joint card (`M1 RL`, `M2 RR`, `M3 FL`, `M4 FR`) updates with **positive** velocity and revolution count for `+Fwd`.
   - Next, leave `Linear v: 0.20 m/s` and `Angular ω: 0.80 rad/s` *(optionally check `Latch mode` to click-to-drive instead of holding the button)* and test combined commands:

   | Button Held | Physical Wheels Must Do | Expected Telemetry |
   |---|---|---|
   | **`▲ FORWARD`** | All 4 wheels spin forward (`+X`) | `Wheel Filtered vx > 0` (~`+0.20 m/s`), `ωz ≈ 0` |
   | **`▼ REVERSE`** | All 4 wheels spin backward (`-X`) | `Wheel Filtered vx < 0` (~`-0.20 m/s`), `ωz ≈ 0` |
   | **`↺ LEFT (CCW)`** | Right wheels forward, Left wheels backward | `Wheel Filtered ωz > 0` (~`+0.80 rad/s`), `vx ≈ 0` |
   | **`↻ RIGHT (CW)`** | Left wheels forward, Right wheels backward | `Wheel Filtered ωz < 0` (~`-0.80 rad/s`), `vx ≈ 0` |

9. **Verify E-STOP:** Hold `▲ FORWARD`, tap **`SPACE`** on your keyboard → all 4 wheels must hard-brake immediately and the top-right status must turn red (`🛑 E-STOP: ACTIVE (BRAKED)`). Click **`Release E-Stop`**.
10. **Uncheck `[ ] ARM Bench Teleop`** immediately when done.

---

## Phase 2: MPU6050 IMU Calibration (`Tab 2` → `imu_calib.yaml`)

> **Note:** `imu_calib.yaml` is already calibrated (`gyro_bias` + `gyro_z_scale = 1.00076`). Re-run this phase if you changed the IMU board, remounted it on the chassis, or want fresh temperature-matched bias values.

### 2.1 Start Bridge in RAW IMU Mode
1. In **Tab 1**, click **`■ Stop Remote/Local Nodes`** if the bridge is running.
2. **UNCHECK `[ ] Apply imu_calib.yaml`** *(critical so you capture raw uncalibrated gyro data, not double-calibrated data!)*.
3. Click **`▶ Start ESP32 Bridge`** and verify `● IMU: ~50 Hz` is green.

### 2.2 Step A — Stationary Gyro Bias & Covariance Capture
1. Place the robot flat and **completely motionless** on the floor (do not touch the table/floor).
2. Switch to **Tab 2 — `2. 4-Sensor Calibration`**, Panel **1. MPU6050 IMU Calibration**.
3. Set `Samples:` to **`500`** (10 seconds at 50 Hz).
4. Click **`▶ Capture Stationary Bias`**.
5. Wait for the progress bar to hit **`100%`**.
   - **Pass:** Status updates with `Saved gyro_bias=[...] | std_z=... rad/s -> imu_calib.yaml`, and `std_z` is small (`< 0.005 rad/s`).

### 2.3 Step B — 360° Yaw Scale Factor (`gyro_z_scale`)
1. Place a piece of masking tape on the floor aligned with the front edge/centerline of the robot so you know the exact `0°` heading.
2. Leave the target angle at **`360.00 °`** (CCW).
3. Click **`▶ Start 360° Z-Scale`**.
4. Smoothly rotate the robot **one full 360° turn counter-clockwise (CCW)** on the floor and align it back to the exact tape mark.
5. Click **`■ Stop + Save Z-Scale`**.
   - **Pass:** Status prints `Measured +35X.X° vs +360.0° -> Saved gyro_z_scale=...` with `gyro_z_scale` typically between **`0.95` and `1.05`**.
   - *(If the measured angle is negative, you rotated CW — set target to `-360°` or repeat CCW.)*

### 2.4 Sync & Verify IMU Calibration
1. Click **`Sync YAMLs → Pi`** in the top bar (or Panel 4 in Tab 2).
2. In **Tab 1**, click **`■ Stop Remote/Local Nodes`**, **RE-CHECK `[x] Apply imu_calib.yaml`**, and click **`▶ Start ESP32 Bridge`**.
3. Confirm in Tab 1 that stationary `IMU Gyro gz (+CCW)` is now centered at **`0.0000 ± 0.002 rad/s`**.

---

## Phase 3: 4WD Wheel Encoders & Skid-Steer Calibration (`Tab 2` → `encoder_calib.yaml`)

> **Why This Phase Is Essential:** `encoder_calib.yaml` is already calibrated on the physical robot (`CALIBRATED_PHYSICAL_HARDWARE`: `r_L = 0.042322 m`, `r_R = 0.042342 m`, `b_eff = 0.4289 m`, `Eb = 1.6688`). Re-run this phase only if you change tires, floor surface, or couplers. On a 4WD skid-steer robot, tire compression changes the effective wheel radius `r_eff` (nominal `0.0420 m`), and lateral tire scrubbing during turns makes the effective skid-steer track width `b_eff` significantly larger than the geometric wheel separation (`0.2570 m` nominal).

### 3.1 Start Bridge in RAW Encoder + Calibrated IMU Mode
1. In **Tab 1**, click **`■ Stop Remote/Local Nodes`**.
2. Set checkboxes as follows:
   - **`[x] Apply imu_calib.yaml`** *(CHECKED — so calibrated IMU yaw gives an independent reference during rotation!)*
   - **`[ ] Run encoder_filter_node alongside bridge`** *(UNCHECKED — critical so `/wheel/odom_raw` outputs raw nominal unscaled odometry directly from `esp32_bridge_node`, avoiding double-scaling!)*
3. Click **`▶ Start ESP32 Bridge`** and confirm `● Encoders/Odom: ~50 Hz` and `● IMU: ~50 Hz` are green.

### 3.2 Step A — Straight-Line Effective Wheel Radius (`r_eff`)
1. On a flat floor (ideally the same floor material as the competition track), mark a **`Start`** line and a **`Finish`** line exactly **`2.00 m`** apart using a measuring tape.
2. Align the robot's front bumper squarely on the `Start` line.
3. Switch to **Tab 2**, Panel **2. 4WD Wheel Encoders Calibration**.
4. Confirm distance is **`2.00 m`** and click **`▶ Start Straight`**.
5. Move the robot smoothly in a straight line to the exact `2.00 m` mark:
   - You can either **drive it gently** using Tab 1's armed teleop (`v = 0.20 m/s`, `▲ FORWARD`), **or** push it straight by hand with motors unpowered/freewheeling (driving under 12V load is even better because it matches loaded tire radius).
6. Stop squarely on the `2.00 m` mark and click **`■ Stop + Save r_eff`**.
   - **Pass:** Status prints `Measured X.XXXX m vs 2.000 m -> Saved effective_wheel_radius=0.04XXXX m` (expected range: **`0.039 – 0.045 m`**).

### 3.3 Step B — 360° In-Place Skid-Steer Effective Track Width (`b_eff`)
1. Mark the robot's exact heading on the floor with masking tape.
2. Confirm rotation target is **`360.00 °`** (CCW) and click **`▶ Start 360° Skid Turn`**.
3. **Drive** the robot **in place** using Tab 1's armed teleop **`↺ LEFT (CCW)`** (`ω = 0.60 rad/s`) for **one full 360° counter-clockwise turn** until it aligns back to the exact tape mark.
   - *(Important: **Drive** the robot under its own 4WD motors for Step B — do NOT spin it by hand, because real motorized skid-steer tire scrub is what defines `b_eff`!)*
4. Release the teleop button, disarm Teleop, and click **`■ Stop + Save b_eff`** in Tab 2.
   - **Pass:** Status prints `Odom=+XXX.X°, IMU=+360.X° -> Saved b_eff=0.XXXXX m (Eb=1.XXXX)`.
   - Notice how the GUI cross-checks `IMU` yaw (`≈ +360°`) alongside `Odom` yaw! Expected `Eb` for 4WD skid-steer is **`1.05 – 1.45`**.

### 3.4 Sync & Verify Filtered + Calibrated Odometry
1. Click **`Sync YAMLs → Pi`** in the top bar.
2. In **Tab 1**, click **`■ Stop Remote/Local Nodes`**, **RE-CHECK `[x] Run encoder_filter_node alongside bridge`**, and click **`▶ Start ESP32 Bridge`**.
3. *(Optional sanity check)* Drive straight `1.00 m` and check `Wheel Odom (x, y)` in Tab 1 — `x` should now read within **`±2 cm`** of `1.00 m`.

---

## Phase 4: VL53L0X ToF Verification & Multi-Point Calibration (`Tab 2` → `tof_calib.yaml`)

> **Current Status:** `tof_calib.yaml` is already physically calibrated & independently validated (`offset_only = -26.6 mm`, cutting RMSE by `47.9%` down to `18.0 mm`, referenced to the **front edge of the car**, 6 mm ahead of the VL53L0X lens).

### 4.1 Quick 10-Second Spot-Check (Recommended Before Competition)
1. Ensure the robot is running `tof_calib_node` (either start `real.launch.py` in Tab 4 with `enable_camera:=false` or check `ToF Raw` + `ToF Calibrated` in Tab 1).
2. Place a flat cardboard obstacle box **perpendicular** to the front bumper at exactly **`0.50 m`** from the **front edge of the car** (measured with a tape measure).
3. In **Tab 2**, Panel **3. VL53L0X ToF Verification**:
   - Set `True Target Dist:` to **`0.50 m`**.
   - Click **`Measure Live Error vs Ref`**.
   - **Pass:** `Error` is within **`±20 mm`** (typically `±10–15 mm`).

### 4.2 Full 9-Point Recalibration (Only If You Remount/Replace the ToF Sensor)
1. With `esp32_bridge_node` running (Tab 1, `● ToF` green):
2. Click **`Open Interactive Multi-Point Calib Terminal`** in Tab 2 Panel 3.
3. Follow the terminal prompts for the 9 distances (`0.05, 0.10, 0.20, 0.30, 0.40, 0.60, 0.80, 1.00, 1.20 m` measured from the front edge of the car), pressing `Enter` at each distance (100 samples each).
4. Next, click **`Open Independent Validation Terminal`** and follow the 7 validation distances (`0.15, 0.25, 0.50, 0.70, 0.85, 0.90, 1.10 m`). This automatically selects the best model (`offset_only` vs. `linear`) and saves `tof_calib.yaml`.
5. Click **`Sync YAMLs → Pi`** in the top bar.

> **VL53L0X FOV Reminder:** The VL53L0X has a fixed `~25°` cone. In Task 2, verify that placing an obstacle in the **adjacent** lane does not trigger false detections at `0.85 m` (adjust `obstacle_detect_dist_m` in Tab 4 between `0.75 – 0.85 m` if needed).

---

## Phase 5: OV5647 Camera Intrinsics & 30-Second Hall Lighting / BEV Tuning (`Tab 3` → `lane_vision.yaml`)

> **Intrinsics Status:** `camera_calib.yaml` is already calibrated (122 chessboard frames, `plumb_bob`). Only recalibrate intrinsics if you change the OV5647 lens focus ring or replace the camera module.  
> **Mounting Check:** Confirm your physical indexed camera bracket is set to **`30.0°` downward tilt** (matching `camera_tilt_deg: 30.0`, `camera_z_m: 0.2038 m`).

### 5.1 Place Robot on the Real Track & Stream BEV Over Wi-Fi
1. Stop any running bridge in Tab 1 (`■ Stop Remote/Local Nodes`).
2. Place the robot **dead-center** in the real black-tape lane (`e_y = 0`, aligned parallel to the tape `e_psi = 0`).
3. **Press `SPACE` (E-STOP)** so the robot will NOT move while you tune vision!
4. Go to **Tab 4**, select `Task 1` / `safe`, keep `[x] Enable OV5647 CSI Camera` checked, and click **`▶ LAUNCH REAL TRACK RUN`** *(or press `SPACE` right after launch so motors stay braked while `/lane_node` streams video)*.
5. Switch to **Tab 3 — `3. Hall Lighting + BEV`** and verify **`[x] Enable Live Video Stream`** is checked.
   - Within 2–3 seconds, you should see the live side-by-side **Raw Camera + Bird's-Eye View (BEV)** debug image streaming over `/perception/debug_image/compressed`.

### 5.2 Tune the Thresholds Until Both Black Tape Lines Lock Cleanly
Adjust parameters on the right side of Tab 3 and click **`⚡ Apply Live to /lane_node (No Restart)`** after each tweak:

| Symptom in Live BEV Image | Parameter to Adjust | Direction |
|---|---|---|
| Black tape looks washed out / gray under bright hall lights (missed tape) | `max_tape_gray` | **Increase** (`95 → 115–135`) |
| Tape breaks up under glare / overhead LED reflections | `adaptive_c` | **Decrease** (`18.0 → 12.0–15.0`) |
| Brown cardboard obstacle or floor tiles falsely detected as tape | `max_tape_chroma` / `max_tape_gray` | **Decrease** `max_tape_chroma` (`35 → 25`) or `max_tape_gray` (`95 → 80`) |
| Parallel black tape lines converge/diverge in BEV (not parallel!) | `camera_tilt_deg` | Adjust `±1–3°` until tape lines appear strictly parallel in BEV |
| Front bumper / chassis edge visible at bottom of BEV | `bev_x_min_m` | **Increase** slightly (`0.27 → 0.30–0.32 m`) |
| Far clutter / people's shoes at end of track distract lane fit | `bev_x_max_m` | **Decrease** slightly (`1.47 → 1.25–1.35 m`) |

### 5.3 Verify Lane Metrics & Save + Sync
1. With the robot centered in the lane, check the blue live readout in Tab 3:
   - **Pass:** `e_y` within **`±1.0 cm`**, `e_psi` within **`±1.5°`**, and `conf ≥ 80%`.
2. Shift the robot **+5 cm left** of center by hand → confirm `e_y` shifts **negative** (`≈ -5.0 cm`, meaning the lane center is to the right of the robot, so Stanley steers right).
3. Shift the robot **-5 cm right** of center → confirm `e_y` shifts **positive** (`≈ +5.0 cm`).
4. Click **`💾 Save to lane_vision.yaml + Sync to Pi`**.
5. **IMPORTANT FOR TIMED RACES:** Once lighting is locked in, **UNCHECK `[ ] Enable Live Video Stream`** in Tab 3 so the Pi stops JPEG-encoding debug frames over Wi-Fi (`0%` video bandwidth overhead).

---

## Phase 6: Final Pre-Run Sync & Real Track Execution (`Tab 4`)

Before your first autonomous run on the real 10 m track, run through this 30-second checklist:

1. **Sync All Configs One Final Time:** Click **`Sync YAMLs → Pi`** in the top bar and confirm `[Sync] All YAML configs synced to Raspberry Pi 4!` in the console.
2. **Confirm Teleop Is Disarmed:** In Tab 1, verify **`[ ] ARM Bench Teleop`** is **unchecked** *(Tab 4 also auto-disarms it before launching `real.launch.py`, ensuring `control_node` sees strictly 1 `/cmd_vel` publisher)*.
3. **First Autonomous Run — Always Start in Safe Mode:**
   - Open **Tab 4 — `4. Real Track Run`**.
   - Select **`Task 1 (Single Lane — E-Stop on Obs)`**, Speed Mode **`safe`** (`0.35 m/s`).
   - Keep all 4 checkboxes checked (`EKF`, `OV5647 CSI Camera`, `tof_calib_node`, `encoder_filter_node`).
   - Keep one finger hovering over **`SPACE`** (`E-STOP`).
   - Click **`▶ LAUNCH REAL TRACK RUN`**.
   - Watch the **FSM State Banner** (`LANE_FOLLOW` → `FINISH_COAST` → `FINISHED`) and **Track Progress** bar (`0.00 m → 10.00 m`).
4. **Progress to Task 2 & Fast Mode:**
   - Once Task 1 `safe` finishes cleanly with 0 tape touches, switch **Task** to **`Task 2 (Two-Lane Obstacle Switching)`** (notice `ToF Detect Dist` auto-sets to `0.85 m` and `ToF Clear Dist` to `1.00 m`).
   - Verify clean lane switches around both obstacles in `safe` mode first, then switch **Speed Mode** to **`fast`** (`0.95 m/s`) and record your 3 official runs in the **Real Track 3-Run Competition Scorecard**!

---

## Troubleshooting Quick Reference

| Issue | Likely Cause | Fix |
|---|---|---|
| `Test SSH` fails | Wrong IP/username or SSH key not copied | Run `ssh-copy-id user@pi-ip` once in terminal; check Pi is on same Wi-Fi |
| SSH works, but all Hz badges stay `--` | Different `ROS_DOMAIN_ID` or firewall/hotspot client isolation | Verify `echo $ROS_DOMAIN_ID` matches on both Laptop & Pi 4; disable AP isolation on router or use phone hotspot |
| `control_node` enters `EMERGENCY_STOP` immediately on launch | Competing `/cmd_vel` publisher (e.g., manual `ros2 topic pub` or teleop terminal left open) | Close external teleop terminals; `hw_gui` automatically destroys its own `/cmd_vel` publisher before launching autonomy |
| Encoders read `2×` or way off after recalibrating | `encoder_filter_node` was left checked during Phase 3 capture | Uncheck `Run encoder_filter_node alongside bridge`, reset `effective_wheel_radius` to `null` in `encoder_calib.yaml`, and re-run Phase 3 |
| Robot drifts consistently in one direction in EKF | IMU bias calibrated while `Apply imu_calib.yaml` was checked, or IMU vibrated | Uncheck `Apply imu_calib.yaml`, re-run Phase 2 completely still, sync to Pi, and re-check it |
| Tab 3 video lags over Wi-Fi | Weak Wi-Fi signal or competing bandwidth | Keep video enabled **only** during Phase 5 tuning; uncheck `Enable Live Video Stream` during autonomous runs |
