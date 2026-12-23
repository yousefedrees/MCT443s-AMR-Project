# Final Physical Hardware Experiments — Protocol, Checklist & Recording Kit

> **Status:** **Pending Final Physical Validation** *(this guide prepares the finalized 10.0 m competition protocol; do not overwrite existing historical 8.0 m / 10.02 m validation reports until the new 3-run physical datasets are captured and verified).*  
> **Reference Platform:** Raspberry Pi 4 (ROS 2 Jazzy) + ESP32 (`230400` baud) + Hiwonder SA8870C (`0x34`) + 4× GA25-370 (12V, 250 RPM) + MPU6050 (`0x68`) + VL53L0X (`0x29`) + OV5647 CSI Camera (`30°` tilt).

---

## 1. Final Recommended Hardware Configurations

Keep `ros2_ws/src/amr_robot/config/safe_mode.yaml` and `fast_mode.yaml` synchronized between Laptop and Raspberry Pi 4:

| Mode | Config File | `v_cruise` | `v_switch` | Task 2 ToF (`detect` / `clear`) | `hard_estop_dist_m` | Intended Use |
|---|---|---:|---:|---|---:|---|
| **Safe Mode** | [`safe_mode.yaml`](../../ros2_ws/src/amr_robot/config/safe_mode.yaml) | `0.55 m/s` | `0.36 m/s` | `0.85 m` / `1.05 m` *(or `1.00 / 1.20`)* | `0.25 m` | **Run 1** (guaranteed 0-touch baseline) |
| **Fast Mode (Validated Baseline)** | [`fast_mode.yaml`](../../ros2_ws/src/amr_robot/config/fast_mode.yaml) w/ CLI override | `0.74 m/s` | `0.58 m/s` | `1.08 m` / `1.28 m` | `0.0 m` *(test `0.18 m` optional)* | **Run 2** (proven 0-hit 10 m race tune) |
| **Fast Mode (Competition Default)** | [`fast_mode.yaml`](../../ros2_ws/src/amr_robot/config/fast_mode.yaml) | `0.80 m/s` | `0.65 m/s` | `1.08 m` / `1.28 m` | `0.0 m` *(test `0.18 m` optional)* | **Run 3** (fresh battery peak speed) |

> **Note on `hard_estop_dist_m`:** Gazebo Harmonic and MATLAB/Simulink validation confirmed `hard_estop_dist_m: 0.18 m` triggers **zero false E-stops** during clean Task 2 lane switches on both `22 cm` and `40 cm` obstacles while restoring a last-resort close-range brake. Optionally test `0.18 m` in a supervised practice run before competition.

---

## 2. Pre-Run Hardware & Sensor Verification Checklist

Complete every item before starting the 3-run sets:

- [ ] **Battery Voltage:** Fully charged 12V battery (`≥ 12.0 V` resting, `#BOOT` healthy; recharge if loaded cruise sags below `0.70 m/s`).
- [ ] **Mechanical & Mounts:** All 4 brass hex couplers tight; camera locked at `30.0°` index hole; VL53L0X horizontal & unobstructed; physical E-STOP switch accessible.
- [ ] **Track Setup (Official Competition Rules):**
  - Task 1: `10.0 m` straight single lane, `40.0 cm` center-to-center black electrical tape (`2.0 cm` wide → `38.0 cm` inner clear width vs `29.5 cm` robot width = `±4.25 cm` inner margin).
  - Task 2: `10.0 m` straight two-lane road (`40.0 cm` each, 3 parallel black tapes), starting centered in the **right lane** (`+1`), obstacles placed at **`4.0 m` (Right lane)** and **`8.0 m` (Left lane)** (record exact physical obstacle dimensions `L × W × H` in cm).
  - Safe braking runout (`≥ 0.8 m` clear space past `10.0 m` finish line for `brake_after_target: true`).
- [ ] **Wi-Fi / SSH & Power Save (Pi 4):**
  ```bash
  ssh amr@<PI_IP> "sudo iw dev wlan0 set power_save off && iw dev wlan0 get power_save"
  ```
- [ ] **Synced Calibration YAMLs on Pi 4:** Verify `camera_calib.yaml`, `imu_calib.yaml` (`gyro_z_scale: 1.00076`), `tof_calib.yaml` (`offset_m: -0.02664`), `encoder_calib.yaml` (`r_L: 0.042322`, `r_R: 0.042342`, `b_eff: 0.4289`), `lane_vision.yaml`, `safe_mode.yaml`, `fast_mode.yaml` match the repository.
- [ ] **Camera Check (Motors OFF):** Run **Camera check** in `./launch_run_gui.sh` under current hall lighting — confirm `conf ≥ 0.70`, `|e_y| < 1.5 cm`, `|e_psi| < 1.5°`, and (for Task 2) all 3 parallel tapes lock cleanly.
- [ ] **VL53L0X Spot Check:** Place obstacle box at `0.50 m` from the front edge of the chassis; verify calibrated `/tof/range` reads `0.50 ± 0.02 m` and reads `+inf` (Clear) on open track.

---

## 3. Exact Launch Commands & Organized CSV Logging

Create the output folder on the Raspberry Pi 4 once:
```bash
mkdir -p ~/MCT443s-AMR-Project/docs/hardware_validation/final_runs
```

### Recommended Execution Method (Zero-Wi-Fi-DDS Race Mode + Localhost 50 Hz CSV Logger)

**Terminal 1 on Pi (start the 50 Hz read-only telemetry recorder first):**
```bash
source /opt/ros/jazzy/setup.bash
source ~/MCT443s-AMR-Project/ros2_ws/install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS

# Replace filename for each run:
#   t1_safe_run{1..3}.csv, t1_fast_run{1..3}.csv,
#   t2_safe_run{1..3}.csv, t2_fast_run{1..3}.csv,
#   t1_fast_disturb.csv, t2_fast_shifted.csv
python3 ~/MCT443s-AMR-Project/scripts/record_physical_run.py \
  --out ~/MCT443s-AMR-Project/docs/hardware_validation/final_runs/t1_fast_run1.csv
```

**Terminal 2 on Pi (or click `LAUNCH RUN` in `./launch_run_gui.sh` with `Race Mode: Zero Wi-Fi DDS` checked):**
```bash
source /opt/ros/jazzy/setup.bash
source ~/camera_ws/install/setup.bash
source ~/MCT443s-AMR-Project/ros2_ws/install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS

# --- Task 1 Safe Mode (3 consecutive runs) ---
ros2 launch amr_robot real.launch.py mode:=safe enable_lane_switch:=false \
  target_distance_m:=10.02 active_lane:=1 obstacle_detect_dist_m:=0.60 obstacle_clear_dist_m:=0.80

# --- Task 1 Fast Mode (3 consecutive runs; optionally test v_cruise:=0.74 first) ---
ros2 launch amr_robot real.launch.py mode:=fast enable_lane_switch:=false \
  target_distance_m:=10.02 active_lane:=1 obstacle_detect_dist_m:=0.60 obstacle_clear_dist_m:=0.80 \
  v_cruise:=0.80

# --- Task 2 Safe Mode (3 consecutive runs, start in Right lane) ---
ros2 launch amr_robot real.launch.py mode:=safe enable_lane_switch:=true \
  target_distance_m:=10.02 active_lane:=1 obstacle_detect_dist_m:=0.90 obstacle_clear_dist_m:=1.10

# --- Task 2 Fast Mode (3 consecutive runs, start in Right lane; active_lane:=0 for 3-tape auto-detect) ---
ros2 launch amr_robot real.launch.py mode:=fast enable_lane_switch:=true \
  target_distance_m:=10.02 active_lane:=1 obstacle_detect_dist_m:=1.08 obstacle_clear_dist_m:=1.28 \
  v_cruise:=0.80 v_switch:=0.65
```

After the robot crosses `10.02 m` and stops smoothly, press `Ctrl+C` in Terminal 2, then `Ctrl+C` in Terminal 1 to flush the CSV.

---

## 4. Repeatable 3-Run Competition Procedure

1. **Task 1 — 3 Consecutive Runs (Safe, then Fast):**
   - Center the robot at `x = 0.00 m` (front edge aligned with start line), zero yaw visually along the black tapes.
   - Start external stopwatch at first wheel motion; stop when front edge crosses `10.00 m` finish line.
   - Record physical stopwatch time, EKF distance vs tape-measured stop distance, and count any **outer-boundary tape touches** (video-verified from behind the robot).
   - *(Optional bonus check)* Run 1 **disturbance recovery** trial starting `+3 cm` off-center / `-5°` angled.
2. **Task 2 — 3 Consecutive Runs (Safe, then Fast):**
   - Place obstacles squarely in **Right lane at `4.0 m`** and **Left lane at `8.0 m`**; start centered in **Right lane (`+1`)**.
   - Record physical stopwatch time, collisions (`0` required), outer tape touches (`0` required), and independent visual/video estimate of minimum geometric side clearance passing each box *(distinct from the logged forward ToF range!)*.
   - Run 1 **shifted-obstacle trial** (e.g., `3.2 m` Right & `7.1 m` Left) to confirm physical avoidance is strictly sensor-triggered.

---

## 5. Automated Metric Extraction & Plotting

Copy the saved CSVs from the Raspberry Pi 4 to your laptop and run:
```bash
scp -r amr@<PI_IP>:~/MCT443s-AMR-Project/docs/hardware_validation/final_runs \
  ~/MCT443s-AMR-Project/docs/hardware_validation/

python3 ~/MCT443s-AMR-Project/scripts/analyze_physical_runs.py \
  --csv-dir docs/hardware_validation/final_runs \
  --out-dir docs/hardware_validation/final_analysis
```
This automatically outputs `summary_metrics.csv` and per-run 3-panel engineering plots (`e_y`, `v_x`/`ω_z`, and measured ToF range).

---

## 6. Physical Experiment Observation Sheet (**Pending Final Physical Validation**)

> **Important Distinction:** Record **Measured ToF Range** (forward sensor reading from CSV) separately from **Independent Physical Geometric Clearance** (closest side/corner gap between chassis and obstacle observed/measured on video or tape measure).

### Task 1 (10.0 m Single Lane) — **Status: Pending Final Physical Validation**

| Run ID | Mode (`v_cruise`) | CSV File | Stopwatch Time [s] | Logged Time [s] | Physical Stop `x` [m] | EKF `s` [m] | `e_y` RMSE [cm] | Outer Tape Touches | Battery [V] | Notes / Verdict |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---|
| `t1_safe_run1` | Safe (`0.55`) | `t1_safe_run1.csv` | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | Pending |
| `t1_safe_run2` | Safe (`0.55`) | `t1_safe_run2.csv` | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | Pending |
| `t1_safe_run3` | Safe (`0.55`) | `t1_safe_run3.csv` | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | Pending |
| `t1_fast_run1` | Fast (`0.80`) | `t1_fast_run1.csv` | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | Pending |
| `t1_fast_run2` | Fast (`0.80`) | `t1_fast_run2.csv` | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | Pending |
| `t1_fast_run3` | Fast (`0.80`) | `t1_fast_run3.csv` | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | Pending |
| `t1_fast_disturb` | Fast (`+3 cm, -5°`) | `t1_fast_disturb.csv` | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | Pending |

### Task 2 (10.0 m Two-Lane Road, Obstacles @ 4 m R & 8 m L) — **Status: Pending Final Physical Validation**

| Run ID | Mode (`v_cr/v_sw`) | Obs Size [cm] | Stopwatch Time [s] | Logged Time [s] | Sw 1 / Sw 2 Dur [s] | Min Measured ToF [m] | Indep. Geom. Clearance [cm] | Collisions | Outer Tape Touches | `e_y` RMSE [cm] | Verdict |
|---|---|---|---:|---:|---|---:|---:|---:|---:|---:|---|
| `t2_safe_run1` | Safe (`0.55/0.36`) | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | Pending |
| `t2_safe_run2` | Safe (`0.55/0.36`) | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | Pending |
| `t2_safe_run3` | Safe (`0.55/0.36`) | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | Pending |
| `t2_fast_run1` | Fast (`0.80/0.65`) | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | Pending |
| `t2_fast_run2` | Fast (`0.80/0.65`) | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | Pending |
| `t2_fast_run3` | Fast (`0.80/0.65`) | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | Pending |
| `t2_fast_shifted` | Fast (`3.2/7.1 m`) | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | _TBD_ | Pending |

### Combined Score Summary (**Pending Final Physical Validation**)
- **Task 1 Best / Average (Safe):** _TBD_ / _TBD_ s
- **Task 1 Best / Average (Fast):** _TBD_ / _TBD_ s
- **Task 2 Best / Average (Safe):** _TBD_ / _TBD_ s
- **Task 2 Best / Average (Fast):** _TBD_ / _TBD_ s
- **Combined Best Competition Time (Task 1 Fast + Task 2 Fast):** _TBD_ s
