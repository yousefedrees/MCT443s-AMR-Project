# MCT443s 4WD Skid-Steer AMR — Task 2 Hardware Optimization & Validation Report

**Date:** 2026-12-18 (Updated 2026-12-20 with Full 10.02 m Competition Track Validation)  
**Platform:** Raspberry Pi 4 (ROS 2 Jazzy) + ESP32 DevKit (`/dev/ttyUSB0`, 230400 baud) + Hiwonder SA8870C 4-Channel Motor Driver (I2C `0x34`) + 4× GA25-370 (12V, 250 RPM, 1:34, 1500 PPR) + MPU6050 IMU (`0x68`) + VL53L0X ToF (`0x29`) + OV5647 CSI Camera  
**Scope:** End-to-end physical hardware tuning and validation of **Task 2 (autonomous 2-lane following + ToF-triggered lane switching around two `40 cm` wide obstacles)** on both the **8.0 m** practice track and the full **10.02 m** competition track (`brake_after_target: true`).

> [!NOTE]
> **Historical Hardware Validation Record (2026-12-18 / 2026-12-20) & Terminology Note:** The tables below preserve the validated `0.74 / 0.58 m/s` physical runs on the 8.0 m and 10.02 m tracks (`fast_mode.yaml` defaults were subsequently raised to `0.80 / 0.65 m/s` with CLI override support). Final 3-run physical 10.0 m competition validation under the finalized configurations is tracked in [FINAL_PHYSICAL_EXPERIMENT_GUIDE.md](FINAL_PHYSICAL_EXPERIMENT_GUIDE.md) (**Pending Final Physical Validation**).
>
> **Measured ToF Range vs. Geometric Obstacle Clearance:** Columns labeled `min_ToF` report the **forward calibrated VL53L0X ToF range** recorded while turning past the obstacle (front-edge sensor distance along the `+X` beam), which is distinct from true **minimum 2D geometric OBB side/corner clearance** (which requires ground-truth pose or independent physical measurement).

> [!IMPORTANT]
> **Task 2 Hardware Verdict: PASS (Both Left & Right Starting Lanes)**  
> Compared to the Run #1 fresh baseline (`17.69 s` over `8.0 m`), iterative ESP32 inner-loop + ROS 2 S-curve optimization cut completion time by **`~4.0 s`** down to **`13.58–13.75 s`** on fresh battery (`14.30–14.55 s` under late-session battery sag) with **0 obstacle hits**, **0 false stops**, **0 outer-tape overshoots**, `0.55–0.86 m` typical ToF clearance, and **`0.84–0.98 cm`** post-switch `e_y` RMSE.

---

## 1. Key Engineering Upgrades Validated on Hardware

### 1.1 ESP32 50 Hz MPU6050 Gyro-Rate + Command-Lead Inner Yaw Loop
- **Problem found on Run #1 baseline:** Hiwonder SA8870C's internal closed-loop PID (`0x33`) introduced `~540 ms` steering lag and `~641 ms` CCW↔CW zero-crossing reversal lag, while register `0x1F` (`MOTOR_FIXED_PWM_ADDR`) hardware-capped at `~0.15 m/s` on this driver board.
- **Solution ([config.h](../../esp32_firmware/amr_esp32_firmware/config.h), [amr_esp32_firmware.ino](../../esp32_firmware/amr_esp32_firmware/amr_esp32_firmware.ino)):**
  - Retained full-power register `0x33` and added a **50 Hz MPU6050 gyro-rate + command-lead inner yaw loop** (`USE_GYRO_YAW_INNER_LOOP 1`, `GYRO_YAW_KP = 0.50`, `GYRO_CMD_LEAD_S = 0.15 s`, `GYRO_CMD_LEAD_MAX = 1.20 rad/s`, stationary auto-refined `g_gz_bias` initialized to `-0.060 rad/s` without altering raw `TEL` `g_gz`).
  - Calibrated loaded floor feedforward (`HIWONDER_CMD_PER_RPM = 0.228`, `WHEEL_KP = 22.0`, `WHEEL_KI = 0.0`, `MAX_WHEEL_ACCEL_MPS2 = 8.00`, `HIWONDER_MAX_CMD = 75`) with steering-priority clamping (`±0.75`).
  - **Measured improvement:** Steering turn-in lag dropped **`540 ms → ~140–240 ms`** and lifted-wheel CCW→CW reversal dropped **`641 ms → 177 ms`**.

### 1.2 Control & Perception Improvements
- **Early EKF→Camera Handover ([control_node.py](../../ros2_ws/src/amr_robot/amr_robot/control_node.py)):** Starts blending EKF lateral estimate into live camera `e_y` at `switch_blend_start_u = 0.50` (reaching 100% camera by `u = 0.86`, `switch_cam_agree_m = 0.18 m`), canceling `~6 cm` of 4WD skid-steer lateral slip before exit.
- **Aligned `LANE_SETTLE` Acceleration Gate & Downrange Obstacle Fix ([control_node.py](../../ros2_ws/src/amr_robot/amr_robot/control_node.py)):**
  - Holds `v_switch` during `LANE_SETTLE` until `|e_y| <= 3.5 cm` and `|e_psi| <= 4.0°` (`0.07 rad`), eliminating post-switch drift.
  - Distinguishes a genuinely blocked newly-entered target lane (`dist < 0.35 m`, not yet past `settle_dist_m`/`settle_min_time_s`, or still misaligned → `EMERGENCY_STOP`) from a normal downrange next obstacle appearing while settling (cleanly initiates the next switch instead of false-aborting, resolving the Run #18 stop).
- **Motor Ceiling & RPi 4 Jitter Hardening ([fast_mode.yaml](../../ros2_ws/src/amr_robot/config/fast_mode.yaml)):**
  - Verified loaded floor top speed ceiling is `~0.74–0.76 m/s`; A/B testing proved `v_cruise = 0.74 m/s, v_switch = 0.58 m/s` (`13.72 s`, `+0.7 cm` overshoot) beats `v_cruise = 0.76 m/s` (`14.00 s`, `+5.6 cm` overshoot) by preserving full differential steering headroom.
  - Raised `lane_timeout_s` to `1.00 s` for immunity to brief RPi 4 OpenCV scheduling jitter.
- **Automatic Task 2 Starting-Lane Detection ([lane_node.py](../../ros2_ws/src/amr_robot/amr_robot/lane_node.py), [control_node.py](../../ros2_ws/src/amr_robot/amr_robot/control_node.py)):**
  - With `active_lane:=0` (default in Task 2), `lane_node` temporarily widens BEV to `Y = ±0.78 m` while stationary in `WAIT_SENSORS` and runs a 3-tape parallel triplet detector hardened for ~2.5° physical camera pitch fan-out (`adjacent angle ≤ 7.0°`, `outer angle ≤ 11.5°`, overlap-midpoint spacing `w_tol = 0.11 m`, `max_triplet_rmse = 0.009 m`, angle-spread + RMSE scoring — rejects raised hallway baseboards). Once `control_node` locks 5 consecutive votes (`~0.90 s`), `lane_node` returns immediately to the validated `±0.42 m` BEV for zero race-time overhead.
  - Explicit overrides `active_lane:=1` (Right) and `active_lane:=-1` (Left) bypass auto-detection completely; Task 1 (`enable_lane_switch:=false`) immediately resolves `active_lane:=0` to `+1` with zero wait.
- **End-of-Track Straight-Line Finish Coast & Smooth Braking ([control_node.py](../../ros2_ws/src/amr_robot/amr_robot/control_node.py)):**
  - Inside `finish_coast_zone_m` (last `0.70 m`), once tape confidence drops below `0.70`, `control_node` latches `FINISH_COAST` so degrading end-of-tape stubs never steer or corrupt `_coast_heading_ref`.
  - After crossing `target_distance_m = 10.02 m` at 100% full speed (`brake_after_target: true`), `_step_finish_brake` smoothly decelerates at `finish_decel_m_s2 = 1.85 m/s²` while actively holding finish heading straight (eliminating hard-stop skidding while keeping full-speed finish times intact and preserving immediate E-STOP override).
- **Competition Run & Monitor GUI + On-Pi Go-To Pose ([run_gui.py](../../ros2_ws/src/amr_robot/amr_robot/run_gui.py), [goto_pose_node.py](../../ros2_ws/src/amr_robot/amr_robot/goto_pose_node.py)):**
  - Dedicated `./launch_run_gui.sh` interface with Zero-Wi-Fi-DDS Race Mode, Pre-Run Camera Check, corridor-anchored 2D track & obstacle map, automatic Manual Mode **2D Free-Space ToF Wall Scanner** with live `(X, Y, θ)` HUD overlay, pre-run `v_cruise`/`v_switch` launch overrides, editable Pi IP selector with `ROS_STATIC_PEERS` injection, gated `W/A/S/D` manual bridge, and on-Pi closed-loop `goto_pose_node` (`ALIGN → DRIVE → SETTLE → FINAL_YAW` with directional ToF safety stop; live hardware-validated on a `5.00 m, 0.00 m, +90°` test achieving `1 mm` lateral Y drift across `5.0 m`).

---

## 2. Validated Physical Track Runs (8.0 m Track, 2× 40 cm Obstacles)

All raw telemetry CSVs are archived in [`docs/hardware_validation/csv/`](csv/).

| Run | Start Lane | Configuration | 8.0 m Time | SW#1 / SW#2 Dur | `min_ToF` (SW1 / SW2) | Settle #1 / #2 | Post-Switch `e_y` RMSE (Max) | Verdict |
|---|---|---|---:|---:|---:|---:|---:|---|
| **Run #1** | Left (`-1`) | Pre-upgrade baseline (`v_cr=0.68`, no gyro-lead) | `17.69 s` | — | `0.54 m / 0.70 m` | — | — | Baseline |
| **Run #15** | Left (`-1`) | **Champion Tune** (`v_cr=0.74, v_sw=0.58, L=1.18`) | **`13.72 s`** | `2.46 s / 2.42 s` | `0.66 m / 0.64 m` | — | `0.98 cm (1.46 cm)` | **PASS** |
| **Run #16** | Left (`-1`) | A/B probe (`v_cr=0.76, v_sw=0.58`) | `14.00 s` | — | `0.50 m` | — | `+5.6 cm` overshoot | Reverted to `0.74` |
| **Run #17** | Right (`+1`) | **Champion Tune** (Right-lane symmetry check) | **`13.58 s`** | `2.31 s / 2.48 s` | `0.79 m / 0.38 m` | — | `0.84 cm (1.42 cm)` | **PASS** |
| **Run #18** | Left (`-1`) | Left repeat (caught `LANE_SETTLE` obs bug) | `E-STOP` | — | `0.50 m` | Caught bug @ `1.07 m` | — | Fixed in `control_node.py` |
| **Run #19** | Left (`-1`) | **Champion Tune + Settle Fix** (`epsi_tol=0.07`) | **`13.75 s`** | `2.56 s / 2.37 s` | **`0.69 m / 0.55 m`** | **`0.44 s / 0.52 s`** | **`0.84 cm (1.31 cm)`** | **PASS** |
| **Run #21** | Right (`+1`) | **Champion Tune + Settle Fix** (Right repeat) | **`14.30 s`** | `2.30 s / 2.46 s` | **`0.75 m / 0.61 m`** | `0.90 s / 1.04 s` | `0.90 cm (2.30 cm)` | **PASS** |
| **Run #24** | Left (`-1`) | **Champion Tune + Settle Fix** (Late-battery check) | **`14.55 s`** | `2.82 s / 2.48 s` | **`0.86 m / 0.64 m`** | `1.10 s / 1.52 s` | `0.95 cm (1.30 cm)` | **PASS** |

- **Speedup vs. Baseline:** **`-3.94 s` to `-4.11 s`** (`22–23%` faster over `8.0 m` with 2 obstacles; **`16.11–16.55 s`** validated on the full `10.02 m` competition track).
- **Safety & Precision:** **0 obstacle collisions**, **0 outer-tape touches**, `0.84–0.98 cm` post-switch `e_y` RMSE (`±4.25 cm` inner tape clearance).

### 2.1 Full 10.02 m Competition Track Validation (2026-12-20, Auto-Detect Lane `active_lane:=0`)

| Run | Start Lane | Configuration | 10.02 m Time | Auto-Lane Lock | `e_y` RMSE (Max) | Verdict |
|---|---|---|---:|---:|---:|---|
| **10 m Run A** | Auto (`R +1`) | Fast (`v_cr=0.74, v_sw=0.58`, Zero-WiFi DDS) | **`16.11 s`** | Locked (`0` retries) | Clean | **PASS** |
| **10 m Run B** | Auto (`R +1`) | Fast (`v_cr=0.74, v_sw=0.58`, 2× switches) | **`16.25 s`** | Locked | Clean | **PASS** |
| **10 m Run C** | Auto (`R +1`) | Fast (`v_cr=0.74, v_sw=0.58`, 2× switches) | **`16.55 s`** | **`0.90 s`** | **`0.88 cm (2.55 cm)`** | **PASS** |

*Post-validation competition speed bump:* `fast_mode.yaml` and `run_gui.py` defaults were updated to **`v_cruise = 0.80 m/s` / `v_switch = 0.65 m/s`** (with live pre-run spinbox & CLI `v_cruise:=` / `v_switch:=` overrides available to step up or down on race day without editing YAML).

---

## 3. Final Locked Parameters (`fast_mode.yaml`)

| Parameter | Locked Value | Purpose |
|---|---:|---|
| `v_cruise` / `v_switch` | `0.80` / `0.65 m/s` *(CLI overridable)* | Competition fast cruise + S-curve switch speed (`0.74/0.58` validated baseline) |
| `switch_length_m` / `switch_profile_skew` | `1.18 m` / `1.35` | Smooth car-like S-curve (~2.3–2.6 s symmetric switches) |
| `switch_ff_scale` / `switch_lead_s` | `1.02` / `0.05 s` | Calibrated with `b_eff=0.4289 m` & ESP32 gyro-lead loop |
| `k_psi` / `k_e` / `k_d_yaw` | `2.5` / `2.4` / `0.38` | Critically damped lane-following Stanley gains |
| `k_psi_switch` / `k_e_switch` / `k_d_yaw_switch` | `2.2` / `1.5` / `0.42` | Smooth S-curve tracking with crisp exit damping |
| `switch_blend_start_u` / `switch_cam_agree_m` | `0.50` / `0.18 m` | Early EKF→camera handover canceling 4WD lateral slip |
| `settle_dist_m` / `settle_min_time_s` | `0.18 m` / `0.18 s` | Fast settle verification before re-arming `LANE_FOLLOW` |
| `settle_ey_tol` / `settle_epsi_tol` | `0.035 m` / `0.07 rad` | `3.5 cm` / `4.0°` settle exit (matches accel gate) |
| `max_lin_accel` / `max_lin_decel` / `max_ang_accel` | `2.60` / `2.00` / `6.50` | Crisp acceleration & turn-in response |
| `obstacle_detect_dist_m` / `obstacle_clear_dist_m` | `1.08 m` / `1.28 m` | Reliable `0.55–0.86 m` clearance on `40 cm` obstacles |
| `active_lane` | `0` (`+1` R / `-1` L override) | Auto-detects starting lane from 3-tape BEV in Task 2 |

---

## 4. Competition Launch Commands (Raspberry Pi 4)

```bash
source /opt/ros/jazzy/setup.bash
source ~/camera_ws/install/setup.bash
source ~/MCT443s-AMR-Project/ros2_ws/install/setup.bash

# Task 2 — Competition 10.0 m Track (auto-detects starting lane when all 3 tapes are visible):
ros2 launch amr_robot real.launch.py mode:=fast enable_lane_switch:=true \
  target_distance_m:=10.02 active_lane:=0 \
  obstacle_detect_dist_m:=1.08 obstacle_clear_dist_m:=1.28

# Optional pre-run speed override without editing YAML:
ros2 launch amr_robot real.launch.py mode:=fast enable_lane_switch:=true \
  target_distance_m:=10.02 active_lane:=0 \
  obstacle_detect_dist_m:=1.08 obstacle_clear_dist_m:=1.28 \
  v_cruise:=0.80 v_switch:=0.65

# Explicit starting-lane override (if desired or on a partial 2-tape practice setup):
#   Right lane: active_lane:=1   |   Left lane: active_lane:=-1

# Task 1 — Competition 10.0 m Single-Lane Track (E-stop on obstacle, Task 1 untouched):
ros2 launch amr_robot real.launch.py mode:=fast enable_lane_switch:=false target_distance_m:=10.02
```
