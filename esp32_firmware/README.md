# ESP32 Low-Level Firmware (MCT443s 4WD Skid-Steer AMR)

Arduino IDE sketch for the ESP32 DevKit acting as the real-time hardware bridge between the Raspberry Pi 4 (ROS 2 Jazzy) and the robot's I2C peripherals.

## Hardware Supported (Shared I2C @ `100 kHz`: `SDA = GPIO 21`, `SCL = GPIO 22`)
1. **Hiwonder 4-Channel Encoder DC Motor Driver (SA8870C)** — I2C `0x34` driving **4× GA25-370 (12V, 250 RPM, 1:34) DC motors**
   - **Confirmed Final Hardware Motor Channel Mapping** *(front = camera-facing direction)*:
     - `M1` (`RL_MOTOR_IDX = 0`) → **Rear-Left (RL)** *(Left group)*
     - `M2` (`RR_MOTOR_IDX = 1`) → **Rear-Right (RR)** *(Right group)*
     - `M3` (`FL_MOTOR_IDX = 2`) → **Front-Left (FL)** *(Left group)*
     - `M4` (`FR_MOTOR_IDX = 3`) → **Front-Right (FR)** *(Right group)*
     - **LEFT:** `M1 & M3` · **RIGHT:** `M2 & M4` · **FRONT:** `M3 & M4` · **REAR:** `M1 & M2`
   - All 4 channels are independently velocity-trimmed in 4WD skid-steer; left (`M1`, `M3`) and right (`M2`, `M4`) encoders are grouped consistently in both firmware and `esp32_bridge_node` (`1500 PPR`), while preserving the frozen `TEL` contract and appending per-channel ticks/velocities.
   - **50 Hz MPU6050 Gyro-Rate + Command-Lead Inner Yaw Loop:** Uses full-power speed register `0x33` (`MOTOR_FIXED_SPEED_ADDR`; register `0x1F` hardware-caps around `0.15 m/s` on this SA8870C board) with `USE_GYRO_YAW_INNER_LOOP = 1`, `GYRO_YAW_KP = 0.50`, `GYRO_CMD_LEAD_S = 0.15 s`, `GYRO_CMD_LEAD_MAX = 1.20 rad/s`, `HIWONDER_CMD_PER_RPM = 0.228`, `WHEEL_KP = 22.0`, `HIWONDER_MAX_CMD = 75`, and steering-priority clamping (`±0.75`). Cuts floor steering lag from `~540 ms` down to `~140–240 ms` and CCW↔CW zero-crossing from `641 ms` down to `177 ms`, while keeping raw `TEL` `g_gz` completely unaltered for ROS 2 EKF calibration.
   - **In-Place Turn Anti-Scrub Boost (`|v_cmd| < 0.05 m/s`):** During pure in-place manual/Go-To rotations, engages a bounded gyro-PI yaw loop (`INPLACE_GYRO_YAW_KP = 0.90`, `INPLACE_GYRO_YAW_KI = 2.50`, clamp `±3.00 rad/s`), stronger per-wheel anti-stall trim (`INPLACE_WHEEL_KP = 45.0`), and full Hiwonder torque headroom (`INPLACE_HIWONDER_MAX_CMD = 100`, `INPLACE_MAX_DV_MPS = 1.08 m/s`) while leaving rolling Task 1 / Task 2 autonomous dynamics completely untouched.
   - **Wheel Radius & Zero Double-Calibration Note:** `WHEEL_RADIUS_M = 0.04157 m` in `config.h` is paired strictly with `HIWONDER_CMD_PER_RPM = 0.228` for internal motor feedforward/trim. The ESP32 transmits raw polarity-normalized encoder ticks in `TEL`, and ROS 2 `esp32_bridge_node` integrates `/wheel/odom_unfiltered` directly from raw ticks using `encoder_calib.yaml` (`r_L = 0.042322 m`, `r_R = 0.042342 m`, `b_eff = 0.4289 m`, validated to `-1 cm` over `8.0 m`), with `encoder_filter_node` keeping `linear_scale = 1.0` / `angular_scale = 1.0` — guaranteeing **zero double calibration**.
   - **Important Driver Note:** Register `20` (`MOTOR_TYPE = 3`) and Register `21` (`ENC_POLARITY = 0`) are **1-byte registers** — writing 4 bytes at register `20` overflows into register `21` and breaks Hiwonder's internal PID. Firmware writes 1 byte each with 5× boot retries and 2-second runtime auto-recovery (works even if 12V battery power is switched on after ESP32 boot).
2. **MPU6050 6-DOF IMU** — I2C `0x68` (transmits raw SI `ax, ay, az` & `gx, gy, gz` for ROS 2 calibration & EKF)
3. **ToF LiDAR (`VL53L0X` default, or `VL53L1X`)** — I2C `0x29`
   - Set `#define USE_VL53L1X 0` for Pololu `VL53L0X` (default, calibrated in `tof_calib.yaml`) or `1` for Pololu `VL53L1X` (Long Mode + 8×8 SPAD ROI).
   - Firmware performs a 10-pulse I2C bus recovery before `Wire.begin()`, uses a `500 ms` timeout during `VL53L0X::init()` SPAD calibration (tightened to `50 ms` for non-blocking 50 Hz runtime), and auto-retries every 2 seconds if disconnected.

## Required Arduino IDE Libraries
* `Adafruit MPU6050` (and `Adafruit Unified Sensor`)
* `VL53L0X` by Pololu *(or `VL53L1X` by Pololu if `USE_VL53L1X == 1`)*

## Flashing Steps (Arduino IDE or Headless Raspberry Pi 4 CLI)
### Option A — Directly from Raspberry Pi 4 (`arduino-cli`, no unplugging needed!)
```bash
# Stop any ROS bridge holding /dev/ttyUSB0 first, then compile & upload:
arduino-cli compile --fqbn esp32:esp32:esp32 ~/MCT443s-AMR-Project/esp32_firmware/amr_esp32_firmware
arduino-cli upload -p /dev/ttyUSB0 --fqbn esp32:esp32:esp32 ~/MCT443s-AMR-Project/esp32_firmware/amr_esp32_firmware
```

### Option B — Arduino IDE (Laptop)
1. Open `amr_esp32_firmware/amr_esp32_firmware.ino` (it automatically loads `config.h` in the second tab).
2. Review `config.h` (`FL/FR/RL/RR_MOTOR_IDX`, per-wheel motor/encoder signs, `USE_VL53L1X`).
3. Select your ESP32 board and COM/USB port, then click **Upload**.
4. Open Serial Monitor at **`230400` baud** — you should see:
   ```text
   #BOOT driver=1 imu=1 tof=1 rate=50Hz baud=230400
   TEL,<t_ms>,<vL>,<vR>,<ticksL>,<ticksR>,<yaw>,<gz>,<ax>,<tof_mm>,<ay>,<az>,<gx>,<gy>*<XX>
   ```

## Serial Protocol (230400 baud, XOR Checksum `*XX`)
* **RX (`RPi 4 -> ESP32`, 50 Hz):**
  * `CMD,<v_mps>,<w_radps>,<estop_flag>*<XX>\n`
  * `MTEST,<ch_1_to_4>,<cmd_int>,<duration_ms>,<apply_sign>*<XX>\n` *(bounded low-speed single-motor bench test, auto-stops after `duration_ms` ≤ 1500 ms)*
* **TX (`ESP32 -> RPi 4`, 50 Hz):**
  * `TEL,<t_ms>,<vL>,<vR>,<ticksL>,<ticksR>,<yaw>,<gz>,<ax>,<tof_mm>,<ay>,<az>,<gx>,<gy>,<tM1>,<tM2>,<tM3>,<tM4>,<vM1>,<vM2>,<vM3>,<vM4>*<XX>\n`
* **Watchdog Safety:** If no valid `CMD` packet arrives for `> 300 ms` (or `estop_flag == 1`), all 4 motors immediately hard-brake (`0`).
* **Fail-Safe ToF:** If VL53L0X fails init, returns I2C error, or goes stale (`> 200 ms`), firmware emits `tof_mm = 0` (`NaN` in ROS) rather than clear-space `8191`.

## First Bench Test (Safety!)
1. **Lift all 4 drive wheels off the ground** before connecting the battery!
2. Connect the ESP32 to the Raspberry Pi 4 via USB (appears as `/dev/ttyUSB0` or `/dev/ttyACM0`).
3. **Recommended (GUI from Laptop):** Launch `./launch_hw_gui.sh` → Tab 1 (`Bench Test + Teleop`) and follow [docs/HW_GUI_CALIBRATION_GUIDE.md](../docs/HW_GUI_CALIBRATION_GUIDE.md) to verify 50 Hz sensor streams, polarity, armed hold-to-move teleop, and Spacebar E-STOP.
4. **CLI Alternative:** Run the bridge directly:
   ```bash
   ros2 run amr_robot esp32_bridge_node --ros-args -p serial_port:=/dev/ttyUSB0 -p apply_imu_calib:=false
   ```
   Then verify live topics (`ros2 topic hz /wheel/odom_raw /imu/data_raw /tof/range_raw`) and send a slow forward command (`+0.15 m/s`) confirming **all 4 wheels spin forward** and `odom.twist.twist.linear.x` is **positive** (flip individual `FL/RL/FR/RR_MOTOR_SIGN` or `*_ENC_SIGN` in `config.h` if any wheel is reversed).
