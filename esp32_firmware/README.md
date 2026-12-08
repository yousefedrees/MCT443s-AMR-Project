# ESP32 Low-Level Firmware (MCT443s AMR)

Arduino IDE sketch for the ESP32 DevKit acting as the real-time hardware bridge between the Raspberry Pi 4 (ROS 2 Jazzy) and the robot's I2C peripherals.

## Hardware Supported (Shared I2C: `SDA = GPIO 21`, `SCL = GPIO 22`)
1. **Hiwonder 4-Channel Encoder DC Motor Driver (SA8870C)** — I2C `0x34`
   - Rear-left drive motor: `M4` (`LEFT_MOTOR_IDX = 3`)
   - Rear-right drive motor: `M3` (`RIGHT_MOTOR_IDX = 2`)
   - Unused front channels (`M1`, `M2`) are always commanded `0`
   - Encoder PPR: `1500.0` (adjustable in `config.h`)
2. **MPU6050 6-DOF IMU** — I2C `0x68` (transmits raw SI `ax, ay, az` & `gx, gy, gz` for ROS 2 calibration & EKF)
3. **ToF LiDAR (`VL53L0X` default, or `VL53L1X`)** — I2C `0x29`
   - Set `#define USE_VL53L1X 0` for Pololu `VL53L0X` (default) or `1` for Pololu `VL53L1X` (Long Mode + 8×8 SPAD ROI)

## Required Arduino IDE Libraries
* `Adafruit MPU6050` (and `Adafruit Unified Sensor`)
* `VL53L0X` by Pololu *(or `VL53L1X` by Pololu if `USE_VL53L1X == 1`)*

## Flashing Steps (Arduino IDE)
1. Open `amr_esp32_firmware/amr_esp32_firmware.ino` (it automatically loads `config.h` in the second tab).
2. Review `config.h` (`LEFT_MOTOR_IDX`, `RIGHT_MOTOR_IDX`, signs, `USE_VL53L1X`).
3. Select your ESP32 board and COM/USB port, then click **Upload**.
4. Open Serial Monitor at **`230400` baud** — you should see:
   ```text
   #BOOT driver=1 imu=1 tof=1 rate=50Hz baud=230400
   TEL,<t_ms>,<vL>,<vR>,<ticksL>,<ticksR>,<yaw>,<gz>,<ax>,<tof_mm>,<ay>,<az>,<gx>,<gy>*<XX>
   ```

## Serial Protocol (230400 baud, XOR Checksum `*XX`)
* **RX (`RPi 4 -> ESP32`, 50 Hz):** `CMD,<v_mps>,<w_radps>,<estop_flag>*<XX>\n`
* **TX (`ESP32 -> RPi 4`, 50 Hz):** `TEL,<t_ms>,<vL>,<vR>,<ticksL>,<ticksR>,<yaw>,<gz>,<ax>,<tof_mm>,<ay>,<az>,<gx>,<gy>*<XX>\n`
* **Watchdog Safety:** If no valid `CMD` packet arrives for `> 300 ms` (or `estop_flag == 1`), all motors immediately hard-brake (`0`).

## First Bench Test (Safety!)
1. **Lift the rear drive wheels off the ground** before connecting the battery!
2. Connect the ESP32 to the Raspberry Pi 4 via USB (appears as `/dev/ttyUSB0` or `/dev/ttyACM0`).
3. Run the bridge alone:
   ```bash
   ros2 run amr_robot esp32_bridge_node --ros-args -p serial_port:=/dev/ttyUSB0 -p apply_imu_calib:=false
   ```
4. Verify live topics (`ros2 topic hz /wheel/odom_raw /imu/data_raw /tof/range`).
5. Send a slow forward command (`+0.15 m/s`) and verify **both wheels spin forward** and `odom.twist.twist.linear.x` is **positive** (flip `LEFT_MOTOR_SIGN`/`RIGHT_MOTOR_SIGN` or `LEFT_ENC_SIGN`/`RIGHT_ENC_SIGN` in `config.h` if reversed).
