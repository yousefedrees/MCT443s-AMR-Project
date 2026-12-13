#pragma once
// ============================================================================
// MCT443s AMR — ESP32 Low-Level Firmware Hardware Configuration
// ============================================================================
// Hardware Platform:
//   - ESP32 DevKit (Arduino IDE)
//   - Hiwonder 4-Channel Encoder DC Motor Driver (SA8870C) on I2C 0x34
//   - MPU6050 6-DOF IMU on I2C 0x68
//   - VL53L0X (default) or VL53L1X 1D ToF LiDAR on I2C 0x29
//   - Raspberry Pi 4 <-> ESP32 USB Serial @ 230400 baud (CSV + XOR checksum)
//
// Adjust the constants below if your wiring, motor channels, or encoder polarity
// differ on the final chassis. Always test FIRST with drive wheels lifted off
// the ground!
// ============================================================================

// --- Serial Link (RPi 4 <-> ESP32) ---
#define SERIAL_BAUD_RATE       230400
#define LOOP_RATE_HZ           50
#define LOOP_PERIOD_US         (1000000UL / LOOP_RATE_HZ)  // 20000 us = 20 ms
#define CMD_WATCHDOG_MS        300UL                       // Hard brake if no valid CMD > 300 ms

// --- I2C Bus (shared by Hiwonder 0x34, MPU6050 0x68, ToF 0x29) ---
#define I2C_SDA_PIN            21
#define I2C_SCL_PIN            22
#define I2C_CLOCK_HZ           400000UL  // 400 kHz Fast Mode (drop to 100000UL if wires are long)

// --- Hiwonder 4-Channel SA8870C Motor Driver Registers ---
#define HIWONDER_I2C_ADDR          0x34
#define HIWONDER_MOTOR_TYPE_ADDR   20
#define HIWONDER_FIXED_SPEED_ADDR  51
#define HIWONDER_ENCODER_ADDR      60
#define HIWONDER_MOTOR_TYPE_JGB    3

// --- Differential-Drive Motor Channel Mapping (0=M1, 1=M2, 2=M3, 3=M4) ---
// Matches your existing sketch mapping:
//   M1 (idx 0) = FR (unused after caster swap -> sent 0)
//   M2 (idx 1) = FL (unused after caster swap -> sent 0)
//   M3 (idx 2) = RR -> Right drive wheel
//   M4 (idx 3) = RL -> Left drive wheel
// If you plugged the 2 rear drive motors into M1 & M2 instead, change indices here.
#define RIGHT_MOTOR_IDX        1
#define LEFT_MOTOR_IDX         0

// Motor command & encoder polarity so that +v_mps drives FORWARD (+X)
// and +w_radps turns COUNTER-CLOCKWISE (+Z, ROS REP-103: vR > vL).
// In your previous sketch, negative command drove forward -> default sign = -1.
// Verify on bench with wheels off the ground before placing robot on the floor!
#define LEFT_MOTOR_SIGN        (-1)
#define RIGHT_MOTOR_SIGN       (-1)
#define LEFT_ENC_SIGN          (-1)
#define RIGHT_ENC_SIGN         (-1)

// --- Robot Kinematics & Encoder Geometry (match robot_physical_parameters.yaml) ---
#define WHEEL_RADIUS_M         0.0420f   // 84.0 mm loaded effective OD (85.0 mm unloaded CAD)
#define WHEEL_SEPARATION_M     0.2570f   // 4WD track width (with 30 mm couplers)
#define ENCODER_PPR            1500.0f   // Pulses per full wheel revolution (Hiwonder total ticks)
#define MAX_REALISTIC_WHEEL_MPS 2.5f     // Glitch rejection cap on single encoder read

// --- Hiwonder Speed Scaling & Outer Velocity Trim PI ---
// In your previous sketch: speed_cmd = rpm / 4.0f (0.25 cmd units per RPM).
// Set USE_WHEEL_PI_TRIM to 1 to let the ESP32 trim steady-state speed error on top
// of the Hiwonder internal controller; set to 0 for pure feedforward scaling.
#define HIWONDER_CMD_PER_RPM   0.25f
#define HIWONDER_MAX_CMD       100       // Safety cap (max hardware is 127)
#define MAX_CMD_LINEAR_MPS     1.20f     // Clamp incoming linear velocity [m/s]
#define MAX_CMD_ANGULAR_RADPS  4.00f     // Clamp incoming angular velocity [rad/s]

#define USE_WHEEL_PI_TRIM      1
#define WHEEL_KP               15.0f     // [cmd units / (m/s)]
#define WHEEL_KI               25.0f     // [cmd units / m]
#define WHEEL_I_CLAMP          20.0f     // Anti-windup clamp [cmd units]
#define RPM_EMA_ALPHA          0.40f     // Light smoothing on reported wheel velocity

// --- MPU6050 IMU Configuration (I2C 0x68) ---
#define MPU6050_I2C_ADDR       0x68
// Axis sign alignment to ROS REP-103 (+X forward, +Y left, +Z up):
// Flip to -1.0f if the MPU6050 PCB is mounted rotated/upside-down.
#define IMU_SIGN_X             (1.0f)
#define IMU_SIGN_Y             (1.0f)
#define IMU_SIGN_Z             (1.0f)

// --- ToF Sensor Selection (I2C 0x29) ---
// 0 = VL53L0X (Pololu VL53L0X library — matches your current sketch)
// 1 = VL53L1X (Pololu VL53L1X library — supports Long Mode + 8x8 SPAD ROI)
#define USE_VL53L1X            0
#define TOF_LONG_RANGE_MODE    1         // VL53L0X Long Range (0.1 MCPS, VCSEL 18/14 -> ~1.5-2.0 m indoors)
#define TOF_TIMING_BUDGET_US   33000UL   // 33 ms (~30 Hz continuous, matches Long Range mode)
#define TOF_INTER_MEAS_MS      35U       // VL53L1X only (VL53L0X uses back-to-back continuous mode)
#define TOF_READ_INTERVAL_MS   10UL      // Non-blocking interrupt-status poll interval [ms]
#define TOF_STALE_TIMEOUT_MS   150UL     // Fallback to clear sentinel if no fresh ToF sample [ms]
#define TOF_MAX_VALID_MM       4000U
#define TOF_CLEAR_MM           8191U     // Standard VL53L0X out-of-range sentinel (mapped to +inf in ROS)

// Optional XSHUT pins reserved for future multi-ToF expansion (unused = -1)
#define TOF_XSHUT_PIN          (-1)

// Optional physical E-Stop switch input (active-LOW to GND with INPUT_PULLUP).
// Set to a free GPIO (e.g., 32 or 33) when wired; -1 disables hardware E-Stop pin.
#define ESTOP_HW_PIN           (-1)
