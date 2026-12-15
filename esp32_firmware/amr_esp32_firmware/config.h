#pragma once
// ============================================================================
// MCT443s AMR — ESP32 Low-Level Firmware Hardware Configuration (4WD Skid-Steer)
// ============================================================================
// Hardware Platform:
//   - ESP32 DevKit (Arduino IDE)
//   - 4x GA25-370 (JGA25-370) 12V DC Metal-Gear Motors w/ Hall Encoders
//     * Gear ratio: 1:34 | No-load: 250 RPM (~1.10 m/s @ r=0.042 m)
//     * Loaded cruise: ~0.95 m/s | Rated torque: 4.3 kg*cm (0.422 N*m)
//     * Stall torque: 9.0 kg*cm (0.883 N*m) | Encoder: ~1500 PPR (44 * 34 = 1496)
//   - Hiwonder 4-Channel Encoder DC Motor Driver (SA8870C) on I2C 0x34
//   - MPU6050 6-DOF IMU on I2C 0x68
//   - VL53L0X (default) or VL53L1X 1D ToF LiDAR on I2C 0x29
//   - Raspberry Pi 4 <-> ESP32 USB Serial @ 230400 baud (CSV + XOR checksum)
//
// Adjust the constants below if your wiring, motor channels, or encoder polarity
// differ on the final chassis. Always test FIRST with all 4 drive wheels lifted!
// ============================================================================

// --- Serial Link (RPi 4 <-> ESP32) ---
#define SERIAL_BAUD_RATE       230400
#define LOOP_RATE_HZ           50
#define LOOP_PERIOD_US         (1000000UL / LOOP_RATE_HZ)  // 20000 us = 20 ms
#define CMD_WATCHDOG_MS        300UL                       // Hard brake if no valid CMD > 300 ms

// --- I2C Bus (shared by Hiwonder 0x34, MPU6050 0x68, ToF 0x29) ---
#define I2C_SDA_PIN            21
#define I2C_SCL_PIN            22
#define I2C_CLOCK_HZ           100000UL  // 100 kHz Standard Mode (rock-solid on shared Hiwonder + IMU + ToF bus)

// --- Hiwonder 4-Channel SA8870C Motor Driver Registers ---
#define HIWONDER_I2C_ADDR            0x34
#define HIWONDER_ADC_BAT_ADDR        0
#define HIWONDER_MOTOR_TYPE_ADDR     20  // 1-byte register! (Do NOT write 4 bytes here — reg 21 is polarity!)
#define HIWONDER_ENC_POLARITY_ADDR   21  // 1-byte register (0 = normal, 1 = inverted)
#define HIWONDER_FIXED_SPEED_ADDR    51
#define HIWONDER_ENCODER_ADDR        60
#define HIWONDER_MOTOR_TYPE_JGB      3
#define HIWONDER_ENC_POLARITY_VAL    0

// --- 4WD Skid-Steer Motor Channel Mapping (0=M1, 1=M2, 2=M3, 3=M4) ---
// All 4 GA25-370 motors are independently driven (left pair = FL & RL, right pair = FR & RR).
// Verify channel indices and signs on the bench with all 4 wheels lifted off the ground!
#define FL_MOTOR_IDX           0   // M1 -> Front-Left
#define FR_MOTOR_IDX           1   // M2 -> Front-Right
#define RR_MOTOR_IDX           2   // M3 -> Rear-Right
#define RL_MOTOR_IDX           3   // M4 -> Rear-Left

// Motor command & encoder polarity so that +v_mps drives FORWARD (+X)
// and +w_radps turns COUNTER-CLOCKWISE (+Z, ROS REP-103: vR > vL).
#define FL_MOTOR_SIGN          (+1)
#define RL_MOTOR_SIGN          (+1)
#define FR_MOTOR_SIGN          (+1)
#define RR_MOTOR_SIGN          (+1)

#define FL_ENC_SIGN            (+1)
#define RL_ENC_SIGN            (+1)
#define FR_ENC_SIGN            (+1)
#define RR_ENC_SIGN            (+1)

// --- Robot Kinematics & Encoder Geometry (match robot_physical_parameters.yaml) ---
#define WHEEL_RADIUS_M         0.0420f   // 84.0 mm loaded effective OD (85.0 mm unloaded CAD)
#define WHEEL_SEPARATION_M     0.2570f   // 4WD track width (with 30 mm couplers)
#define WHEELBASE_M            0.1800f   // 4WD front-to-rear axle distance
#define ENCODER_PPR            1500.0f   // GA25-370 1:34 quadrature ticks/wheel rev (~1496-1500)
#define MAX_REALISTIC_WHEEL_MPS 1.50f    // Glitch rejection cap (> 1.10 m/s no-load)

// --- GA25-370 (12V, 250 RPM, 1:34) Speed Scaling & Outer Velocity Trim PI ---
#define MOTOR_NO_LOAD_RPM      250.0f
#define HIWONDER_CMD_PER_RPM   0.25f
#define HIWONDER_MAX_CMD       100       // Safety cap (max hardware is 127)
#define MAX_CMD_LINEAR_MPS     1.05f     // GA25-370 loaded peak cap (no-load ceiling = 1.10 m/s)
#define MAX_CMD_ANGULAR_RADPS  3.50f     // Clamp incoming angular velocity [rad/s]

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
// 0 = VL53L0X (Pololu VL53L0X library — calibrated in tof_calib.yaml)
// 1 = VL53L1X (Pololu VL53L1X library — supports Long Mode + 8x8 SPAD ROI)
#define USE_VL53L1X            0
#define TOF_LONG_RANGE_MODE    1         // VL53L0X Long Range (0.1 MCPS, VCSEL 18/14 -> ~1.2-1.5 m indoors)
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
