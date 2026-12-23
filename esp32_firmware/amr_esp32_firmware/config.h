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
#define HIWONDER_FIXED_PWM_ADDR      31  // 0x1F: Direct signed PWM [-100..+100] (zero internal PID lag!)
#define HIWONDER_FIXED_SPEED_ADDR    51  // 0x33: Legacy internal STM32 PID (450-640 ms turn lag)
#define HIWONDER_ENCODER_ADDR        60
#define HIWONDER_MOTOR_TYPE_JGB      3
#define HIWONDER_ENC_POLARITY_VAL    0

// Set to 0 for full-power Hiwonder speed register (0x33) with ESP32 50 Hz gyro-lead inner loop.
// (Hardware bench test confirmed 0x1F direct PWM on this board saturates/rejects commands > 50.)
#define USE_HIWONDER_DIRECT_PWM      0
#define HIWONDER_MAX_PWM             100 // Max direct PWM duty magnitude [-100..+100]

// --- 4WD Skid-Steer Motor Channel Mapping (0=M1, 1=M2, 2=M3, 3=M4) ---
// Confirmed final hardware configuration (front = camera-facing direction):
//   M1 (idx 0) = Rear Left  (RL)
//   M2 (idx 1) = Rear Right (RR)
//   M3 (idx 2) = Front Left (FL)
//   M4 (idx 3) = Front Right (FR)
//   LEFT  motors: M1 (RL) and M3 (FL)
//   RIGHT motors: M2 (RR) and M4 (FR)
//   FRONT motors: M3 (FL) and M4 (FR)
//   REAR  motors: M1 (RL) and M2 (RR)
#define RL_MOTOR_IDX           0   // M1 -> Rear-Left
#define RR_MOTOR_IDX           1   // M2 -> Rear-Right
#define FL_MOTOR_IDX           2   // M3 -> Front-Left
#define FR_MOTOR_IDX           3   // M4 -> Front-Right

// Motor command & encoder polarity so that +v_mps drives FORWARD (+X),
// +w_radps turns COUNTER-CLOCKWISE (+Z, ROS REP-103: vR > vL), and
// positive normalized wheel velocity means FORWARD rolling.
// NOTE: Verify each channel independently with all 4 wheels lifted before ground tests!
#define RL_MOTOR_SIGN          (+1)   // M1 (Rear-Left)
#define RR_MOTOR_SIGN          (+1)   // M2 (Rear-Right)
#define FL_MOTOR_SIGN          (+1)   // M3 (Front-Left)
#define FR_MOTOR_SIGN          (+1)   // M4 (Front-Right)

#define RL_ENC_SIGN            (+1)   // M1 (Rear-Left)
#define RR_ENC_SIGN            (+1)   // M2 (Rear-Right)
#define FL_ENC_SIGN            (+1)   // M3 (Front-Left)
#define FR_ENC_SIGN            (+1)   // M4 (Front-Right)

// --- Robot Kinematics & Encoder Geometry (match robot_physical_parameters.yaml / encoder_calib.yaml) ---
// NOTE on WHEEL_RADIUS_M (0.04157 m) vs. encoder_calib.yaml (r_L=0.042322 m, r_R=0.042342 m):
//   No double calibration occurs! ESP32 transmits raw polarity-normalized encoder ticks in TEL, and
//   ROS 2 esp32_bridge_node integrates /wheel/odom_unfiltered directly from raw ticks using
//   encoder_calib.yaml (validated to -1 cm over 8.0 m). WHEEL_RADIUS_M here is paired strictly
//   with HIWONDER_CMD_PER_RPM (0.228) for internal wheel speed feedforward/trim; both are kept
//   together to preserve the hardware-validated motor speed scaling.
#define WHEEL_RADIUS_M         0.04157f  // Paired with HIWONDER_CMD_PER_RPM=0.228 (ROS odom uses raw ticks + encoder_calib.yaml)
#define WHEEL_SEPARATION_M     0.2570f   // Nominal 4WD geometric track width (with 30 mm couplers)
#define EFFECTIVE_TRACK_WIDTH_M 0.4289f  // Calibrated 4WD rolling effective track width (rolling arc vs calibrated IMU)
#define WHEELBASE_M            0.1800f   // 4WD front-to-rear axle distance
#define ENCODER_PPR            1500.0f   // GA25-370 1:34 quadrature ticks/wheel rev (~1496-1500)
#define MAX_REALISTIC_WHEEL_MPS 1.50f    // Glitch rejection cap (> 1.10 m/s no-load)

// --- GA25-370 (12V, 250 RPM, 1:34) Speed Scaling & Per-Wheel Velocity Trim PI ---
#define MOTOR_NO_LOAD_RPM      250.0f
#define HIWONDER_CMD_PER_RPM   0.228f    // Calibrated for loaded floor cruise (removes -12% speed sag under 3.55 kg load)
#define HIWONDER_MAX_CMD       75        // Proven Run #2-#4 safe ceiling (140 ms turn-in, full torque headroom)
#define MAX_CMD_LINEAR_MPS     1.05f     // GA25-370 loaded peak cap (no-load ceiling = 1.10 m/s)
#define MAX_CMD_ANGULAR_RADPS  3.50f     // Clamp incoming angular velocity [rad/s]
#define MAX_WHEEL_ACCEL_MPS2   8.00f     // Crisp wheel target slew guard [m/s^2] (control_node slews v & w)
#define ZERO_VEL_DEADBAND_MPS  0.002f    // Clean zero-velocity snap after stopping [m/s]

// --- Safe Bounded Individual Motor Diagnostic Test (MTEST) Limits ---
#define MTEST_MAX_CMD          30        // Max low-speed Hiwonder command magnitude for single-motor tests
#define MTEST_MAX_DURATION_MS  1500UL    // Max single pulse duration [ms] before automatic hard brake

#define USE_WHEEL_PI_TRIM      1
#define WHEEL_KP               22.0f     // [cmd units / (m/s)] crisp P-only wheel load compensation (zero windup)
#define WHEEL_KI               0.0f      // P-only (avoids double-integrator windup with Hiwonder internal PID)
#define WHEEL_I_CLAMP          0.0f
#define RPM_EMA_ALPHA          0.40f     // Light smoothing on reported wheel velocity

// --- 50 Hz MPU6050 Gyro-Rate + Command-Lead Inner Loop (cancels Hiwonder 0x33 450-640 ms yaw lag) ---
#define USE_GYRO_YAW_INNER_LOOP 1
#define GYRO_YAW_KP            0.50f     // Safe 9+ dB gain-margin gyro yaw-rate feedback [rad/s per rad/s]
#define GYRO_CMD_LEAD_S        0.15f     // Pure feedforward lead on dw_cmd/dt [s] (140 ms turn-in from Run #3)
#define GYRO_CMD_LEAD_MAX      1.20f     // Strong initial turn-in punch without saturating Hiwonder
#define GYRO_Z_BIAS_INIT       (-0.060f) // Initial raw gz bias [rad/s] from imu_calib.yaml (auto-refined at rest)

// --- In-Place Turn (|v_cmd| < 0.05 m/s) Anti-Scrub Boost (leaves rolling Task 1/2 untouched) ---
#define INPLACE_V_THRESH_MPS     0.05f   // Activate in-place boost only when linear velocity cmd ~ 0
#define INPLACE_GYRO_YAW_KP      0.90f   // Stronger gyro P gain to overcome 4WD static lateral scrub
#define INPLACE_GYRO_YAW_KI      2.50f   // Bounded gyro integral [rad/s per rad] to hold target w_cmd
#define INPLACE_GYRO_YAW_I_MAX   3.00f   // Anti-windup clamp on gyro integral [rad/s]
#define INPLACE_MAX_W_EFF        5.50f   // Allow boosted w_eff during pure in-place turns [rad/s]
#define INPLACE_MAX_DV_MPS       1.08f   // Full 250 RPM wheel differential ceiling during in-place turn
#define INPLACE_WHEEL_KP         45.0f   // Stronger per-wheel anti-stall trim on heavily-loaded wheels
#define INPLACE_HIWONDER_MAX_CMD 100     // Full Hiwonder 0x33 torque headroom during in-place turns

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
#define TOF_STALE_TIMEOUT_MS   200UL     // Fallback to TOF_INVALID_MM (NaN in ROS) if no fresh ToF sample [ms]
#define TOF_MAX_VALID_MM       4000U
#define TOF_INVALID_MM         0U        // Invalid/failed/stale sensor sentinel (mapped to NaN in ROS)
#define TOF_CLEAR_MM           8191U     // Genuine VL53L0X out-of-range clear sentinel (mapped to +inf in ROS)

// Optional XSHUT pins reserved for future multi-ToF expansion (unused = -1)
#define TOF_XSHUT_PIN          (-1)

// Optional physical E-Stop switch input (active-LOW to GND with INPUT_PULLUP).
// Set to a free GPIO (e.g., 32 or 33) when wired; -1 disables hardware E-Stop pin.
#define ESTOP_HW_PIN           (-1)
