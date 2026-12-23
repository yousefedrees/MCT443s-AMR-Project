// ============================================================================
// MCT443s Autonomous Mobile Robot — ESP32 Low-Level Firmware (ROS 2 Serial)
// ============================================================================
// Target Board:   ESP32 DevKit (Arduino IDE)
// Libraries:
//   - Wire (built-in)
//   - Adafruit MPU6050 + Adafruit Unified Sensor
//   - Pololu VL53L0X  (if USE_VL53L1X == 0 in config.h)
//   - Pololu VL53L1X  (if USE_VL53L1X == 1 in config.h)
//
// Serial Protocol (230400 baud, newline-terminated, 2-hex-digit XOR checksum):
//   RX (RPi 4 -> ESP32 @ 50 Hz):
//     CMD,<v_mps>,<w_radps>,<estop_flag>*<XX>\n
//     MTEST,<ch_1_to_4>,<cmd_int>,<duration_ms>,<apply_sign>*<XX>\n   (bounded low-speed bench test)
//
//   TX (ESP32 -> RPi 4 @ 50 Hz):
//     TEL,<t_ms>,<vL>,<vR>,<ticksL>,<ticksR>,<yaw>,<gz>,<ax>,<tof_mm>,<ay>,<az>,<gx>,<gy>,<tM1>,<tM2>,<tM3>,<tM4>,<vM1>,<vM2>,<vM3>,<vM4>*<XX>\n
//     (First 9 numeric fields match the frozen README contract; fields 10-13 add full 6-DOF IMU;
//      fields 14-21 add per-channel normalized encoder ticks and wheel velocities for M1=RL, M2=RR, M3=FL, M4=FR.)
//
// Confirmed Final Hardware Channel Mapping (front = camera-facing direction):
//   M1 (idx 0) = Rear Left  (RL) | M2 (idx 1) = Rear Right (RR)
//   M3 (idx 2) = Front Left (FL) | M4 (idx 3) = Front Right (FR)
//   LEFT = M1 & M3 | RIGHT = M2 & M4 | FRONT = M3 & M4 | REAR = M1 & M2
//
// Safety:
//   - 300 ms command watchdog -> hard brake (all motors = 0).
//   - Software E-Stop (estop_flag != 0) or optional hardware E-Stop pin -> hard brake.
//   - Raw uncalibrated IMU values transmitted so ROS 2 calibration nodes &
//     esp32_bridge_node apply imu_calib.yaml cleanly without double offsets.
// ============================================================================

#include <Wire.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>

#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

#include "config.h"

static_assert(RL_MOTOR_IDX >= 0 && RL_MOTOR_IDX < 4, "RL_MOTOR_IDX out of range");
static_assert(RR_MOTOR_IDX >= 0 && RR_MOTOR_IDX < 4, "RR_MOTOR_IDX out of range");
static_assert(FL_MOTOR_IDX >= 0 && FL_MOTOR_IDX < 4, "FL_MOTOR_IDX out of range");
static_assert(FR_MOTOR_IDX >= 0 && FR_MOTOR_IDX < 4, "FR_MOTOR_IDX out of range");
static_assert(
  RL_MOTOR_IDX != RR_MOTOR_IDX && RL_MOTOR_IDX != FL_MOTOR_IDX && RL_MOTOR_IDX != FR_MOTOR_IDX &&
  RR_MOTOR_IDX != FL_MOTOR_IDX && RR_MOTOR_IDX != FR_MOTOR_IDX && FL_MOTOR_IDX != FR_MOTOR_IDX,
  "Motor channel indices must be distinct"
);

#if USE_VL53L1X
  #include <VL53L1X.h>
  static VL53L1X tof_sensor;
#else
  #include <VL53L0X.h>
  static VL53L0X tof_sensor;
#endif

static Adafruit_MPU6050 mpu;

// --- Sensor availability flags ---
static bool g_imu_ok = false;
static bool g_tof_ok = false;
static bool g_driver_ok = false;

// --- Commanded motion state ---
static float g_cmd_v_mps = 0.0f;
static float g_cmd_w_radps = 0.0f;
static bool  g_sw_estop = false;
static uint32_t g_last_cmd_ms = 0;

// --- Bounded single-motor bench test state (MTEST) ---
static bool     g_mtest_active = false;
static int      g_mtest_ch = 0;            // 1..4 (M1..M4)
static int      g_mtest_cmd = 0;           // Clamped to [-MTEST_MAX_CMD, +MTEST_MAX_CMD]
static bool     g_mtest_apply_sign = true;
static uint32_t g_mtest_until_ms = 0;

// --- Encoder & wheel velocity state (channel order: 0=M1/RL, 1=M2/RR, 2=M3/FL, 3=M4/FR) ---
static bool    g_enc_initialized = false;
static int32_t g_prev_raw_ticks[4] = {0, 0, 0, 0};
static int32_t g_ticks_m[4] = {0, 0, 0, 0};          // Polarity-normalized cumulative ticks
static float   g_v_m_mps[4] = {0.0f, 0.0f, 0.0f, 0.0f};
static uint8_t g_zero_tick_streak[4] = {0, 0, 0, 0};
static int32_t g_ticks_left = 0;
static int32_t g_ticks_right = 0;
static float   g_v_left_mps = 0.0f;
static float   g_v_right_mps = 0.0f;

// --- Per-wheel outer velocity PI trim & slew state (channel order: M1..M4) ---
static float g_pi_i_m[4] = {0.0f, 0.0f, 0.0f, 0.0f};
static float g_slew_target_m[4] = {0.0f, 0.0f, 0.0f, 0.0f};

// --- 50 Hz MPU6050 Gyro-Rate + Command-Lead inner-loop state ---
static float g_prev_cmd_w = 0.0f;
static float g_cmd_w_dot_filt = 0.0f;
static float g_gyro_yaw_i = 0.0f;
static float g_gz_bias = GYRO_Z_BIAS_INIT;
static uint16_t g_rest_ticks = 0;

// --- IMU raw + integrated yaw state ---
static float g_ax = 0.0f, g_ay = 0.0f, g_az = 9.80665f;
static float g_gx = 0.0f, g_gy = 0.0f, g_gz = 0.0f;
static float g_yaw_rad = 0.0f;

// --- ToF state (fail-safe default: TOF_INVALID_MM -> NaN in ROS until sensor proves healthy) ---
static uint16_t g_tof_mm = TOF_INVALID_MM;
static uint32_t g_last_tof_ms = 0;
static uint32_t g_last_tof_valid_ms = 0;

// --- Loop timing ---
static uint32_t g_last_loop_us = 0;

// --- Non-blocking serial line buffer ---
static char   g_rx_buf[128];
static size_t g_rx_len = 0;

// ============================================================================
// Utility: NMEA-style XOR checksum
// ============================================================================
static uint8_t computeXorChecksum(const char* data, size_t len) {
  uint8_t chk = 0;
  for (size_t i = 0; i < len; ++i) {
    chk ^= static_cast<uint8_t>(data[i]);
  }
  return chk;
}

static bool parseHexByte(const char* s, uint8_t& out) {
  if (!s || !s[0] || !s[1]) return false;
  auto hexVal = [](char c) -> int {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return 10 + (c - 'A');
    if (c >= 'a' && c <= 'f') return 10 + (c - 'a');
    return -1;
  };
  int hi = hexVal(s[0]);
  int lo = hexVal(s[1]);
  if (hi < 0 || lo < 0) return false;
  out = static_cast<uint8_t>((hi << 4) | lo);
  return true;
}

static float wrapAngle(float a) {
  while (a >  M_PI) a -= 2.0f * static_cast<float>(M_PI);
  while (a < -M_PI) a += 2.0f * static_cast<float>(M_PI);
  return a;
}

// ============================================================================
// Hiwonder 4-Channel SA8870C I2C Motor Driver (0x34)
// ============================================================================
static bool initHiwonderDriver() {
  // Register 20 (MOTOR_TYPE) is a SINGLE byte — writing 4 bytes would overflow into
  // register 21 (MOTOR_ENCODER_POLARITY) and break the Hiwonder internal PID controller!
  for (int attempt = 0; attempt < 5; ++attempt) {
    Wire.beginTransmission(HIWONDER_I2C_ADDR);
    Wire.write(HIWONDER_MOTOR_TYPE_ADDR);
    Wire.write(static_cast<uint8_t>(HIWONDER_MOTOR_TYPE_JGB));
    if (Wire.endTransmission() != 0) {
      delay(40);
      continue;
    }
    delay(25);

    // Register 21 (MOTOR_ENCODER_POLARITY) is a SINGLE byte (0 = normal, 1 = inverted)
    Wire.beginTransmission(HIWONDER_I2C_ADDR);
    Wire.write(HIWONDER_ENC_POLARITY_ADDR);
    Wire.write(static_cast<uint8_t>(HIWONDER_ENC_POLARITY_VAL));
    if (Wire.endTransmission() != 0) {
      delay(40);
      continue;
    }
    delay(25);

    // Start with all 4 channels stopped in the active control register ONLY
    // (Writing 0x33 FIXED_SPEED activates Hiwonder's internal 0-RPM PID which fights 0x1F direct PWM!)
    Wire.beginTransmission(HIWONDER_I2C_ADDR);
#if USE_HIWONDER_DIRECT_PWM
    Wire.write(HIWONDER_FIXED_PWM_ADDR);
#else
    Wire.write(HIWONDER_FIXED_SPEED_ADDR);
#endif
    for (int i = 0; i < 4; ++i) {
      Wire.write(static_cast<uint8_t>(0));
    }
    if (Wire.endTransmission() == 0) {
      return true;
    }
    delay(40);
  }
  return false;
}

static int motorSignForChannel(int ch_idx) {
  if (ch_idx == RL_MOTOR_IDX) return RL_MOTOR_SIGN;
  if (ch_idx == RR_MOTOR_IDX) return RR_MOTOR_SIGN;
  if (ch_idx == FL_MOTOR_IDX) return FL_MOTOR_SIGN;
  if (ch_idx == FR_MOTOR_IDX) return FR_MOTOR_SIGN;
  return 0;
}

static int encSignForChannel(int ch_idx) {
  if (ch_idx == RL_MOTOR_IDX) return RL_ENC_SIGN;
  if (ch_idx == RR_MOTOR_IDX) return RR_ENC_SIGN;
  if (ch_idx == FL_MOTOR_IDX) return FL_ENC_SIGN;
  if (ch_idx == FR_MOTOR_IDX) return FR_ENC_SIGN;
  return 0;
}

static uint16_t readBatteryMv() {
  if (!g_driver_ok) return 0;
  Wire.beginTransmission(HIWONDER_I2C_ADDR);
  Wire.write(HIWONDER_ADC_BAT_ADDR);
  if (Wire.endTransmission(false) != 0) return 0;
  if (Wire.requestFrom(static_cast<uint8_t>(HIWONDER_I2C_ADDR), static_cast<uint8_t>(2)) != 2) return 0;
  uint16_t lo = Wire.read();
  uint16_t hi = Wire.read();
  return static_cast<uint16_t>(lo | (hi << 8));
}

static void sendRawChannelCommands(const int8_t m[4]) {
  if (!g_driver_ok) return;
  Wire.beginTransmission(HIWONDER_I2C_ADDR);
#if USE_HIWONDER_DIRECT_PWM
  Wire.write(HIWONDER_FIXED_PWM_ADDR);
#else
  Wire.write(HIWONDER_FIXED_SPEED_ADDR);
#endif
  for (int i = 0; i < 4; ++i) {
    Wire.write(static_cast<uint8_t>(m[i]));
  }
  Wire.endTransmission();
}

static void hardStopMotors() {
  g_mtest_active = false;
  for (int i = 0; i < 4; ++i) {
    g_pi_i_m[i] = 0.0f;
    g_slew_target_m[i] = 0.0f;
  }
  g_prev_cmd_w = 0.0f;
  g_cmd_w_dot_filt = 0.0f;
  g_gyro_yaw_i = 0.0f;
  const int8_t zeros[4] = {0, 0, 0, 0};
  sendRawChannelCommands(zeros);
}

static void updateEncoders(float dt_s) {
  if (!g_driver_ok || dt_s < 0.005f) return;

  Wire.beginTransmission(HIWONDER_I2C_ADDR);
  Wire.write(HIWONDER_ENCODER_ADDR);
  if (Wire.endTransmission(false) != 0) {
    return;
  }

  uint8_t got = Wire.requestFrom(static_cast<uint8_t>(HIWONDER_I2C_ADDR), static_cast<uint8_t>(16));
  if (got != 16) return;

  int32_t cur[4];
  for (int i = 0; i < 4; ++i) {
    uint32_t b0 = Wire.read();
    uint32_t b1 = Wire.read();
    uint32_t b2 = Wire.read();
    uint32_t b3 = Wire.read();
    cur[i] = static_cast<int32_t>(b0 | (b1 << 8) | (b2 << 16) | (b3 << 24));
  }

  if (!g_enc_initialized) {
    for (int i = 0; i < 4; ++i) {
      g_prev_raw_ticks[i] = cur[i];
      g_ticks_m[i] = cur[i] * encSignForChannel(i);
      g_v_m_mps[i] = 0.0f;
      g_zero_tick_streak[i] = 0;
    }
    // Left = M1 (RL) + M3 (FL); Right = M2 (RR) + M4 (FR)
    g_ticks_left = static_cast<int32_t>(
      (static_cast<int64_t>(g_ticks_m[RL_MOTOR_IDX]) + static_cast<int64_t>(g_ticks_m[FL_MOTOR_IDX])) / 2
    );
    g_ticks_right = static_cast<int32_t>(
      (static_cast<int64_t>(g_ticks_m[RR_MOTOR_IDX]) + static_cast<int64_t>(g_ticks_m[FR_MOTOR_IDX])) / 2
    );
    g_enc_initialized = true;
    return;
  }

  const float m_per_tick = (2.0f * static_cast<float>(M_PI) * WHEEL_RADIUS_M) / ENCODER_PPR;
  for (int i = 0; i < 4; ++i) {
    int sign = encSignForChannel(i);
    int32_t d_i = (cur[i] - g_prev_raw_ticks[i]) * sign;
    // Reject Hiwonder STM32 non-atomic 32-bit I2C torn reads (e.g., +/-65536 tick glitches)
    // WITHOUT corrupting g_prev_raw_ticks[i] or g_ticks_m[i]! Allow legitimate Hiwonder
    // ~100 ms batched encoder updates (up to 800 ticks/frame) while catching 16-bit halfword tears.
    if (labs(static_cast<long>(d_i)) <= 800L) {
      g_prev_raw_ticks[i] = cur[i];
      g_ticks_m[i] = cur[i] * sign;
      float raw_v = constrain((static_cast<float>(d_i) * m_per_tick) / dt_s,
                              -MAX_REALISTIC_WHEEL_MPS, MAX_REALISTIC_WHEEL_MPS);
      if (d_i == 0) {
        if (g_zero_tick_streak[i] < 255) g_zero_tick_streak[i]++;
        if (g_zero_tick_streak[i] >= 2) {
          g_v_m_mps[i] = 0.0f;
        } else {
          g_v_m_mps[i] *= (1.0f - RPM_EMA_ALPHA);
          if (fabsf(g_v_m_mps[i]) < ZERO_VEL_DEADBAND_MPS) g_v_m_mps[i] = 0.0f;
        }
      } else {
        g_zero_tick_streak[i] = 0;
        g_v_m_mps[i] = RPM_EMA_ALPHA * raw_v + (1.0f - RPM_EMA_ALPHA) * g_v_m_mps[i];
      }
    }
  }

  // Forward kinematics side grouping:
  //   v_left  = (v_m1 + v_m3) / 2.0  (RL + FL)
  //   v_right = (v_m2 + v_m4) / 2.0  (RR + FR)
  g_v_left_mps  = 0.5f * (g_v_m_mps[RL_MOTOR_IDX] + g_v_m_mps[FL_MOTOR_IDX]);
  g_v_right_mps = 0.5f * (g_v_m_mps[RR_MOTOR_IDX] + g_v_m_mps[FR_MOTOR_IDX]);
  g_ticks_left = static_cast<int32_t>(
    (static_cast<int64_t>(g_ticks_m[RL_MOTOR_IDX]) + static_cast<int64_t>(g_ticks_m[FL_MOTOR_IDX])) / 2
  );
  g_ticks_right = static_cast<int32_t>(
    (static_cast<int64_t>(g_ticks_m[RR_MOTOR_IDX]) + static_cast<int64_t>(g_ticks_m[FR_MOTOR_IDX])) / 2
  );
}

// ============================================================================
// MPU6050 IMU (I2C 0x68)
// ============================================================================
static bool initImu() {
  if (!mpu.begin(MPU6050_I2C_ADDR, &Wire)) {
    return false;
  }
  mpu.setAccelerometerRange(MPU6050_RANGE_4_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
  return true;
}

static void updateImu(float dt_s) {
  if (!g_imu_ok) return;
  sensors_event_t a, g, temp;
  if (!mpu.getEvent(&a, &g, &temp)) return;

  // Raw SI units (m/s^2 and rad/s) aligned to REP-103 via config.h signs
  g_ax = a.acceleration.x * IMU_SIGN_X;
  g_ay = a.acceleration.y * IMU_SIGN_Y;
  g_az = a.acceleration.z * IMU_SIGN_Z;

  g_gx = g.gyro.x * IMU_SIGN_X;
  g_gy = g.gyro.y * IMU_SIGN_Y;
  g_gz = g.gyro.z * IMU_SIGN_Z;

  // Lightweight yaw estimate for telemetry diagnostics (EKF fuses gz directly)
  g_yaw_rad = wrapAngle(g_yaw_rad + g_gz * dt_s);
}

// ============================================================================
// ToF Sensor (VL53L0X or VL53L1X on I2C 0x29) — Non-blocking Continuous Mode
// ============================================================================
static void i2cBusRecover(int sda_pin, int scl_pin) {
  // Clock out any stuck I2C slave (e.g., VL53L0X interrupted mid-frame by ESP32 reset)
  pinMode(sda_pin, INPUT_PULLUP);
  pinMode(scl_pin, OUTPUT);
  for (int i = 0; i < 10; ++i) {
    digitalWrite(scl_pin, LOW);
    delayMicroseconds(10);
    digitalWrite(scl_pin, HIGH);
    delayMicroseconds(10);
  }
  pinMode(scl_pin, INPUT_PULLUP);
  delay(5);
}

static bool initToF() {
#if TOF_XSHUT_PIN >= 0
  pinMode(TOF_XSHUT_PIN, OUTPUT);
  digitalWrite(TOF_XSHUT_PIN, HIGH);
  delay(10);
#endif

  // Pololu VL53L0X::init() runs internal SPAD & ref calibration (~80-150 ms);
  // keep timeout generous (500 ms) during init, then tighten to 50 ms for runtime.
  tof_sensor.setTimeout(500);
#if USE_VL53L1X
  if (!tof_sensor.init()) return false;
  tof_sensor.setDistanceMode(VL53L1X::Long);
  tof_sensor.setMeasurementTimingBudget(TOF_TIMING_BUDGET_US);
  // Narrowed 8x8 SPAD ROI (~15-18 deg cone) to stay inside 40 cm lane
  tof_sensor.setROISize(8, 8);
  tof_sensor.setROICenter(199);
  tof_sensor.startContinuous(TOF_INTER_MEAS_MS);
#else
  if (!tof_sensor.init()) return false;
#if TOF_LONG_RANGE_MODE
  // Pololu VL53L0X Long Range recipe: extends indoor usable range to ~1.5-2.0 m
  // so obstacle_node's 0.60 m detect / 0.80 m clear thresholds operate cleanly.
  tof_sensor.setSignalRateLimit(0.1f);
  tof_sensor.setVcselPulsePeriod(VL53L0X::VcselPeriodPreRange, 18);
  tof_sensor.setVcselPulsePeriod(VL53L0X::VcselPeriodFinalRange, 14);
#endif
  tof_sensor.setMeasurementTimingBudget(TOF_TIMING_BUDGET_US);
  // Back-to-back continuous mode (period=0 avoids timed inter-measurement stalls)
  tof_sensor.startContinuous();
#endif
  tof_sensor.setTimeout(50);
  g_last_tof_valid_ms = millis();
  return true;
}

static void updateToF() {
  if (!g_tof_ok) {
    g_tof_mm = TOF_INVALID_MM;
    return;
  }
  uint32_t now_ms = millis();
  if (now_ms - g_last_tof_ms < TOF_READ_INTERVAL_MS) return;
  g_last_tof_ms = now_ms;

#if USE_VL53L1X
  if (!tof_sensor.dataReady()) {
    if (now_ms - g_last_tof_valid_ms > TOF_STALE_TIMEOUT_MS) {
      g_tof_mm = TOF_INVALID_MM;
    }
    if (now_ms - g_last_tof_valid_ms > 1000UL) {
      g_tof_ok = false;
    }
    return;
  }
  uint16_t mm = tof_sensor.read(false);
  if (tof_sensor.timeoutOccurred()) {
    g_tof_mm = TOF_INVALID_MM;
    return;
  }
  g_last_tof_valid_ms = now_ms;
  if (tof_sensor.ranging_data.range_status != VL53L1X::RangeValid || mm == 0) {
    g_tof_mm = TOF_INVALID_MM;
  } else if (mm > TOF_MAX_VALID_MM) {
    g_tof_mm = TOF_CLEAR_MM;
  } else {
    g_tof_mm = mm;
  }
#else
  // Truly non-blocking readiness check: NEVER block the 50 Hz motor/IMU loop waiting on ToF.
  // Fail-safe: stale or I2C-faulted ToF reports TOF_INVALID_MM (NaN in ROS), NEVER TOF_CLEAR_MM!
  uint8_t irq = tof_sensor.readReg(VL53L0X::RESULT_INTERRUPT_STATUS);
  if (tof_sensor.last_status != 0 || (irq & 0x07) == 0) {
    if (now_ms - g_last_tof_valid_ms > TOF_STALE_TIMEOUT_MS) {
      g_tof_mm = TOF_INVALID_MM;
    }
    if (now_ms - g_last_tof_valid_ms > 1000UL) {
      g_tof_ok = false;
    }
    return;
  }

  uint8_t status_byte = tof_sensor.readReg(VL53L0X::RESULT_RANGE_STATUS);
  uint8_t range_status = (status_byte & 0x78) >> 3;
  uint16_t mm = tof_sensor.readReg16Bit(VL53L0X::RESULT_RANGE_STATUS + 10);
  tof_sensor.writeReg(VL53L0X::SYSTEM_INTERRUPT_CLEAR, 0x01);
  if (tof_sensor.last_status != 0) {
    if (now_ms - g_last_tof_valid_ms > TOF_STALE_TIMEOUT_MS) {
      g_tof_mm = TOF_INVALID_MM;
    }
    return;
  }

  g_last_tof_valid_ms = now_ms;
  // VL53L0X range_status (RESULT_RANGE_STATUS[6:3]):
  //   11 = RangeValid (genuine obstacle return)
  //    5 = MinRangeFail (can occur when obstacle is < 35 mm from sensor)
  //  1/2/4/6/7/8/9 = Sigma/Signal/Phase fail (open-space ambient noise in Long Range mode)
  // Filter non-valid open-space phase/signal-fail frames to TOF_CLEAR_MM (+inf in ROS)
  // so they never emit aliased 160-450 mm phantom obstacles!
  bool valid_target = (range_status == 11) || (range_status == 5 && mm > 0 && mm < 50);
  if (!valid_target) {
    g_tof_mm = TOF_CLEAR_MM;
  } else if (mm == 0) {
    g_tof_mm = TOF_INVALID_MM;
  } else if (mm >= 8000 || mm > TOF_MAX_VALID_MM) {
    g_tof_mm = TOF_CLEAR_MM;
  } else {
    g_tof_mm = mm;
  }
#endif
}

// ============================================================================
// Differential-Drive Motor Controller (v_mps, w_radps -> Hiwonder commands)
// ============================================================================
static int8_t wheelMpsToHiwonderCmd(
  float target_mps,
  float meas_mps,
  float& i_acc,
  float dt_s,
  int sign,
  float wheel_kp,
  int max_cmd
) {
  if (fabsf(target_mps) < 0.005f) {
    i_acc = 0.0f;
    return 0;
  }

  const float circum_m = 2.0f * static_cast<float>(M_PI) * WHEEL_RADIUS_M;
  float target_rpm = (target_mps / circum_m) * 60.0f;
  float cmd_f = target_rpm * HIWONDER_CMD_PER_RPM;

#if USE_WHEEL_PI_TRIM
  float err = target_mps - meas_mps;
  i_acc = constrain(i_acc + err * dt_s * WHEEL_KI, -WHEEL_I_CLAMP, WHEEL_I_CLAMP);
  cmd_f += (wheel_kp * err) + i_acc;
#else
  (void)meas_mps;
  (void)i_acc;
  (void)dt_s;
  (void)wheel_kp;
#endif

  cmd_f *= static_cast<float>(sign);
  int cmd_i = static_cast<int>(lroundf(cmd_f));
  cmd_i = constrain(cmd_i, -max_cmd, max_cmd);
  return static_cast<int8_t>(cmd_i);
}

static bool isHardwareEstopActive() {
#if ESTOP_HW_PIN >= 0
  return (digitalRead(ESTOP_HW_PIN) == LOW);
#else
  return false;
#endif
}

static void updateMotorControl(float dt_s) {
  uint32_t now_ms = millis();
  bool watchdog_tripped = (now_ms - g_last_cmd_ms) > CMD_WATCHDOG_MS;

  // Refine internal gyro Z bias only while completely stationary (never alters raw TEL g_gz)
  bool wheels_at_rest = (fabsf(g_v_left_mps) < 0.003f && fabsf(g_v_right_mps) < 0.003f);
  bool cmd_zero = (watchdog_tripped || g_sw_estop || isHardwareEstopActive() ||
                   (!g_mtest_active && fabsf(g_cmd_v_mps) < 0.005f && fabsf(g_cmd_w_radps) < 0.005f));
  if (cmd_zero && wheels_at_rest) {
    if (g_rest_ticks < 1000) g_rest_ticks++;
    if (g_rest_ticks >= 15 && g_imu_ok && fabsf(g_gz) < 0.25f) {
      g_gz_bias = 0.96f * g_gz_bias + 0.04f * g_gz;
    }
  } else {
    g_rest_ticks = 0;
  }

  if (watchdog_tripped || g_sw_estop || isHardwareEstopActive()) {
    g_cmd_v_mps = 0.0f;
    g_cmd_w_radps = 0.0f;
    hardStopMotors();
    return;
  }

  // Bounded individual motor bench test (MTEST): open-loop low-speed pulse on 1 channel only
  if (g_mtest_active) {
    if (static_cast<int32_t>(now_ms - g_mtest_until_ms) >= 0) {
      hardStopMotors();
      return;
    }
    int8_t m[4] = {0, 0, 0, 0};
    int ch_idx = g_mtest_ch - 1;
    if (ch_idx >= 0 && ch_idx < 4) {
      int signed_cmd = g_mtest_apply_sign ? (g_mtest_cmd * motorSignForChannel(ch_idx)) : g_mtest_cmd;
      m[ch_idx] = static_cast<int8_t>(constrain(signed_cmd, -MTEST_MAX_CMD, MTEST_MAX_CMD));
    }
    for (int i = 0; i < 4; ++i) {
      g_pi_i_m[i] = 0.0f;
      g_slew_target_m[i] = 0.0f;
    }
    g_prev_cmd_w = 0.0f;
    g_cmd_w_dot_filt = 0.0f;
    g_gyro_yaw_i = 0.0f;
    sendRawChannelCommands(m);
    return;
  }

  if (fabsf(g_cmd_v_mps) < 0.005f && fabsf(g_cmd_w_radps) < 0.005f) {
    hardStopMotors();
    return;
  }

  // 50 Hz Feedforward Command-Lead + MPU6050 Gyro-Rate Inner Loop:
  // Cancels Hiwonder 0x33 internal PID phase lag on turn-in, turn-reversal, and settle exit!
  // During pure in-place turns (|v_cmd| < 0.05 m/s), adds bounded gyro-PI + full torque headroom
  // to overcome 4WD static lateral tire scrub without altering rolling Task 1 / Task 2 dynamics.
  bool in_place_turn = (fabsf(g_cmd_v_mps) < INPLACE_V_THRESH_MPS && fabsf(g_cmd_w_radps) >= 0.05f);
  if (!in_place_turn || (g_cmd_w_radps * g_gyro_yaw_i < 0.0f)) {
    g_gyro_yaw_i = 0.0f;
  }

  float w_eff = g_cmd_w_radps;
#if USE_GYRO_YAW_INNER_LOOP
  if (dt_s > 0.005f) {
    float raw_dw = (g_cmd_w_radps - g_prev_cmd_w) / dt_s;
    g_cmd_w_dot_filt = 0.45f * raw_dw + 0.55f * g_cmd_w_dot_filt;
    g_prev_cmd_w = g_cmd_w_radps;
    float w_lead = constrain(GYRO_CMD_LEAD_S * g_cmd_w_dot_filt, -GYRO_CMD_LEAD_MAX, GYRO_CMD_LEAD_MAX);
    float w_fb = 0.0f;
    if (g_imu_ok) {
      float w_meas = g_gz - g_gz_bias;
      float w_err = g_cmd_w_radps - w_meas;
      if (in_place_turn) {
        g_gyro_yaw_i = constrain(
          g_gyro_yaw_i + w_err * dt_s * INPLACE_GYRO_YAW_KI,
          -INPLACE_GYRO_YAW_I_MAX,
          INPLACE_GYRO_YAW_I_MAX
        );
        w_fb = INPLACE_GYRO_YAW_KP * w_err + g_gyro_yaw_i;
      } else {
        w_fb = GYRO_YAW_KP * w_err;
      }
    }
    float w_eff_lim = in_place_turn ? INPLACE_MAX_W_EFF : MAX_CMD_ANGULAR_RADPS;
    w_eff = constrain(g_cmd_w_radps + w_lead + w_fb, -w_eff_lim, w_eff_lim);
  }
#endif

  // 4WD skid-steer inverse kinematics (REP-103: +X forward, +Z CCW):
  //   v_left  = v_cmd - w_eff * effective_track_width / 2.0
  //   v_right = v_cmd + w_eff * effective_track_width / 2.0
  // Steering-priority clamping (proven 140 ms turn-in in Runs #2-#4).
  float dv_turn = 0.5f * w_eff * EFFECTIVE_TRACK_WIDTH_M;
  float dv_lim = in_place_turn ? INPLACE_MAX_DV_MPS : 0.75f;
  float dv_c = constrain(dv_turn, -dv_lim, dv_lim);
  float v_headroom = (MAX_CMD_LINEAR_MPS > fabsf(dv_c)) ? (MAX_CMD_LINEAR_MPS - fabsf(dv_c)) : 0.0f;
  float v_fwd = in_place_turn ? 0.0f : constrain(g_cmd_v_mps, -v_headroom, v_headroom);
  float v_left  = v_fwd - dv_c;
  float v_right = v_fwd + dv_c;

  float target_m[4] = {0.0f, 0.0f, 0.0f, 0.0f};
  target_m[RL_MOTOR_IDX] = v_left;   // M1 = Rear Left
  target_m[RR_MOTOR_IDX] = v_right;  // M2 = Rear Right
  target_m[FL_MOTOR_IDX] = v_left;   // M3 = Front Left
  target_m[FR_MOTOR_IDX] = v_right;  // M4 = Front Right

  float max_dv = MAX_WHEEL_ACCEL_MPS2 * dt_s;
  float active_wheel_kp = in_place_turn ? INPLACE_WHEEL_KP : WHEEL_KP;
  int active_max_cmd = in_place_turn ? INPLACE_HIWONDER_MAX_CMD : HIWONDER_MAX_CMD;
  int8_t cmd_m[4] = {0, 0, 0, 0};
  for (int i = 0; i < 4; ++i) {
    if (fabsf(target_m[i]) < 0.005f) {
      g_slew_target_m[i] = 0.0f;
    } else {
      float dv = target_m[i] - g_slew_target_m[i];
      if (dv > max_dv) dv = max_dv;
      else if (dv < -max_dv) dv = -max_dv;
      g_slew_target_m[i] += dv;
    }
    cmd_m[i] = wheelMpsToHiwonderCmd(
      g_slew_target_m[i],
      g_v_m_mps[i],
      g_pi_i_m[i],
      dt_s,
      motorSignForChannel(i),
      active_wheel_kp,
      active_max_cmd
    );
  }

  sendRawChannelCommands(cmd_m);
}

// ============================================================================
// Serial RX Parser:
//   CMD,<v_mps>,<w_radps>,<estop_flag>*<XX>
//   MTEST,<ch_1_to_4>,<cmd_int>,<duration_ms>,<apply_sign>*<XX>
// ============================================================================
static void processRxLine(char* line) {
  // Strip trailing CR/LF
  size_t len = strlen(line);
  while (len > 0 && (line[len - 1] == '\r' || line[len - 1] == '\n')) {
    line[--len] = '\0';
  }
  if (len < 8) return;

  char* star = strchr(line, '*');
  if (!star || strlen(star + 1) < 2) return;

  uint8_t rx_chk = 0;
  if (!parseHexByte(star + 1, rx_chk)) return;

  size_t payload_len = static_cast<size_t>(star - line);
  uint8_t calc_chk = computeXorChecksum(line, payload_len);
  if (rx_chk != calc_chk) return;

  *star = '\0';  // Null-terminate payload

  if (strncmp(line, "CMD,", 4) == 0) {
    // Parse 3 comma-separated fields: v_mps, w_radps, estop_flag
    char* p1 = line + 4;
    char* p2 = strchr(p1, ',');
    if (!p2) return;
    *p2++ = '\0';
    char* p3 = strchr(p2, ',');
    if (!p3) return;
    *p3++ = '\0';

    float v = strtof(p1, nullptr);
    float w = strtof(p2, nullptr);
    int estop = atoi(p3);

    if (!isfinite(v) || !isfinite(w)) return;

    g_cmd_v_mps   = constrain(v, -MAX_CMD_LINEAR_MPS, MAX_CMD_LINEAR_MPS);
    g_cmd_w_radps = constrain(w, -MAX_CMD_ANGULAR_RADPS, MAX_CMD_ANGULAR_RADPS);
    g_sw_estop    = (estop != 0);
    g_last_cmd_ms = millis();

    // Cancel any active bench MTEST if E-stop is asserted or non-zero velocity is commanded
    if (g_sw_estop || fabsf(g_cmd_v_mps) > 0.001f || fabsf(g_cmd_w_radps) > 0.001f) {
      g_mtest_active = false;
    }

    if (g_sw_estop) {
      hardStopMotors();
    }
    return;
  }

  if (strncmp(line, "MTEST,", 6) == 0) {
    // Parse 4 comma-separated fields: ch (1..4, 0=stop), cmd_int, duration_ms, apply_sign (0/1)
    char* p1 = line + 6;
    char* p2 = strchr(p1, ',');
    if (!p2) return;
    *p2++ = '\0';
    char* p3 = strchr(p2, ',');
    if (!p3) return;
    *p3++ = '\0';
    char* p4 = strchr(p3, ',');
    if (!p4) return;
    *p4++ = '\0';

    int ch = atoi(p1);
    int cmd = atoi(p2);
    long dur_ms = atol(p3);
    int apply_sign = atoi(p4);

    g_last_cmd_ms = millis();
    if (ch == 0 || cmd == 0 || dur_ms <= 0 || g_sw_estop || isHardwareEstopActive()) {
      hardStopMotors();
      return;
    }
    if (ch < 1 || ch > 4) return;

    g_cmd_v_mps = 0.0f;
    g_cmd_w_radps = 0.0f;
    g_mtest_ch = ch;
    g_mtest_cmd = constrain(cmd, -MTEST_MAX_CMD, MTEST_MAX_CMD);
    uint32_t clamped_dur = static_cast<uint32_t>(constrain(dur_ms, 50L, static_cast<long>(MTEST_MAX_DURATION_MS)));
    g_mtest_apply_sign = (apply_sign != 0);
    g_mtest_until_ms = millis() + clamped_dur;
    g_mtest_active = true;
    return;
  }
}

static void pollSerialRx() {
  while (Serial.available() > 0) {
    char c = static_cast<char>(Serial.read());
    if (c == '\n') {
      g_rx_buf[g_rx_len] = '\0';
      if (g_rx_len > 0) {
        processRxLine(g_rx_buf);
      }
      g_rx_len = 0;
    } else if (c != '\r') {
      if (g_rx_len < sizeof(g_rx_buf) - 1) {
        g_rx_buf[g_rx_len++] = c;
      } else {
        // Overflow guard: discard malformed oversized line
        g_rx_len = 0;
      }
    }
  }
}

// ============================================================================
// Serial TX Telemetry:
// TEL,<t_ms>,<vL>,<vR>,<ticksL>,<ticksR>,<yaw>,<gz>,<ax>,<tof_mm>,<ay>,<az>,<gx>,<gy>,<tM1>,<tM2>,<tM3>,<tM4>,<vM1>,<vM2>,<vM3>,<vM4>*<XX>\n
// ============================================================================
static void sendTelemetry() {
  char payload[256];
  int n = snprintf(
    payload,
    sizeof(payload),
    "TEL,%lu,%.4f,%.4f,%ld,%ld,%.4f,%.5f,%.4f,%u,%.4f,%.4f,%.5f,%.5f,%ld,%ld,%ld,%ld,%.4f,%.4f,%.4f,%.4f",
    static_cast<unsigned long>(millis()),
    g_v_left_mps,
    g_v_right_mps,
    static_cast<long>(g_ticks_left),
    static_cast<long>(g_ticks_right),
    g_yaw_rad,
    g_gz,
    g_ax,
    static_cast<unsigned int>(g_tof_mm),
    g_ay,
    g_az,
    g_gx,
    g_gy,
    static_cast<long>(g_ticks_m[0]),
    static_cast<long>(g_ticks_m[1]),
    static_cast<long>(g_ticks_m[2]),
    static_cast<long>(g_ticks_m[3]),
    g_v_m_mps[0],
    g_v_m_mps[1],
    g_v_m_mps[2],
    g_v_m_mps[3]
  );
  if (n <= 0 || static_cast<size_t>(n) >= sizeof(payload)) return;

  uint8_t chk = computeXorChecksum(payload, static_cast<size_t>(n));
  char line[272];
  snprintf(line, sizeof(line), "%s*%02X\n", payload, chk);
  Serial.print(line);
}

// ============================================================================
// Arduino setup() & loop()
// ============================================================================
void setup() {
  Serial.setTxBufferSize(512);
  Serial.begin(SERIAL_BAUD_RATE);
  delay(100);

#if ESTOP_HW_PIN >= 0
  pinMode(ESTOP_HW_PIN, INPUT_PULLUP);
#endif

  i2cBusRecover(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(I2C_CLOCK_HZ);
  Wire.setTimeOut(50);  // Allow STM32 Hiwonder clock stretching at 100 kHz while guarding against hangs
  delay(150);

  g_driver_ok = initHiwonderDriver();
  g_imu_ok    = initImu();
  // Re-assert bus clock/timeout after Adafruit_MPU6050::begin() before initializing VL53L0X
  Wire.setClock(I2C_CLOCK_HZ);
  Wire.setTimeOut(50);
  delay(20);
  g_tof_ok    = initToF();

  // Single diagnostic status line on boot (ignored by ROS bridge TEL parser)
  uint16_t bat_mv = readBatteryMv();
  Serial.printf(
    "#BOOT driver=%d imu=%d tof=%d bat_mv=%u rate=%dHz baud=%d gyro_loop=%d map=RL:M%d,RR:M%d,FL:M%d,FR:M%d msign=%d,%d,%d,%d esign=%d,%d,%d,%d b_eff=%.4f\n",
    g_driver_ok ? 1 : 0,
    g_imu_ok ? 1 : 0,
    g_tof_ok ? 1 : 0,
    static_cast<unsigned int>(bat_mv),
    LOOP_RATE_HZ,
    SERIAL_BAUD_RATE,
    USE_GYRO_YAW_INNER_LOOP,
    RL_MOTOR_IDX + 1,
    RR_MOTOR_IDX + 1,
    FL_MOTOR_IDX + 1,
    FR_MOTOR_IDX + 1,
    motorSignForChannel(0),
    motorSignForChannel(1),
    motorSignForChannel(2),
    motorSignForChannel(3),
    encSignForChannel(0),
    encSignForChannel(1),
    encSignForChannel(2),
    encSignForChannel(3),
    EFFECTIVE_TRACK_WIDTH_M
  );

  g_last_cmd_ms = 0;  // Watchdog starts tripped (motors stopped) until first valid CMD
  g_last_loop_us = micros();
}

void loop() {
  // Always drain incoming CMD packets immediately
  pollSerialRx();

  // Non-blocking ToF polling (~33 Hz)
  updateToF();

  // Auto-recover Hiwonder driver, MPU6050 IMU, or VL53L0X ToF if 12V/I2C is powered after ESP32 boot
  static uint32_t last_drv_retry_ms = 0;
  if ((!g_driver_ok || !g_imu_ok || !g_tof_ok) && (millis() - last_drv_retry_ms) > 2000UL) {
    last_drv_retry_ms = millis();
    bool prev_drv = g_driver_ok, prev_imu = g_imu_ok, prev_tof = g_tof_ok;
    if (!g_driver_ok && !g_imu_ok && !g_tof_ok) {
      Wire.end();
      i2cBusRecover(I2C_SDA_PIN, I2C_SCL_PIN);
      Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
      Wire.setClock(I2C_CLOCK_HZ);
      Wire.setTimeOut(50);
    }
    if (!g_driver_ok) {
      g_driver_ok = initHiwonderDriver();
    }
    if (!g_imu_ok) {
      g_imu_ok = initImu();
      Wire.setClock(I2C_CLOCK_HZ);
      Wire.setTimeOut(50);
    }
    if (!g_tof_ok) {
      g_tof_ok = initToF();
    }
    if (g_driver_ok != prev_drv || g_imu_ok != prev_imu || g_tof_ok != prev_tof) {
      Serial.printf(
        "#RECOVER driver=%d imu=%d tof=%d bat_mv=%u\n",
        g_driver_ok ? 1 : 0,
        g_imu_ok ? 1 : 0,
        g_tof_ok ? 1 : 0,
        static_cast<unsigned int>(readBatteryMv())
      );
    }
  }

  // Fixed 50 Hz control + telemetry tick
  uint32_t now_us = micros();
  uint32_t elapsed_us = now_us - g_last_loop_us;
  if (elapsed_us >= LOOP_PERIOD_US) {
    g_last_loop_us = now_us;
    float dt_s = static_cast<float>(elapsed_us) * 1e-6f;

    updateEncoders(dt_s);
    updateImu(dt_s);
    updateMotorControl(dt_s);
    sendTelemetry();
  }
}
