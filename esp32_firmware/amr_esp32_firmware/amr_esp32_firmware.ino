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
//
//   TX (ESP32 -> RPi 4 @ 50 Hz):
//     TEL,<t_ms>,<vL>,<vR>,<ticksL>,<ticksR>,<yaw>,<gz>,<ax>,<tof_mm>,<ay>,<az>,<gx>,<gy>*<XX>\n
//     (First 9 numeric fields match the frozen README contract; trailing ay,az,gx,gy
//      enable full 6-DOF ROS 2 IMU calibration with imu_calib & imu_gyro_calib.)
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

// --- Encoder & wheel velocity state ---
static bool    g_enc_initialized = false;
static int32_t g_prev_raw_ticks[4] = {0, 0, 0, 0};
static int32_t g_ticks_left = 0;
static int32_t g_ticks_right = 0;
static float   g_v_left_mps = 0.0f;
static float   g_v_right_mps = 0.0f;

// --- Outer wheel velocity PI trim state ---
static float g_pi_i_left = 0.0f;
static float g_pi_i_right = 0.0f;

// --- IMU raw + integrated yaw state ---
static float g_ax = 0.0f, g_ay = 0.0f, g_az = 9.80665f;
static float g_gx = 0.0f, g_gy = 0.0f, g_gz = 0.0f;
static float g_yaw_rad = 0.0f;

// --- ToF state ---
static uint16_t g_tof_mm = TOF_CLEAR_MM;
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

    // Start with all 4 channels stopped
    Wire.beginTransmission(HIWONDER_I2C_ADDR);
    Wire.write(HIWONDER_FIXED_SPEED_ADDR);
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

static void sendWheelCommands(int8_t fl_cmd, int8_t rl_cmd, int8_t fr_cmd, int8_t rr_cmd) {
  if (!g_driver_ok) return;
  int8_t m[4] = {0, 0, 0, 0};
  m[FL_MOTOR_IDX] = fl_cmd;
  m[RL_MOTOR_IDX] = rl_cmd;
  m[FR_MOTOR_IDX] = fr_cmd;
  m[RR_MOTOR_IDX] = rr_cmd;

  Wire.beginTransmission(HIWONDER_I2C_ADDR);
  Wire.write(HIWONDER_FIXED_SPEED_ADDR);
  for (int i = 0; i < 4; ++i) {
    Wire.write(static_cast<uint8_t>(m[i]));
  }
  Wire.endTransmission();
}

static void hardStopMotors() {
  g_pi_i_left = 0.0f;
  g_pi_i_right = 0.0f;
  sendWheelCommands(0, 0, 0, 0);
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
    for (int i = 0; i < 4; ++i) g_prev_raw_ticks[i] = cur[i];
    g_ticks_left  = (cur[FL_MOTOR_IDX] * FL_ENC_SIGN + cur[RL_MOTOR_IDX] * RL_ENC_SIGN) / 2;
    g_ticks_right = (cur[FR_MOTOR_IDX] * FR_ENC_SIGN + cur[RR_MOTOR_IDX] * RR_ENC_SIGN) / 2;
    g_enc_initialized = true;
    return;
  }

  int32_t dFL = (cur[FL_MOTOR_IDX] - g_prev_raw_ticks[FL_MOTOR_IDX]) * FL_ENC_SIGN;
  int32_t dRL = (cur[RL_MOTOR_IDX] - g_prev_raw_ticks[RL_MOTOR_IDX]) * RL_ENC_SIGN;
  int32_t dFR = (cur[FR_MOTOR_IDX] - g_prev_raw_ticks[FR_MOTOR_IDX]) * FR_ENC_SIGN;
  int32_t dRR = (cur[RR_MOTOR_IDX] - g_prev_raw_ticks[RR_MOTOR_IDX]) * RR_ENC_SIGN;

  for (int i = 0; i < 4; ++i) g_prev_raw_ticks[i] = cur[i];

  // Side-averaged 4WD encoder ticks & velocities preserve the frozen TEL serial contract
  float dL = 0.5f * static_cast<float>(dFL + dRL);
  float dR = 0.5f * static_cast<float>(dFR + dRR);
  g_ticks_left  = (cur[FL_MOTOR_IDX] * FL_ENC_SIGN + cur[RL_MOTOR_IDX] * RL_ENC_SIGN) / 2;
  g_ticks_right = (cur[FR_MOTOR_IDX] * FR_ENC_SIGN + cur[RR_MOTOR_IDX] * RR_ENC_SIGN) / 2;

  const float m_per_tick = (2.0f * static_cast<float>(M_PI) * WHEEL_RADIUS_M) / ENCODER_PPR;
  float raw_vL = (dL * m_per_tick) / dt_s;
  float raw_vR = (dR * m_per_tick) / dt_s;

  if (fabsf(raw_vL) <= MAX_REALISTIC_WHEEL_MPS) {
    g_v_left_mps = RPM_EMA_ALPHA * raw_vL + (1.0f - RPM_EMA_ALPHA) * g_v_left_mps;
  }
  if (fabsf(raw_vR) <= MAX_REALISTIC_WHEEL_MPS) {
    g_v_right_mps = RPM_EMA_ALPHA * raw_vR + (1.0f - RPM_EMA_ALPHA) * g_v_right_mps;
  }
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
  if (!g_tof_ok) return;
  uint32_t now_ms = millis();
  if (now_ms - g_last_tof_ms < TOF_READ_INTERVAL_MS) return;
  g_last_tof_ms = now_ms;

#if USE_VL53L1X
  if (!tof_sensor.dataReady()) return;
  uint16_t mm = tof_sensor.read(false);
  if (tof_sensor.timeoutOccurred() || tof_sensor.ranging_data.range_status != VL53L1X::RangeValid ||
      mm == 0 || mm > TOF_MAX_VALID_MM) {
    g_tof_mm = TOF_CLEAR_MM;
  } else {
    g_tof_mm = mm;
  }
  g_last_tof_valid_ms = now_ms;
#else
  // Truly non-blocking readiness check: NEVER block the 50 Hz motor/IMU loop waiting on ToF
  uint8_t irq = tof_sensor.readReg(VL53L0X::RESULT_INTERRUPT_STATUS);
  if (tof_sensor.last_status != 0) return;
  if ((irq & 0x07) == 0) {
    if (now_ms - g_last_tof_valid_ms > TOF_STALE_TIMEOUT_MS) {
      g_tof_mm = TOF_CLEAR_MM;
    }
    return;
  }

  uint16_t mm = tof_sensor.readReg16Bit(VL53L0X::RESULT_RANGE_STATUS + 10);
  tof_sensor.writeReg(VL53L0X::SYSTEM_INTERRUPT_CLEAR, 0x01);
  if (tof_sensor.last_status != 0) return;

  g_last_tof_valid_ms = now_ms;
  if (mm == 0 || mm >= 8000 || mm > TOF_MAX_VALID_MM) {
    g_tof_mm = TOF_CLEAR_MM;
  } else {
    g_tof_mm = mm;
  }
#endif
}

// ============================================================================
// Differential-Drive Motor Controller (v_mps, w_radps -> Hiwonder commands)
// ============================================================================
static int8_t wheelMpsToHiwonderCmd(float target_mps, float meas_mps, float& i_acc, float dt_s, int sign) {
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
  cmd_f += (WHEEL_KP * err) + i_acc;
#else
  (void)meas_mps;
  (void)i_acc;
  (void)dt_s;
#endif

  cmd_f *= static_cast<float>(sign);
  int cmd_i = static_cast<int>(lroundf(cmd_f));
  cmd_i = constrain(cmd_i, -HIWONDER_MAX_CMD, HIWONDER_MAX_CMD);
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

  if (watchdog_tripped || g_sw_estop || isHardwareEstopActive()) {
    g_cmd_v_mps = 0.0f;
    g_cmd_w_radps = 0.0f;
    hardStopMotors();
    return;
  }

  // 4WD skid-steer inverse kinematics (REP-103: +X forward, +Z CCW)
  float vL_target = g_cmd_v_mps - 0.5f * g_cmd_w_radps * WHEEL_SEPARATION_M;
  float vR_target = g_cmd_v_mps + 0.5f * g_cmd_w_radps * WHEEL_SEPARATION_M;

  int8_t left_mag  = wheelMpsToHiwonderCmd(vL_target, g_v_left_mps,  g_pi_i_left,  dt_s, 1);
  int8_t right_mag = wheelMpsToHiwonderCmd(vR_target, g_v_right_mps, g_pi_i_right, dt_s, 1);

  int8_t fl_cmd = static_cast<int8_t>(left_mag  * FL_MOTOR_SIGN);
  int8_t rl_cmd = static_cast<int8_t>(left_mag  * RL_MOTOR_SIGN);
  int8_t fr_cmd = static_cast<int8_t>(right_mag * FR_MOTOR_SIGN);
  int8_t rr_cmd = static_cast<int8_t>(right_mag * RR_MOTOR_SIGN);

  sendWheelCommands(fl_cmd, rl_cmd, fr_cmd, rr_cmd);
}

// ============================================================================
// Serial RX Parser: CMD,<v_mps>,<w_radps>,<estop_flag>*<XX>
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

  if (strncmp(line, "CMD,", 4) != 0) return;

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

  if (g_sw_estop) {
    hardStopMotors();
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
// TEL,<t_ms>,<vL>,<vR>,<ticksL>,<ticksR>,<yaw>,<gz>,<ax>,<tof_mm>,<ay>,<az>,<gx>,<gy>*<XX>\n
// ============================================================================
static void sendTelemetry() {
  char payload[160];
  int n = snprintf(
    payload,
    sizeof(payload),
    "TEL,%lu,%.4f,%.4f,%ld,%ld,%.4f,%.5f,%.4f,%u,%.4f,%.4f,%.5f,%.5f",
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
    g_gy
  );
  if (n <= 0 || static_cast<size_t>(n) >= sizeof(payload)) return;

  uint8_t chk = computeXorChecksum(payload, static_cast<size_t>(n));
  char line[172];
  snprintf(line, sizeof(line), "%s*%02X\n", payload, chk);
  Serial.print(line);
}

// ============================================================================
// Arduino setup() & loop()
// ============================================================================
void setup() {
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

  // Single diagnostic status line on boot (ignored by ROS bridge parser)
  Serial.printf(
    "#BOOT driver=%d imu=%d tof=%d rate=%dHz baud=%d\n",
    g_driver_ok ? 1 : 0,
    g_imu_ok ? 1 : 0,
    g_tof_ok ? 1 : 0,
    LOOP_RATE_HZ,
    SERIAL_BAUD_RATE
  );

  g_last_cmd_ms = 0;  // Watchdog starts tripped (motors stopped) until first valid CMD
  g_last_loop_us = micros();
}

void loop() {
  // Always drain incoming CMD packets immediately
  pollSerialRx();

  // Non-blocking ToF polling (~33 Hz)
  updateToF();

  // Auto-recover Hiwonder driver or VL53L0X ToF if powered/reseated after ESP32 boot
  static uint32_t last_drv_retry_ms = 0;
  if ((!g_driver_ok || !g_tof_ok) && (millis() - last_drv_retry_ms) > 2000UL) {
    last_drv_retry_ms = millis();
    if (!g_driver_ok) {
      g_driver_ok = initHiwonderDriver();
    }
    if (!g_tof_ok) {
      g_tof_ok = initToF();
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
