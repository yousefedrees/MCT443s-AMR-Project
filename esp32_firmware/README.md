# ESP32 Low-Level Firmware

Placeholder for Subteam D (M7):
- Quadrature wheel encoders (PCNT) + inner-loop wheel velocity PID (50–100 Hz)
- I2C IMU + non-blocking continuous VL53L1X 1D ToF LiDAR (narrowed SPAD ROI ~15°–18° to stay within 40 cm lane; verify I2C address vs IMU / use `Wire1` if needed; leave 2 spare `XSHUT` GPIOs)
- 230400-baud USB Serial CSV protocol (`CMD` / `TEL` with XOR checksum) + 300 ms hard-brake watchdog
