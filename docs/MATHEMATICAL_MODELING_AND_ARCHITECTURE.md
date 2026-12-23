# MCT443s AMR — Mathematical Modeling, Control Design & ROS 2 System Architecture

> **Covers Project Specification Sections:** 5.1 (Robot Modeling), 5.2–5.6 (Simulation, Perception, Localization, Control, ROS 2 Architecture), and 9.1 (Technical Report Sections 1–8)  
> **Platform:** 4WD Skid-Steer AMR (`385 × 295 × 241.5 mm`, `3.553 kg`) · ROS 2 Jazzy · Gazebo Harmonic (`gz-sim 8`)

---

## 1. Robot Platform & URDF Fidelity (Section 9.1.1)

The simulation robot model (`ros2_ws/src/amr_robot/urdf/` + `ros2_ws/src/amr_sim/urdf/`) is exported at 1:1 metric scale directly from the validated SolidWorks CAD assembly (`Assem2.SLDASM`: 0 errors, 0 warnings, 0 interferences; see [docs/urdf/VALIDATION_REPORT.md](urdf/VALIDATION_REPORT.md)).

### 1.1 Key Mechanical & Sensor Geometry (`base_footprint`, ROS REP-103: $+X$ fwd, $+Y$ left, $+Z$ up)

| Parameter | Symbol | Value | Constraint / Note |
|---|---|---:|---|
| Overall length × width × height | $L_o \times W_o \times H_o$ | `385.0 × 295.0 × 241.5 mm` | Width `29.5 cm ≤ 30.0 cm` (5 mm margin) |
| Loaded effective wheel radius | $r_{\text{eff}}$ | `0.0420 m` (`84.0 mm` OD) | `85.0 mm` unloaded CAD stud OD minus ~0.5 mm compression |
| Wheel separation (track width) | $b$ | `0.2570 m` (`Y = ±0.1285 m`) | Includes 4× 30 mm long brass hex couplers |
| Front-to-rear wheelbase | $L$ | `0.1800 m` (`X = ±0.0900 m`) | 4WD symmetric rectangle about `base_link` |
| Chassis ground clearance | $h_{\text{clr}}$ | `0.0215 m` | Base acrylic plate bottom above $Z = 0$ |
| Camera aperture pose (at 30° tilt) | $(x_c, y_c, z_c, \theta_c)$ | `(0.1764, 0.0004, 0.2038) m`, `30.0°` | Adjustable indexed mount (`0/15/30/45/60°`) |
| Front ToF sensor pose | $(x_{\text{tof}}, y_{\text{tof}}, z_{\text{tof}})$ | `(0.1820, 0.0000, 0.1751) m` | Horizontal `+X` inside `TOF_HOLDER-2` |
| IMU breakout pose | $(x_{\text{imu}}, y_{\text{imu}}, z_{\text{imu}})$ | `(0.0000, 0.0000, 0.1150) m` | Level on middle acrylic shelf centerline |

### 1.2 Complete Mass & Inertia Budget (`3.553000 kg` Total)

All major structural, drivetrain, power, and sensor components are explicitly accounted for across **8 positive-definite inertial links** (zero double-counting; full tensors in `ros2_ws/src/amr_robot/config/robot_physical_parameters.yaml`):

| URDF Link | Included Components | Mass [kg] | Local CoM `(x, y, z)` [m] |
|---|---|---:|---|
| `chassis_link` | 3× Acrylic PMMA plates (`1.328 kg`), 3D-printed PLA side panels (`0.750 kg`), PLA holders & battery mount (`0.115 kg`), **4× DC motors w/ encoders (`0.400 kg`)**, **battery (`0.300 kg`)**, Raspberry Pi 4 + cooling (`0.075 kg`), motor drivers/DC-DC/wiring (`0.140 kg`), steel fasteners (`0.035 kg`) | `3.143032` | `(-0.0004, -0.0001, +0.0489)` |
| `front_left_wheel_link` | Rubber tire + rim (`0.071 kg`) + **30 mm brass coupler (`0.024 kg`)** | `0.095000` | `(0.0000, -0.0053, 0.0000)` |
| `front_right_wheel_link` | Rubber tire + rim (`0.071 kg`) + **30 mm brass coupler (`0.024 kg`)** | `0.095000` | `(0.0000, +0.0053, 0.0000)` |
| `rear_left_wheel_link` | Rubber tire + rim (`0.071 kg`) + **30 mm brass coupler (`0.024 kg`)** | `0.095000` | `(0.0000, -0.0053, 0.0000)` |
| `rear_right_wheel_link` | Rubber tire + rim (`0.071 kg`) + **30 mm brass coupler (`0.024 kg`)** | `0.095000` | `(0.0000, +0.0053, 0.0000)` |
| `camera_tilt_link` | OV5647 camera module (`0.015 kg`) + PLA tilt bracket (`0.005 kg`) | `0.019968` | `(+0.0112, 0.0000, -0.0021)` |
| `tof_link` | ToF LiDAR breakout board | `0.005000` | `(0.0000, 0.0000, 0.0000)` |
| `imu_link` | MPU6050 IMU breakout board | `0.005000` | `(0.0000, 0.0000, 0.0000)` |
| **Total Robot Mass** | **All chassis, wheels, couplers, motors, battery, electronics, sensors** | **`3.553000`** | — |

### 1.3 Simulation-to-Real Fidelity Notes

- **Exact CAD matches:** Overall dimensions, wheel placement, coupler offsets, ground clearance, sensor mount frames, and 16 visual STLs match the SolidWorks assembly 1:1.
- **Engineering simplifications (documented for transparency):**
  1. Component masses/inertias are computed from CAD volumes and material densities (acrylic `1190 kg/m³`, PLA 30% infill, brass `8500 kg/m³`) rather than physical weighing.
  2. Tire-floor Coulomb friction uses preliminary symmetric coefficients ($\mu_1 = \mu_2 = 0.8$, $k_p = 10^6$, $k_d = 100$); lateral skid friction on real tiles must be calibrated experimentally.
  3. Collision volumes use 5 non-overlapping primitive boxes + 4 smooth cylinders (instead of raw STL meshes) for deterministic, real-time 1 kHz ODE contact physics.
  4. Gazebo simulates an ideal pinhole camera ($D = 0$, Gaussian pixel noise $\sigma = 0.005$), zero-bias Gaussian IMU ($\sigma_{\omega} = 5\times 10^{-4}\text{ rad/s}$, $\sigma_a = 0.01\text{ m/s}^2$), and narrow-cone ToF (`16°` cone, $\sigma_r = 5\text{ mm}$).

---

## 2. Mathematical Modeling: Kinematics & Motion Equations (Sections 5.1 & 9.1.3)

### 2.1 Generalized Coordinates & Frame Convention

The planar pose of the AMR's kinematic center (`base_footprint`, directly below the 4-wheel rectangle center) in the inertial world/odometry frame `{odom}` is:

$$\mathbf{q}(t) = \begin{bmatrix} x(t) \\ y(t) \\ \psi(t) \end{bmatrix} \in \mathbb{R}^2 \times (-\pi, \pi]$$

where $(x, y)$ is the ground-plane position [m] and $\psi$ is the counter-clockwise heading angle [rad] measured from the $+X$ corridor axis.

### 2.2 4WD Skid-Steer Forward & Inverse Kinematics

All left-side wheels share angular speed $\omega_L = \omega_{FL} = \omega_{RL}$ and all right-side wheels share $\omega_R = \omega_{FR} = \omega_{RR}$. Because a 4WD skid-steer vehicle must scrub its tires laterally to yaw, the instantaneous centers of rotation (ICR) of the left and right wheel tracks shift outward from the geometric track width $b = 0.2570\text{ m}$ to an effective kinematic track width $b_{\text{eff}} = \chi\, b$ ($\chi \ge 1$, with $\chi = 1$ in the ideal differential-drive model and $\chi > 1$ under finite tire-floor lateral friction):

**Forward Kinematics (Wheel Angular Velocities $\to$ Body Twist):**

$$\begin{bmatrix} v \\ \omega \end{bmatrix} = \begin{bmatrix} \frac{r_{\text{eff}}}{2} & \frac{r_{\text{eff}}}{2} \\ -\frac{r_{\text{eff}}}{b_{\text{eff}}} & \frac{r_{\text{eff}}}{b_{\text{eff}}} \end{bmatrix} \begin{bmatrix} \omega_L \\ \omega_R \end{bmatrix}, \qquad v_L = r_{\text{eff}}\omega_L,\;\; v_R = r_{\text{eff}}\omega_R$$

**Inverse Kinematics (Commanded Twist $(v, \omega) \to$ Wheel Angular Velocities):**

$$\omega_L = \frac{v - \frac{1}{2} b_{\text{eff}}\,\omega}{r_{\text{eff}}}, \qquad \omega_R = \frac{v + \frac{1}{2} b_{\text{eff}}\,\omega}{r_{\text{eff}}}$$

### 2.3 Continuous-Time Motion Equations

Under the planar low-lateral-slip assumption ($v_y \approx 0$ at the symmetric 4-wheel geometric center), the continuous-time kinematic equations of motion are:

$$\dot{\mathbf{q}} = \begin{bmatrix} \dot{x} \\ \dot{y} \\ \dot{\psi} \end{bmatrix} = \begin{bmatrix} \cos\psi & 0 \\ \sin\psi & 0 \\ 0 & 1 \end{bmatrix} \begin{bmatrix} v \\ \omega \end{bmatrix}$$

With actuator velocity and acceleration constraints matching the physical **4× GA25-370 (12V, 250 RPM, 1:34 metal gearbox, 4.3 kg·cm rated / 9.0 kg·cm stall, ~1500 PPR)** motors (`esp32_firmware/amr_esp32_firmware/config.h`) and Gazebo `DiffDrive` (`gazebo_plugins.xacro`):

- No-load wheel linear ceiling: $v_{\text{no-load}} = 0.0420 \times \frac{250 \cdot 2\pi}{60} = 1.10\text{ m/s}$
- Sustained loaded cruise (leaving outer-wheel turning headroom): $v_{\text{cruise}} = 0.95\text{ m/s}$ (~216 RPM)

$$0 \le v \le 1.05\text{ m/s}, \quad |\omega| \le 3.50\text{ rad/s}, \quad -2.00 \le \dot{v} \le 1.80\text{ m/s}^2, \quad |\dot{\omega}| \le 3.50\text{ rad/s}^2$$

### 2.4 Discrete-Time Odometry Integration (Midpoint RK2)

Over sampling period $\Delta t = t_k - t_{k-1}$ (`0.02 s` at `50 Hz`), given wheel displacements $\Delta s_L, \Delta s_R$:

$$\Delta s = \frac{\Delta s_L + \Delta s_R}{2}, \qquad \Delta\psi = \frac{\Delta s_R - \Delta s_L}{b_{\text{eff}}}$$

$$x_k = x_{k-1} + \Delta s \cos\!\left(\psi_{k-1} + \frac{\Delta\psi}{2}\right), \qquad y_k = y_{k-1} + \Delta s \sin\!\left(\psi_{k-1} + \frac{\Delta\psi}{2}\right), \qquad \psi_k = \operatorname{wrap}(\psi_{k-1} + \Delta\psi)$$

### 2.5 Planar Dynamic Model & Skid-Steer Slip Motivation

In Gazebo's full 3D rigid-body physics engine (1 ms step), the robot obeys Newton-Euler planar dynamics:

$$m\,\dot{v} = (F_{x,L} + F_{x,R}) - F_{\text{roll}}, \qquad I_{zz}\,\dot{\omega} = \frac{b}{2}(F_{x,R} - F_{x,L}) - M_{\text{scrub}}(\mu_2, L, m, g)$$

where $m = 3.553\text{ kg}$, $I_{zz} \approx 0.059\text{ kg}\cdot\text{m}^2$ (total about `base_link`), and $M_{\text{scrub}}$ is the resisting yaw moment produced by lateral friction forces at the four wheels ($X = \pm 0.090\text{ m}$). During lane-switching turns, $M_{\text{scrub}}$ causes longitudinal tire slip so wheel-encoder yaw rate $\omega_{\text{enc}} = (v_R - v_L)/b$ systematically overestimates true yaw rate ($\chi > 1$). This physical effect directly motivates fusing the **IMU gyroscope $\omega_z$** in the EKF (Section 4) rather than trusting wheel-encoder heading.

---

## 3. Perception & Environment Representation (Sections 5.3 & 9.1.5)

### 3.1 Camera-Based Lane Detection (`lane_node.py`)

1. **Single-Pass Undistortion + Metric Bird's-Eye View (BEV):**
   A ground-plane grid $(X, Y, 0) \in [0.27, 1.47]\text{ m} \times [-0.80, +0.80]\text{ m}$ at `5 mm/px` (`320 × 240`) in `base_footprint` is transformed into `camera_optical_frame` using camera mount pose $(x_c, y_c, z_c)$ and downward pitch $\theta_c = 30^\circ$:
   $$\begin{bmatrix} x_{\text{cam}} \\ y_{\text{cam}} \\ z_{\text{cam}} \end{bmatrix} = R_y(-\theta_c)\begin{bmatrix} X - x_c \\ Y - y_c \\ -z_c \end{bmatrix}, \qquad \mathbf{p}_{\text{opt}} = \begin{bmatrix} -y_{\text{cam}} \\ -z_{\text{cam}} \\ x_{\text{cam}} \end{bmatrix}$$
   Each 3D point is projected via `(K, D)` (`cv2.projectPoints`) into raw distorted pixel coordinates `(u, v)` and stored as a fixed-point `CV_16SC2` lookup table for fast real-time `cv2.remap`. Camera intrinsics automatically update from `/camera/camera_info`.
2. **Lighting-Robust Black-Tape Segmentation:**
   A pixel is classified as black electrical tape if it simultaneously passes:
   - Local adaptive mean threshold (`block = 31 px`, `C = 18.0`),
   - Absolute darkness cap (`gray ≤ 95`, rejecting bright tiles and tan cardboard boxes), and
   - Low chroma cap (`max(B,G,R) - min(B,G,R) ≤ 35`, rejecting colored start/finish markers).
3. **24-Slice Run-Width Tracking & Robust Line Fitting:**
   Across 24 horizontal BEV bands, contiguous runs with metric width in `[0.008, 0.085] m` are associated via slope-predicted nearest-neighbor tracking, fitted by two-pass Ordinary Least Squares (OLS) with outlier rejection, merged, and filtered by parallel angle consensus (`±12°`).
4. **1-Lane & 2-Lane Active Selection:**
   Subscribes to `/task/active_lane` (`+1` Right, `-1` Left). Prioritizes 3-tape triplets `(y_R, y_C, y_L)` spaced by `W = 0.40 m`, then 2-tape pairs (`W` or `2W` outer pair if center tape is occluded), then single-tape fallback. Outputs `LaneState(e_y, e_psi, confidence)` smoothed via EMA (`α = 0.75`) under ROS REP-103 sign convention ($e_y > 0$ and $e_\psi > 0$ require $+\omega_z$ left turn).

### 3.2 Obstacle Detection (`obstacle_node.py`)

Consumes `/tof/range` (`sensor_msgs/msg/Range`, REP-117 `+inf` mapped to `max_range`) and applies:
1. **3-Sample Median + Confirmed-Step Spike Rejection** (`spike_threshold = 0.25 m`): single-frame glitches are ignored; two consecutive readings confirm a true step change.
2. **Asymmetric Hysteresis Latch:**
   - Task 1: `detect ≤ 0.60 m`, `clear ≥ 0.80 m` (triggers emergency stop).
   - Task 2: `detect ≤ 1.00 m`, `clear ≥ 1.10 m` (triggers lane switch; safely below the `~1.18 m` floor-ray return).
3. **Staleness Watchdog:** pauses output and resets filter if no valid ToF reading arrives for `> 0.25 s`.

### 3.3 Local Environment Representation (`env_viz_node.py`)

Publishes a live 3D semantic representation of the robot's perceived world for RViz2 (`amr_sim/rviz/sim_demo.rviz`):
- `/viz/environment_markers` (`MarkerArray`): perceived active lane boundaries (green), estimated lane centerline (yellow), detected 3D obstacle bounding box (red cube placed at `tof_x + dist_m`), and floating telemetry HUD.
- `/viz/ekf_path` & `/viz/raw_odom_path` (`nav_msgs/msg/Path`): live trajectory comparison in `odom` frame.
- `/perception/debug_image`: side-by-side raw camera + metric BEV overlay (zero-overhead: rendered only when subscribed).

---

## 4. State Estimation — Extended Kalman Filter (Sections 5.4 & 9.1.6)

Implemented with `robot_localization::ekf_node` at `50 Hz` in `two_d_mode: true` ([ekf.yaml](../ros2_ws/src/amr_robot/config/ekf.yaml)), owning the sole `odom -> base_footprint` TF transform.

- **Active 2D State Subset:** $\mathbf{x} = [x,\; y,\; \psi,\; v_x,\; v_y,\; \omega_z]^T$.
- **Measurement Vector $\mathbf{z}_k$:**
  - `odom0` (`/wheel/odom_raw` @ 50 Hz): fuses **only** longitudinal velocity $v_x$ and planar constraint $v_y = 0$. Raw encoder pose $(x, y, \psi)$ and wheel yaw rate $\omega_{\text{enc}}$ are intentionally excluded to avoid double-integration correlation and 4WD skid-steer heading drift.
  - `imu0` (`/imu/data_raw` @ 50 Hz): fuses **only** gyroscope yaw rate $\omega_z$ (transformed from `imu_link` to `base_footprint` via static TF).
- **Process Noise Covariance $Q$ (diagonal, per second):** $Q_x = Q_y = Q_\psi = Q_{v_y} = 0.005$, $Q_{v_x} = 0.025$, $Q_{\omega_z} = 0.040$ — sized to track `±2.0 m/s²` linear and `±4.0 rad/s²` angular ramps with negligible phase lag while keeping pose error under `2.5 cm` RMSE over 10 m even during high-speed skid-steer lane switches.

---

## 5. Control System Design (Sections 5.5 & 9.1.7)

Implemented in `control_node.py` at `50 Hz` using a **hierarchical hybrid controller** (nonlinear geometric tracking + feedforward curvature S-curve + 9-state supervisory FSM):

### 5.1 Lane-Following Controller (`LANE_FOLLOW` / `LANE_SETTLE`)

A **Stanley-inspired nonlinear lateral + heading feedback law with EKF yaw-rate damping**:

$$\omega_{\text{des}} = k_\psi\, e_\psi + k_w \operatorname{atan2}\!\left(k_e\, e_y,\; \max(v_{\text{ekf}}, 0) + k_{\text{soft}}\right) - k_{d,\text{yaw}}\,\omega_{\text{ekf}}$$

Coupled with an **error-adaptive longitudinal velocity law** (with small noise deadband `5 mm` / `0.015 rad` so straight cruise stays at `v_cruise`, while large errors slow smoothly) and a **square-root finish braking envelope**:

$$v_{\text{target}} = \min\!\left(\max\!\left(v_{\min},\; \frac{v_{\text{cruise}}}{1 + s_y \max(0, |e_y| - 0.005) + s_\psi \max(0, |e_\psi| - 0.015)}\right),\; \sqrt{2 a_{\text{dec}}\, d_{\text{rem}}}\right)$$

### 5.2 Autonomous Lane-Switching Trajectory & Controller (`SWITCH_TRANSITION`)

Triggered strictly by `/perception/obstacle_state.detected == True` (zero hardcoded obstacle coordinates). In the lane-aligned EKF frame $(s_{\text{sw}}, d_{\text{sw}})$ latched at transition start, the controller tracks a **skewed-cosine S-curve** over length $L_{\text{sw}}$:

$$u = \operatorname{clamp}\!\left(\frac{s_{\text{sw}}}{L_{\text{sw}}},\; 0,\; 1\right), \qquad w(u) = 1 - (1 - u)^q \;\;(q \ge 1), \qquad f(u) = \frac{1 - \cos(\pi w(u))}{2}$$

$$d_{\text{ref}}(s) = d_0 + (d_{\text{target}} - d_0) f(u), \qquad \psi_{\text{ref}}(s) = \arctan\!\left(d'_{\text{ref}}(s)\right), \qquad \kappa_{\text{ref}}(s) = \frac{d''_{\text{ref}}(s)}{\left(1 + d'_{\text{ref}}(s)^2\right)^{3/2}}$$

The skewness exponent $q > 1$ (`1.45` safe, `1.36` fast) completes lateral clearance early before the obstacle front face and flattens approach curvature near $u \to 1$ to keep the front bumper clear of the outer boundary tape. The steering command combines **4WD skid-steer ICR-scaled curvature feedforward** ($\chi_{\text{ff}} = \texttt{switch\_ff\_scale} = 1.22$, compensating for lateral tire scrub $b_{\text{eff}} > b$) with **critically-damped Stanley feedback + yaw-rate damping**:

$$\omega_{\text{des}} = \chi_{\text{ff}}\, v_{\text{ekf}}\,\kappa_{\text{ref}}(s) + k_{\psi,\text{sw}}(\psi_{\text{ref}} - \psi_{\text{est}}) + k_{w,\text{sw}}\operatorname{atan2}\!\left(k_{e,\text{sw}}(d_{\text{ref}} - d_{\text{est}}),\; \max(v_{\text{ekf}}, 0) + k_{\text{soft}}\right) - k_{d,\text{yaw,sw}}\,\omega_{\text{ekf}}$$

For $u \ge 0.55$ (fast mode), when camera target-lane confidence $\ge 0.45$ and EKF-vs-camera agreement $\le 0.12\text{ m}$, $(d_{\text{est}}, \psi_{\text{est}})$ blends linearly from EKF to camera measurements so the handover into `LANE_SETTLE` is smooth with $< 6\text{ mm}$ overshoot.

## 5.3 Tuned Mode Parameters Comparison (Hardware vs. Finalized Gazebo Profiles)

Hardware and Gazebo Harmonic maintain separate parameter files because the physical ESP32 compensates 4WD skid-steer scrub internally (`EFFECTIVE_TRACK_WIDTH_M = 0.4289 m` + 50 Hz gyro-lead loop on Hiwonder `0x33`) with a `25°` VL53L0X (`1.08 / 1.28 m` Task 2 trigger), whereas Gazebo `DiffDrive` uses nominal `b = 0.2570 m` with low actuator lag and a `16°` ToF cone (`1.00 / 1.10 m` Task 2 trigger below the `1.19 m` floor ray):

| Parameter | HW Safe (`amr_robot/config/safe_mode.yaml`) | HW Fast (`amr_robot/config/fast_mode.yaml`) | Sim Safe (`amr_sim/config/sim_safe_mode.yaml`) | Sim Fast (`amr_sim/config/sim_fast_mode.yaml`) |
|---|---:|---:|---:|---:|
| Cruise speed `v_cruise` | `0.55 m/s` | `0.80 m/s` *(0.74 validated)* | `0.55 m/s` | `0.80 m/s` |
| Switch speed `v_switch` | `0.36 m/s` | `0.65 m/s` *(0.58 validated)* | `0.36 m/s` | `0.65 m/s` |
| Max linear accel / decel | `1.20 / 1.50 m/s²` | `2.60 / 2.00 m/s²` | `1.20 / 1.50 m/s²` | `1.80 / 2.00 m/s²` |
| Max angular accel / vel | `2.80 rad/s²` / `1.60 rad/s` | `6.50 rad/s²` / `2.20 rad/s` | `2.80 rad/s²` / `1.60 rad/s` | `3.50 rad/s²` / `3.00 rad/s` |
| Lane-follow `(k_psi, k_e, k_w, k_soft, k_d_yaw)` | `(1.9, 1.2, 1.0, 0.15, 0.42)` | `(2.5, 2.4, 1.0, 0.15, 0.38)` | `(1.9, 1.6, 1.0, 0.20, 0.18)` | `(2.3, 2.6, 1.3, 0.20, 0.22)` |
| Switch `(L_sw, q, hold_s, ff_scale, lead_s)` | `(1.55 m, 1.40, 0.06 s, 0.95, 0.09 s)` | `(1.18 m, 1.35, 0.02 s, 1.02, 0.05 s)` | `(1.38 m, 1.45, 0.05 s, 1.18, 0.02 s)` | `(1.24 m, 1.44, 0.04 s, 1.22, 0.03 s)` |
| Switch gains `(k_psi, k_e, k_w, k_d_yaw)` | `(1.9, 1.2, 0.9, 0.55)` | `(2.2, 1.5, 1.0, 0.42)` | `(3.4, 2.4, 1.6, 0.14)` | `(5.2, 2.4, 1.6, 0.20)` |
| Camera blend start `switch_blend_start_u` | `0.70` | `0.50` | `0.60` | `0.55` |
| Task 2 `hard_estop_dist_m` / `target_blocked` | `0.25 m` / `0.42 m` | `0.00 m` / `0.35 m` | `0.25 m` / `0.42 m` | **`0.18 m`** / `0.45 m` |
| Settle gate `(dist, min_time, epsi_tol)` | `(0.40 m, 0.50 s, 0.05 rad)` | `(0.18 m, 0.18 s, 0.07 rad)` | `(0.35 m, 0.40 s, 0.06 rad)` | `(0.22 m, 0.20 s, 0.07 rad)` |

*(Historical Gazebo benchmarks archived in `benchmark_summary_historical_095_035.csv` used earlier `0.35/0.25` and `0.95/0.60 m/s` profiles before synchronizing simulation speeds to the physical hardware envelope.)*

### 5.4 Wheel Radius & Zero Double-Calibration Architecture (ESP32 vs. ROS 2)
On physical hardware, `esp32_firmware/amr_esp32_firmware/config.h` retains `WHEEL_RADIUS_M = 0.04157 m` paired strictly with `HIWONDER_CMD_PER_RPM = 0.228` for internal motor speed feedforward/trim, while transmitting **raw polarity-normalized encoder ticks** in `TEL`. On the Raspberry Pi 4, `esp32_bridge_node` integrates `/wheel/odom_unfiltered` directly from raw ticks using `encoder_calib.yaml` (`r_L = 0.042322 m`, `r_R = 0.042342 m`, `b_eff = 0.4289 m`, validated to `-1 cm` over `8.0 m`), and `encoder_filter_node` leaves `linear_scale = 1.0` and `angular_scale = 1.0` — ensuring **zero double calibration**.

### 5.4 Supervisory Finite State Machine (9 States)

```mermaid
stateDiagram-v2
    [*] --> WAIT_SENSORS
    WAIT_SENSORS --> LANE_FOLLOW : All streams fresh & valid
    LANE_FOLLOW --> SWITCH_INITIATE : Task 2 ToF obs detected
    SWITCH_INITIATE --> SWITCH_TRANSITION : Active lane flipped & hold elapsed
    SWITCH_TRANSITION --> LANE_SETTLE : u >= 0.96 & camera target lock
    LANE_SETTLE --> LANE_FOLLOW : Settled within |e_y|<=3.5cm, |e_psi|<=4deg
    LANE_FOLLOW --> FINISH_COAST : Tape ends & d_rem <= coast_zone
    LANE_SETTLE --> FINISH_COAST : Tape ends & d_rem <= coast_zone
    FINISH_COAST --> FINISHED : d_rem <= 0.02 m
    LANE_FOLLOW --> FINISHED : d_rem <= 0.02 m
    LANE_FOLLOW --> SAFE_STOP : Sensor stale / EKF cov high / lane lost
    LANE_FOLLOW --> EMERGENCY_STOP : Task 1 obs or dist < hard_estop_dist
    SWITCH_TRANSITION --> EMERGENCY_STOP : Target lane blocked or hard_estop
    SWITCH_TRANSITION --> SAFE_STOP : Lateral bound / timeout / lane loss
```

---

## 6. ROS 2 Software Architecture & Live Demo Guide (Sections 5.6 & 9.1.2, 9.1.8)

### 6.1 Node & Topic Graph

```mermaid
flowchart LR
    GZ["Gazebo Harmonic\n(DiffDrive, OV5647, IMU, ToF)"] <--> BR["ros_gz_bridge\n(/clock, /cmd_vel, sensors)"]
    BR -->|"/camera/image_raw\n/camera/camera_info"| LN["lane_node\n(OpenCV BEV)"]
    BR -->|"/tof/range"| ON["obstacle_node\n(Median + Hysteresis)"]
    BR -->|"/wheel/odom_raw\n/imu/data_raw"| EKF["ekf_filter_node\n(robot_localization)"]
    BR -->|"/joint_states"| RSP["robot_state_publisher\n(/tf_static, /tf joints)"]
    LN -->|"/perception/lane_state"| CN["control_node\n(Stanley + S-Curve FSM)"]
    ON -->|"/perception/obstacle_state"| CN
    EKF -->|"/odometry/filtered\n/tf (odom->base_footprint)"| CN
    CN -->|"/cmd_vel"| BR
    CN -->|"/task/active_lane"| LN
    LN -->|"/perception/debug_image"| RV["RViz2 Demo\n(sim_demo.rviz)"]
    EKF --> VIZ["env_viz_node"]
    LN --> VIZ
    ON --> VIZ
    CN --> VIZ
    VIZ -->|"/viz/environment_markers\n/viz/ekf_path, /viz/raw_odom_path"| RV
```

### 6.2 How to Launch & Demonstrate for Examiners (Sections 5.6 & 8)

```bash
cd ~/MCT443s-AMR-Project/ros2_ws
colcon build --symlink-install
source install/setup.bash

# 1. Full visual demo with Gazebo + RViz2 (live BEV camera, 3D lane corridor, obstacle box, EKF vs raw path)
ros2 launch amr_sim sim.launch.py task:=2 mode:=fast rviz:=true

# 2. Task 1 fast mode demo
ros2 launch amr_sim sim.launch.py task:=1 mode:=fast rviz:=true

# 3. Disturbance recovery demo (spawn robot +3 cm off-center & -5 deg heading)
ros2 launch amr_sim sim.launch.py task:=1 mode:=safe spawn_y:=0.03 spawn_yaw:=-0.087 rviz:=true

# 4. Inspect live ROS 2 node/topic graph & communication (in a second terminal)
source ~/MCT443s-AMR-Project/ros2_ws/install/setup.bash
rqt_graph
ros2 topic hz /perception/lane_state /perception/obstacle_state /odometry/filtered /cmd_vel
ros2 topic echo /control/state
```
