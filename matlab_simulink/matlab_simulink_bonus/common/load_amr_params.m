function [robot, track, plant, sensor, ctrl, pid] = load_amr_params(mode, plant_profile)
%LOAD_AMR_PARAMS Single source of truth for MCT443s AMR Simulink parameters.
%   Every physical, sensor, track, and controller parameter is sourced directly
%   from the existing repository (URDF, YAML configs, SDF worlds, ESP32
%   firmware, and validation reports). All values are SI units (m, kg, s, rad)
%   under ROS REP-103 (+X forward, +Y left, +Z up).
%
%   Usage:
%       [robot, track, plant, sensor, ctrl, pid] = load_amr_params()
%       [robot, track, plant, sensor, ctrl, pid] = load_amr_params('safe', 'hardware')
%       [robot, track, plant, sensor, ctrl, pid] = load_amr_params('fast', 'hardware')
%       [robot, track, plant, sensor, ctrl, pid] = load_amr_params('fast_gazebo', 'gazebo')
%
%   Modes (ctrl):
%       'safe'        - Committed ros2_ws/.../config/safe_mode.yaml (HW-validated)
%       'fast'        - Committed ros2_ws/.../config/fast_mode.yaml (HW-validated)
%       'safe_gazebo' - Earlier Gazebo-tuned safe profile (math doc Sec. 5.3)
%       'fast_gazebo' - Earlier Gazebo-tuned fast profile (math doc Sec. 5.3)
%       'safe_tuned'  - Role 5 Simulink-refined safe recommendation (filled after tuning)
%       'fast_tuned'  - Role 5 Simulink-refined fast recommendation (filled after tuning)
%
%   Plant profiles (plant, sensor):
%       'hardware'           - Physical 4WD robot w/ ESP32 gyro-lead inner loop (VL53L0X 25 deg)
%       'hardware_raw_lag'   - Physical 4WD robot pre-gyro-lead lag stress test (tau_w = 0.35 s)
%       'hardware_trackfit'  - Physical 4WD robot w/ fitted Task 2 yaw lag (tau_w = 0.29 s)
%       'hardware_fopdt'     - Explicit FOPDT dead time (L_v=0.12, tau_v=0.10, L_w=0.08, tau_w=0.12 s)
%       'hardware_fopdt_sag' - FOPDT + late-session battery sag (v_lin_max=0.68 m/s)
%       'gazebo'             - Gazebo Harmonic DiffDrive + VL53L1X 16 deg cone

if nargin < 1 || isempty(mode)
    mode = 'safe';
end
if nargin < 2 || isempty(plant_profile)
    plant_profile = 'hardware';
end

%% 1. Robot Physical Geometry (urdf/properties.xacro & robot_physical_parameters.yaml)
robot = struct();
robot.length_m              = 0.3850;   % Overall length (chassis plates 0.380 m)
robot.width_m               = 0.2950;   % Overall width across wheel sidewalls (<= 0.300 m)
robot.height_m              = 0.2415;   % Overall height
robot.chassis_length_m      = 0.3800;   % Acrylic plate length [-0.190, +0.190]
robot.chassis_width_m       = 0.2700;   % Acrylic/PLA body width [-0.135, +0.135]
robot.wheelbase_m           = 0.1800;   % Front-to-rear axle distance (X = +/-0.090 m)
robot.wheel_sep_nom_m       = 0.2570;   % Nominal geometric track width (Y = +/-0.1285 m)
robot.wheel_sep_eff_m       = 0.4289;   % Calibrated 4WD rolling b_eff (encoder_calib.yaml, Eb=1.6688)
robot.wheel_radius_nom_m    = 0.0420;   % CAD loaded effective wheel radius (84 mm OD)
robot.wheel_radius_left_m   = 0.042322; % Calibrated physical left radius (encoder_calib.yaml)
robot.wheel_radius_right_m  = 0.042342; % Calibrated physical right radius (encoder_calib.yaml)
robot.wheel_radius_fw_m     = 0.04157;  % Note: ESP32 config.h still stores earlier 2 m value
robot.wheel_tread_width_m   = 0.0275;   % Primary tread contact width
robot.wheel_tire_width_m    = 0.0380;   % Full tire sidewall width
robot.wheel_outer_half_y_m  = 0.5 * robot.wheel_sep_nom_m + 0.5 * robot.wheel_tire_width_m; % 0.1475 m
robot.mass_kg               = 3.553;    % Total 8-link CAD mass
robot.izz_chassis_kgm2      = 0.05242553; % chassis_link I_zz
robot.izz_total_kgm2        = 0.059;    % Approximate total I_zz about base_link (math doc Sec. 2.5)
robot.encoder_ppr           = 1500.0;   % GA25-370 1:34 quadrature ticks/wheel rev
robot.motor_no_load_rpm     = 250.0;    % JGA25-370 12V
robot.motor_no_load_mps     = 1.10;     % 26.18 rad/s * 0.0420 m
robot.motor_rated_torque_nm = 0.422;    % 4.3 kg*cm per motor
robot.motor_stall_torque_nm = 0.883;    % 9.0 kg*cm per motor

% Sensor mounting offsets in base_footprint [m]
robot.cam_x_m    = 0.1764;
robot.cam_y_m    = 0.0004;
robot.cam_z_m    = 0.2038;
robot.cam_tilt_deg = 30.0;
robot.tof_x_m    = 0.1820;
robot.tof_y_m    = 0.0000;
robot.tof_z_m    = 0.17505;
robot.imu_x_m    = 0.0000;
robot.imu_y_m    = 0.0000;
robot.imu_z_m    = 0.1150;

%% 2. Track Geometry (Official PDF pp. 2-3 & task1_lane.sdf / task2_obstacles.sdf)
track = struct();
track.length_m              = 10.0;     % Official straight track length
track.lane_width_m          = 0.40;     % Center-to-center black tape spacing
track.tape_width_m          = 0.02;     % Matte black electrical tape width
track.tape_end_x_m          = 10.20;    % 0.20 m lead-out in Gazebo SDF
track.bev_x_min_m           = 0.31;     % lane_vision.yaml near BEV cutoff
track.bev_x_max_m           = 1.47;     % lane_vision.yaml far BEV cutoff
track.bev_y_half_m          = 0.36;     % Task 1 default (0.42 in Task 2 via core.launch.py)
track.y_right_lane_m        = 0.00;     % active_lane = +1 (Right)
track.y_left_lane_m         = 0.40;     % active_lane = -1 (Left)
% Inner edges of outer black tape (wheel contact checks, Sec. 7.2)
track.t1_y_right_inner_m    = -0.5 * track.lane_width_m + 0.5 * track.tape_width_m; % -0.190 m
track.t1_y_left_inner_m     = +0.5 * track.lane_width_m - 0.5 * track.tape_width_m; % +0.190 m
track.t2_y_right_inner_m    = -0.190;   % Right outer tape at y = -0.20 m
track.t2_y_left_inner_m     = +0.590;   % Left outer tape at y = +0.60 m
% Nominal static margins when centered (psi = 0)
track.margin_tape_center_m  = 0.200 - robot.wheel_outer_half_y_m; % 0.0525 m
track.margin_tape_inner_m   = 0.190 - robot.wheel_outer_half_y_m; % 0.0425 m

%% 3. Minimal Role-5-Scoped Plant & Sensor Parameters
% Note: Role 4 owns full dynamic derivation & EKF (amr_kinematics.slx, ekf_fusion_eval.m).
% This minimal plant captures 4WD skid-steer IK/FK, steering-priority clamping,
% first-order actuator lag, and velocity/acceleration saturation.
plant = struct();
sensor = struct();

% Common rates (all exact integer multiples of FixedStep = 1/300 s)
sensor.rate_cam_hz          = 30.0;     % /perception/lane_state (Ts = 1/30 s)
sensor.rate_tof_hz          = 30.0;     % /tof/range (Ts = 1/30 s)
sensor.rate_obs_hz          = 25.0;     % /perception/obstacle_state (Ts = 1/25 s)
sensor.rate_odom_hz         = 50.0;     % /odometry/filtered (Ts = 1/50 s)
sensor.rate_ctrl_hz         = 50.0;     % control_node (Ts = 1/50 s)
sensor.rate_active_lane_hz  = 20.0;     % /task/active_lane (Ts = 1/20 s)

% Lane perception EMA & noise (lane_vision.yaml & Task 1 HW report)
sensor.lane_ema_alpha       = 0.75;
sensor.lane_ey_noise_std_m  = 0.0020;   % 2 mm representative BEV jitter (zeroed in deterministic runs)
sensor.lane_epsi_noise_rad  = 0.0040;   % ~0.23 deg representative heading jitter
sensor.lane_nom_conf        = 0.85;     % Nominal confidence on clean dual/triple tape
sensor.lane_lost_x_m        = 9.68;     % BEV tape loss near end (control_node.py line 900)
sensor.lane_lost_timeout_s  = 0.50;     % lane_vision.yaml

% EKF/odom representative noise (imu_calib.yaml & Gazebo/HW reports)
sensor.odom_vx_noise_std    = 0.005;    % [m/s]
sensor.odom_wz_noise_std    = 0.002;    % [rad/s]
sensor.odom_pos_noise_std   = 0.002;    % [m]
sensor.odom_yaw_noise_std   = 0.002;    % [rad]
sensor.odom_nom_vx_cov      = 6.5e-4;   % Task 1 HW report Sec. 2
sensor.odom_nom_wz_cov      = 2.885e-7; % imu_calib.yaml / Task 1 HW report
sensor.odom_switch_slip_m   = 0.0;      % Optional 4WD lateral slip offset accumulated over switch [m]

% ObstacleFilter defaults (obstacle_node.py)
sensor.obs_detect_dist_m    = 0.60;     % Task 1 default; overridden in Task 2 scenarios
sensor.obs_clear_dist_m     = 0.80;
sensor.obs_spike_thresh_m   = 0.25;
sensor.obs_confirm_samples  = 7.0;      % obstacle_node.py line 62 (downward confirmation)
sensor.obs_confirm_tol_m    = 0.18;     % obstacle_node.py line 63
sensor.obs_timeout_s        = 0.25;     % obstacle_node.py line 65

% Default steering-priority clamping (ESP32 amr_esp32_firmware.ino lines 599-602)
plant.dv_turn_max_mps       = 0.75;
plant.r_wheel_m             = 0.5 * (robot.wheel_radius_left_m + robot.wheel_radius_right_m);
plant.b_cmd_m               = robot.wheel_sep_eff_m; % Track width assumed by ESP32 IK
plant.b_true_m              = robot.wheel_sep_eff_m; % True effective skid-steer track width
plant.use_steer_priority    = 1.0;
plant.delay_v_s             = 0.0;  % Pure linear actuator dead time L_v [s] (0 = lumped)
plant.delay_w_s             = 0.0;  % Pure yaw actuator dead time L_w [s] (0 = lumped)

switch lower(plant_profile)
    case 'hardware'
        % Grounded in bench_step_*.csv (L+tau = 0.220 s), Task 1/2 HW reports
        % (140-240 ms turn-in w/ ESP32 gyro-lead; ~0.76 m/s steady ceiling,
        % Trial 7 95th-pct 0.844 m/s -> 0.85 m/s single-wheel outer peak).
        plant.tau_v_s        = 0.22;
        plant.tau_w_s        = 0.20;
        plant.v_lin_max_mps  = 0.76;    % Loaded straight-line floor ceiling (Trial 7)
        plant.v_wheel_max_mps= 0.88;    % Outer-wheel peak speed under loaded turn
        plant.w_max_radps    = 3.50;    % config.h MAX_CMD_ANGULAR_RADPS
        plant.a_lin_max_mps2 = 2.60;    % Effective floor traction/command cap
        plant.a_lin_min_mps2 = -2.50;
        plant.a_ang_max_radps2 = 6.50;
        plant.a_wheel_max_mps2 = 8.00;  % config.h MAX_WHEEL_ACCEL_MPS2
        % VL53L0X real sensor (tof_calib.yaml: fixed 25 deg cone, 0.03-1.20 m)
        sensor.tof_fov_rad      = deg2rad(25.0);
        sensor.tof_min_range_m  = 0.03;
        sensor.tof_max_range_m  = 1.25; % Floor ray ~1.19 m; clear returns +inf -> max_range
        sensor.tof_noise_std_m  = 0.008;
        sensor.tof_n_rays       = 9.0;

    case 'hardware_trackfit'
        % Same as hardware, using 1st-order Task 2 Run 17/19 fitted yaw lag (0.29 s)
        [~, ~, plant, sensor, ~, ~] = load_amr_params(mode, 'hardware');
        plant.tau_w_s = 0.29;

    case 'hardware_raw_lag'
        % Pre-gyro-lead Hiwonder 0x33 lag stress test (Task 1 HW report: ~0.35 s)
        [~, ~, plant, sensor, ~, ~] = load_amr_params(mode, 'hardware');
        plant.tau_w_s = 0.35;

    case 'hardware_fopdt'
        % Explicit First-Order Plus Dead-Time (FOPDT) from fig0 bench step fits:
        %   bench_step_015/035/050 median: L_v = 0.12 s, tau_v = 0.10 s (sum = 0.22 s)
        %   yaw split (with ESP32 gyro-lead): L_w = 0.08 s, tau_w = 0.12 s (sum = 0.20 s)
        [~, ~, plant, sensor, ~, ~] = load_amr_params(mode, 'hardware');
        plant.delay_v_s = 0.12;
        plant.tau_v_s   = 0.10;
        plant.delay_w_s = 0.08;
        plant.tau_w_s   = 0.12;

    case 'hardware_fopdt_sag'
        % FOPDT + late-session battery voltage sag (matches HW Run #24 slowdown)
        [~, ~, plant, sensor, ~, ~] = load_amr_params(mode, 'hardware_fopdt');
        plant.v_lin_max_mps   = 0.68;
        plant.v_wheel_max_mps = 0.80;

    case 'gazebo'
        % Gazebo Harmonic DiffDrive (gazebo_plugins.xacro) + VL53L1X 16 deg cone
        plant.r_wheel_m      = robot.wheel_radius_nom_m; % 0.0420 m
        plant.b_cmd_m        = robot.wheel_sep_nom_m;    % 0.2570 m (DiffDrive plugin)
        plant.b_true_m       = 1.22 * robot.wheel_sep_nom_m; % ~0.3135 m (matches ff_scale=1.22)
        plant.tau_v_s        = 0.04;
        plant.tau_w_s        = 0.06;
        plant.v_lin_max_mps  = 1.05;
        plant.v_wheel_max_mps= 1.10;
        plant.w_max_radps    = 3.50;
        plant.a_lin_max_mps2 = 1.80;
        plant.a_lin_min_mps2 = -2.00;
        plant.a_ang_max_radps2 = 3.50;
        plant.a_wheel_max_mps2 = 10.0;
        % VL53L1X simulated in Gazebo (gazebo_plugins.xacro)
        sensor.tof_fov_rad      = deg2rad(16.0);
        sensor.tof_min_range_m  = 0.04;
        sensor.tof_max_range_m  = 4.00;
        sensor.tof_noise_std_m  = 0.005;
        sensor.tof_n_rays       = 9.0;

    otherwise
        error('Unknown plant_profile "%s".', plant_profile);
end

%% 4. Controller Parameters (exact ROS 2 control_node.py schema, numeric scalars)
ctrl = struct();
ctrl.ctrl_type                  = 1.0;   % 1 = Stanley + yaw damping, 2 = Classical PID (Task 1)
ctrl.control_rate_hz            = 50.0;
ctrl.active_lane_rate_hz        = 20.0;
ctrl.enable_lane_switch         = 0.0;   % 0 = Task 1, 1 = Task 2

% Course completion
ctrl.target_distance_m          = 10.02;
ctrl.finish_stop_tol_m          = 0.02;
ctrl.finish_coast_zone_m        = 0.65;
ctrl.finish_decel_m_s2          = 1.30;
ctrl.brake_after_target         = 1.0;

% Linear velocity profile (safe_mode.yaml defaults)
ctrl.v_cruise                   = 0.55;
ctrl.v_min                      = 0.10;
ctrl.v_switch                   = 0.36;
ctrl.speed_scale_ey             = 5.0;
ctrl.speed_scale_epsi           = 1.5;

% Stanley + yaw-rate damping gains (safe_mode.yaml)
ctrl.k_psi                      = 1.9;
ctrl.k_e                        = 1.2;
ctrl.k_w                        = 1.0;
ctrl.k_soft                     = 0.15;
ctrl.k_d_yaw                    = 0.42;
ctrl.k_psi_coast                = 1.9;

% Kinematic & dynamic command limits
ctrl.max_lin_accel              = 1.20;
ctrl.max_lin_decel              = 1.50;
ctrl.max_ang_accel              = 2.80;
ctrl.max_ang_vel                = 1.60;

% Safety monitoring thresholds
ctrl.min_confidence             = 0.30;
ctrl.confidence_grace_s         = 0.25;
ctrl.lane_timeout_s             = 0.65;
ctrl.odom_timeout_s             = 0.25;
ctrl.obstacle_timeout_s         = 0.50;
ctrl.require_obstacle_topic     = 1.0;
ctrl.obstacle_stop_dist_m       = 0.35;
ctrl.max_ekf_vx_cov             = 0.02;
ctrl.max_ekf_wz_cov             = 0.02;
ctrl.latch_emergency_stop       = 1.0;

% Task 2 lane-switching parameters (safe_mode.yaml + control_node.py defaults)
ctrl.lane_width_m               = 0.40;
ctrl.switch_length_m            = 1.55;
ctrl.adaptive_switch_plan       = 1.0;   % control_node.py default (not overridden in safe_mode.yaml)
ctrl.switch_v_min_mps           = 0.22;
ctrl.switch_length_min_m        = 1.05;
ctrl.switch_full_speed_dist_m   = 1.15;
ctrl.switch_tight_dist_m        = 0.58;
ctrl.switch_profile_skew        = 1.40;
ctrl.switch_initiate_hold_s     = 0.06;
ctrl.switch_ff_scale            = 0.95;
ctrl.switch_lead_s              = 0.09;  % control_node.py default (not overridden in safe_mode.yaml)
ctrl.k_psi_switch               = 1.9;
ctrl.k_e_switch                 = 1.2;
ctrl.k_w_switch                 = 0.9;
ctrl.k_d_yaw_switch             = 0.55;
ctrl.switch_blend_start_u       = 0.70;
ctrl.switch_blend_min_conf      = 0.45;
ctrl.switch_cam_agree_m         = 0.12;
ctrl.switch_complete_min_conf   = 0.45;
ctrl.switch_complete_ey_tol     = 0.08;
ctrl.switch_complete_epsi_tol   = 0.18;
ctrl.switch_lane_loss_timeout_s = 1.20;
ctrl.max_switch_time_s          = 16.0;
ctrl.max_switch_overshoot_m     = 0.55;
ctrl.hard_estop_dist_m          = 0.25;
ctrl.target_lane_check_lat_m    = 0.18;
ctrl.target_lane_blocked_dist_m = 0.42;
ctrl.min_switch_remaining_dist_m= 0.80;
ctrl.settle_dist_m              = 0.40;
ctrl.settle_min_time_s          = 0.50;
ctrl.max_settle_time_s          = 8.0;
ctrl.settle_ey_tol              = 0.035;
ctrl.settle_epsi_tol            = 0.05;

switch lower(mode)
    case 'safe'
        % Already matches committed ros2_ws/src/amr_robot/config/safe_mode.yaml

    case 'fast'
        % Committed ros2_ws/src/amr_robot/config/fast_mode.yaml (HW-validated Run #15-#19)
        ctrl.finish_coast_zone_m        = 0.70;
        ctrl.finish_decel_m_s2          = 1.85;
        ctrl.v_cruise                   = 0.74;
        ctrl.v_min                      = 0.12;
        ctrl.v_switch                   = 0.58;
        ctrl.speed_scale_ey             = 1.5;
        ctrl.speed_scale_epsi           = 0.6;
        ctrl.k_psi                      = 2.5;
        ctrl.k_e                        = 2.4;
        ctrl.k_w                        = 1.0;
        ctrl.k_soft                     = 0.15;
        ctrl.k_d_yaw                    = 0.38;
        ctrl.k_psi_coast                = 2.2;
        ctrl.max_lin_accel              = 2.60;
        ctrl.max_lin_decel              = 2.00;
        ctrl.max_ang_accel              = 6.50;
        ctrl.max_ang_vel                = 2.20;
        ctrl.lane_timeout_s             = 1.00;
        ctrl.switch_length_m            = 1.18;
        ctrl.adaptive_switch_plan       = 0.0;
        ctrl.switch_profile_skew        = 1.35;
        ctrl.switch_initiate_hold_s     = 0.02;
        ctrl.switch_ff_scale            = 1.02;
        ctrl.switch_lead_s              = 0.05;
        ctrl.k_psi_switch               = 2.2;
        ctrl.k_e_switch                 = 1.5;
        ctrl.k_w_switch                 = 1.0;
        ctrl.k_d_yaw_switch             = 0.42;
        ctrl.switch_blend_start_u       = 0.50;
        ctrl.switch_cam_agree_m         = 0.18;
        ctrl.switch_complete_epsi_tol   = 0.16;
        ctrl.max_switch_time_s          = 12.0;
        ctrl.max_switch_overshoot_m     = 0.65;
        ctrl.hard_estop_dist_m          = 0.0; % Disabled in committed fast_mode.yaml (flagged!)
        ctrl.target_lane_blocked_dist_m = 0.35;
        ctrl.settle_dist_m              = 0.18;
        ctrl.settle_min_time_s          = 0.18;
        ctrl.max_settle_time_s          = 6.0;
        ctrl.settle_ey_tol              = 0.035;
        ctrl.settle_epsi_tol            = 0.07;

    case 'safe_gazebo'
        % Earlier Gazebo-tuned safe profile (MATHEMATICAL_MODELING_AND_ARCHITECTURE.md Sec. 5.3)
        ctrl.v_cruise                   = 0.35;
        ctrl.v_min                      = 0.08;
        ctrl.v_switch                   = 0.25;
        ctrl.k_psi                      = 1.6;
        ctrl.k_e                        = 2.0;
        ctrl.k_w                        = 1.0;
        ctrl.k_d_yaw                    = 0.15;
        ctrl.max_lin_accel              = 1.0;
        ctrl.max_lin_decel              = 1.5;
        ctrl.max_ang_accel              = 2.5;
        ctrl.max_ang_vel                = 1.2;
        ctrl.switch_length_m            = 1.40;
        ctrl.switch_profile_skew        = 1.45;
        ctrl.switch_initiate_hold_s     = 0.06;
        ctrl.switch_ff_scale            = 1.15;
        ctrl.switch_lead_s              = 0.0;
        ctrl.adaptive_switch_plan       = 0.0;
        ctrl.k_psi_switch               = 3.0;
        ctrl.k_e_switch                 = 3.0;
        ctrl.k_w_switch                 = 2.2;
        ctrl.k_d_yaw_switch             = 0.12;
        ctrl.switch_blend_start_u       = 0.70;
        ctrl.settle_dist_m              = 0.40;
        ctrl.settle_min_time_s          = 0.50;
        ctrl.settle_epsi_tol            = 0.07;

    case 'fast_gazebo'
        % Earlier Gazebo-tuned fast profile (MATHEMATICAL_MODELING_AND_ARCHITECTURE.md Sec. 5.3)
        ctrl.finish_coast_zone_m        = 0.70;
        ctrl.finish_decel_m_s2          = 1.85;
        ctrl.v_cruise                   = 0.95;
        ctrl.v_min                      = 0.12;
        ctrl.v_switch                   = 0.60;
        ctrl.speed_scale_ey             = 1.5;
        ctrl.speed_scale_epsi           = 0.6;
        ctrl.k_psi                      = 2.3;
        ctrl.k_e                        = 2.6;
        ctrl.k_w                        = 1.3;
        ctrl.k_d_yaw                    = 0.22;
        ctrl.max_lin_accel              = 1.80;
        ctrl.max_lin_decel              = 2.00;
        ctrl.max_ang_accel              = 3.50;
        ctrl.max_ang_vel                = 3.00;
        ctrl.switch_length_m            = 1.36;
        ctrl.switch_profile_skew        = 1.36;
        ctrl.switch_initiate_hold_s     = 0.05;
        ctrl.switch_ff_scale            = 1.22;
        ctrl.switch_lead_s              = 0.0;
        ctrl.adaptive_switch_plan       = 0.0;
        ctrl.k_psi_switch               = 5.6;
        ctrl.k_e_switch                 = 2.1;
        ctrl.k_w_switch                 = 1.5;
        ctrl.k_d_yaw_switch             = 0.20;
        ctrl.switch_blend_start_u       = 0.55;
        ctrl.settle_dist_m              = 0.22;
        ctrl.settle_min_time_s          = 0.20;
        ctrl.settle_epsi_tol            = 0.07;
        ctrl.hard_estop_dist_m          = 0.20;

    case 'safe_tuned'
        % Simulink-refined safe recommendation (verified on lumped & FOPDT plants):
        %   - k_soft: 0.15 -> 0.40 m/s (eliminates startup wrong-way kick & -4 cm FOPDT tape touch)
        %   - k_e_switch: 1.2 -> 1.5 (preserves switch gain after raising k_soft)
        %   - switch_blend_start_u: 0.70 -> 0.50 (earlier EKF->camera slip handover)
        %   - target_lane_blocked_dist_m: 0.42 -> 0.45 m
        %   - Explicit adaptive_switch_plan = true, switch_lead_s = 0.09 s
        ctrl.k_soft                     = 0.40;
        ctrl.k_e_switch                 = 1.5;
        ctrl.switch_blend_start_u       = 0.50;
        ctrl.target_lane_blocked_dist_m = 0.45;
        ctrl.adaptive_switch_plan       = 1.0;
        ctrl.switch_lead_s              = 0.09;
        ctrl.hard_estop_dist_m          = 0.25;

    case 'fast_tuned'
        % Simulink-verified fast recommendation (0 collisions & 0 touches across all
        % lumped, FOPDT, +/-6 cm EKF slip, late-battery sag, raw-lag & blocked-lane tests):
        %   1. k_soft: 0.15 -> 0.40 m/s (cuts T1 overshoot 10->2.8 mm, removes -4 cm tape touch)
        %   2. k_e_switch: 1.5 -> 3.0 (compensates for larger k_soft & eliminates +/-6 cm slip graze)
        %   3. switch_blend_start_u: 0.50 -> 0.40 (cancels 4WD lateral slip earlier)
        %   4. target_lane_blocked_dist_m: 0.35 -> 0.45 m (nearly 3x blocked-lane margin)
        %   5. hard_estop_dist_m: 0.0 -> 0.18 m (restores unconditional safety floor; 0 false trips)
        [~, ~, ~, ~, ctrl, ~] = load_amr_params('fast', plant_profile);
        ctrl.k_soft                     = 0.40;
        ctrl.k_e_switch                 = 3.0;
        ctrl.switch_blend_start_u       = 0.40;
        ctrl.target_lane_blocked_dist_m = 0.45;
        ctrl.hard_estop_dist_m          = 0.18;

    otherwise
        error('Unknown mode "%s".', mode);
end

%% 5. Classical PID Comparison Parameters (Task 1 benchmark vs. Stanley)
% Tuned via analysis/tune_controllers.m (ITAE + overshoot + lag-robustness grid
% search). Note: Because e_y / w = v0 / s^2 is already a Type-2 double
% integrator, Ki = 0 avoids triple-integrator conditional instability (a nonzero
% Ki = 0.15 variant is also explicitly evaluated in run_task1_simulations.m).
pid = struct();
pid.kp_y       = 2.00;   % Proportional gain on lateral error e_y [rad/(s*m)] (safe tuned)
pid.ki_y       = 0.00;   % Integral gain on e_y (with anti-windup) [rad/(s^2*m)]
pid.kd_y       = 3.50;   % Derivative gain on filtered e_y [rad/m]
pid.kp_psi     = 1.60;   % Heading stabilization term [1/s] (active when use_heading=1)
pid.d_tau_s    = 0.08;   % First-order derivative low-pass filter time constant [s]
pid.i_clamp    = 0.25;   % Anti-windup integrator clamp [rad/s]
pid.use_heading= 0.0;    % 0 = pure lateral PD/PID(e_y), 1 = PD/PID(e_y) + kp_psi*e_psi

if contains(lower(mode), 'fast')
    pid.kp_y   = 2.50;   % Fast tuned pure lateral PD/PID (tune_controllers.m)
    pid.ki_y   = 0.00;
    pid.kd_y   = 4.50;
    pid.kp_psi = 2.00;
end
end
