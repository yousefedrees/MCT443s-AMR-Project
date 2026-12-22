function scen = task1_scenarios(name)
%TASK1_SCENARIOS Configurable test scenarios for Task 1 (10 m single lane).
%   All fields are numeric scalars/fixed-size arrays for Simulink Bus typing.
%   Note: Both Task 1 and Task 2 share the exact same ScenParamsBus schema so
%   shared perception/odom subsystems work identically in both models.

if nargin < 1 || isempty(name)
    name = 'nominal_disturbance';
end

scen = struct();
% Initial pose [m, m, rad] and active lane (+1 Right = y=0, -1 Left = y=0.40)
scen.x0                         = 0.0;
scen.y0                         = 0.0;
scen.psi0                       = 0.0;
scen.start_lane                 = 1.0;

% Simulation horizon [s]
scen.t_stop                     = 24.0;

% Noise & environment toggles
scen.enable_noise               = 0.0;
scen.enable_finish_tape_loss    = 1.0;   % Simulate BEV tape end at x > 9.68 m
scen.odom_switch_slip_rate_mps  = 0.0;
scen.odom_switch_slip_max_m     = 0.0;

% Obstacles (up to 4 x [xc, yc, lx, wy]; unused rows = 0; used in Task 2 & T1 E-stop)
scen.obstacles                  = zeros(4, 4);

% Task 1 direct obstacle E-stop test
scen.t1_obs_enable              = 0.0;
scen.t1_obs_x_front_m           = 3.0;

% Fault injection flags (active during [fault_t_start_s, fault_t_end_s])
scen.fault_t_start_s            = 5.0;
scen.fault_t_end_s              = 6.5;
scen.fault_lane_nan_en          = 0.0;
scen.fault_lane_drop_en         = 0.0;
scen.fault_lane_freeze_en       = 0.0;
scen.fault_odom_freeze_en       = 0.0;
scen.fault_odom_cov_en          = 0.0;
scen.fault_imu_drop_en          = 0.0;
scen.fault_odom_nan_en          = 0.0;
scen.fault_tof_spike_en         = 0.0;
scen.fault_tof_spike_t_s        = 2.0;
scen.fault_tof_spike_dur_s      = 0.03;  % Single-frame glitch (must be rejected)
scen.fault_tof_spike_dist_m     = 0.45;
scen.fault_tof_nan_en           = 0.0;
scen.fault_tof_freeze_en        = 0.0;

switch lower(name)
    case 'centered'
        % Clean centered start (0 offset) with light realistic sensor noise
        scen.enable_noise = 1.0;

    case 'centered_clean'
        % Ideal deterministic centered start
        scen.enable_noise = 0.0;

    case 'disturbance_std'
        % Matches Gazebo README demo: spawn_y = +0.03 m, spawn_yaw = -0.087 rad (-5 deg)
        scen.y0 = 0.030;
        scen.psi0 = -deg2rad(5.0);
        scen.enable_noise = 0.0;

    case 'disturbance_lat_only'
        % Pure lateral step offset (4.0 cm right, matching HW Trial 2)
        scen.y0 = -0.040;
        scen.psi0 = 0.0;
        scen.enable_noise = 0.0;

    case 'disturbance_noisy'
        % Combined offset (+3 cm, -5 deg) + realistic camera/EKF sensor noise
        scen.y0 = 0.030;
        scen.psi0 = -deg2rad(5.0);
        scen.enable_noise = 1.0;

    case 'nominal_disturbance'
        % Mild practical launch misalignment (+2.5 cm, -3 deg) + noise
        scen.y0 = 0.025;
        scen.psi0 = -deg2rad(3.0);
        scen.enable_noise = 1.0;

    case 'obstacle_estop'
        % Task 1 obstacle placed at x = 4.0 m -> verify latched EMERGENCY_STOP
        scen.t1_obs_enable = 1.0;
        scen.t1_obs_x_front_m = 4.0;
        scen.t_stop = 15.0;

    case 'fault_lane_nan'
        % Inject NaN on /perception/lane_state at t = 4.0..5.0 s -> SAFE_STOP
        scen.fault_lane_nan_en = 1.0;
        scen.fault_t_start_s = 4.0;
        scen.fault_t_end_s = 5.0;
        scen.t_stop = 10.0;

    case 'fault_lane_dropout'
        % Sustained confidence drop (0.8 s > 0.25 s grace) -> SAFE_STOP
        scen.fault_lane_drop_en = 1.0;
        scen.fault_t_start_s = 4.0;
        scen.fault_t_end_s = 5.0;
        scen.t_stop = 10.0;

    case 'fault_lane_brief_glitch'
        % Brief 0.15 s confidence drop (< 0.25 s grace) -> slows, then recovers!
        scen.fault_lane_drop_en = 1.0;
        scen.fault_t_start_s = 4.0;
        scen.fault_t_end_s = 4.15;
        scen.t_stop = 22.0;

    case 'fault_lane_stale'
        % Freeze lane stream for 1.5 s (> lane_timeout_s) -> SAFE_STOP
        scen.fault_lane_freeze_en = 1.0;
        scen.fault_t_start_s = 4.0;
        scen.fault_t_end_s = 5.5;
        scen.t_stop = 10.0;

    case 'fault_imu_dropout'
        % Independent raw IMU liveness loss -> SAFE_STOP
        scen.fault_imu_drop_en = 1.0;
        scen.fault_t_start_s = 4.0;
        scen.fault_t_end_s = 5.0;
        scen.t_stop = 10.0;

    case 'fault_odom_cov'
        % EKF covariance blow-up (> max_ekf_vx_cov) -> SAFE_STOP
        scen.fault_odom_cov_en = 1.0;
        scen.fault_t_start_s = 4.0;
        scen.fault_t_end_s = 5.0;
        scen.t_stop = 10.0;

    otherwise
        error('Unknown Task 1 scenario "%s".', name);
end
end
