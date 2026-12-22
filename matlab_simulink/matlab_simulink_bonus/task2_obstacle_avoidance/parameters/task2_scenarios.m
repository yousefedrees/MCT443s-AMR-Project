function scen = task2_scenarios(name)
%TASK2_SCENARIOS Configurable scenarios for Task 2 (10 m two-lane + obstacles).
%   Shares the exact same numeric ScenParamsBus schema as task1_scenarios.m.
%
%   Official track (PDF pp. 2-3 & task2_obstacles.sdf):
%     - Right lane center (+1): y = 0.00 m (outer tape inner edge y = -0.190 m)
%     - Left  lane center (-1): y = 0.40 m (outer tape inner edge y = +0.590 m)
%     - Obstacle 1: Right lane at x = 4.0 m
%     - Obstacle 2: Left  lane at x = 8.0 m
%     - Obstacles matrix: 4x4 [xc, yc, lx, wy]; unused rows are all zeros.
%       (All positions and dimensions are configurable here — the controller
%        NEVER reads scen.obstacles; switching is 100% ToF-sensor-triggered.)

if nargin < 1 || isempty(name)
    name = 'official_sdf_022';
end

scen = task1_scenarios('centered_clean'); % Start from identical field schema
scen.t_stop = 26.0;
scen.start_lane = 1.0; % Right lane (+1)
scen.x0 = 0.0;
scen.y0 = 0.0;
scen.psi0 = 0.0;

switch lower(name)
    case 'official_sdf_022'
        % Exact Gazebo task2_obstacles.sdf boxes (0.22 x 0.22 m) at 4 m R, 8 m L
        scen.obstacles = [
            4.00, 0.00, 0.22, 0.22;
            8.00, 0.40, 0.22, 0.22;
            0,    0,    0,    0;
            0,    0,    0,    0;
        ];
        scen.enable_noise = 0.0;

    case 'official_sdf_022_noisy'
        scen.obstacles = [
            4.00, 0.00, 0.22, 0.22;
            8.00, 0.40, 0.22, 0.22;
            0,    0,    0,    0;
            0,    0,    0,    0;
        ];
        scen.enable_noise = 1.0;

    case 'hw_full_lane_040'
        % Worst-case 0.40 m wide full-lane boxes (as tested in physical Task 2
        % hardware validation), length 0.25 m, at official 4 m R, 8 m L.
        scen.obstacles = [
            4.00, 0.00, 0.25, 0.40;
            8.00, 0.40, 0.25, 0.40;
            0,    0,    0,    0;
            0,    0,    0,    0;
        ];
        scen.enable_noise = 1.0;

    case 'hw_full_lane_040_slip'
        % Worst-case 0.40 m boxes + 6 cm 4WD lateral EKF slip during switch (+Y bias)
        % (tests EKF -> camera handover blend, matching Task 2 HW report Sec. 1.2)
        scen.obstacles = [
            4.00, 0.00, 0.25, 0.40;
            8.00, 0.40, 0.25, 0.40;
            0,    0,    0,    0;
            0,    0,    0,    0;
        ];
        scen.enable_noise = 1.0;
        scen.odom_switch_slip_rate_mps = +0.035; % ~+0.06 m accumulated over ~1.7 s
        scen.odom_switch_slip_max_m    = 0.06;

    case 'hw_full_lane_040_slip_neg'
        % Opposite-sign (-6 cm) 4WD lateral EKF slip (tests Switch 2 return risk)
        scen.obstacles = [
            4.00, 0.00, 0.25, 0.40;
            8.00, 0.40, 0.25, 0.40;
            0,    0,    0,    0;
            0,    0,    0,    0;
        ];
        scen.enable_noise = 1.0;
        scen.odom_switch_slip_rate_mps = -0.035; % ~-0.06 m accumulated over ~1.7 s
        scen.odom_switch_slip_max_m    = 0.06;

    case 'hw_track_8m_040'
        % Mirrors physical 8.0 m practice track (obstacles near 2.8 m & 5.8 m,
        % 0.40 m wide) for apples-to-apples timing comparison with HW Runs #15-24
        scen.obstacles = [
            3.00, 0.00, 0.25, 0.40;
            6.00, 0.40, 0.25, 0.40;
            0,    0,    0,    0;
            0,    0,    0,    0;
        ];
        scen.enable_noise = 1.0;
        scen.t_stop = 22.0;

    case 'shifted_positions_proof'
        % Non-standard obstacle locations (3.1 m R, 7.2 m L) proving switches
        % are strictly sensor-triggered rather than hard-coded at 4 m & 8 m!
        scen.obstacles = [
            3.10, 0.00, 0.24, 0.28;
            7.20, 0.40, 0.24, 0.28;
            0,    0,    0,    0;
            0,    0,    0,    0;
        ];
        scen.enable_noise = 0.0;

    case 'left_lane_start'
        % Symmetry test: start in LEFT lane (-1, y = +0.40 m), Obs 1 Left @ 4 m,
        % Obs 2 Right @ 8 m (mirrors HW Runs #15, #19, #24)
        scen.start_lane = -1.0;
        scen.y0 = 0.40;
        scen.obstacles = [
            4.00, 0.40, 0.25, 0.30;
            8.00, 0.00, 0.25, 0.30;
            0,    0,    0,    0;
            0,    0,    0,    0;
        ];
        scen.enable_noise = 0.0;

    case 'disturbed_start'
        % Combined start offset (+2.5 cm, -4 deg) + SDF obstacles
        scen.y0 = 0.025;
        scen.psi0 = -deg2rad(4.0);
        scen.obstacles = [
            4.00, 0.00, 0.22, 0.22;
            8.00, 0.40, 0.22, 0.22;
            0,    0,    0,    0;
            0,    0,    0,    0;
        ];
        scen.enable_noise = 1.0;

    case 'blocked_target_lane'
        % Both lanes blocked near x = 4.0 m -> must trigger latched EMERGENCY_STOP
        scen.obstacles = [
            4.00, 0.00, 0.22, 0.25;
            4.10, 0.40, 0.22, 0.25;
            0,    0,    0,    0;
            0,    0,    0,    0;
        ];
        scen.enable_noise = 0.0;
        scen.t_stop = 14.0;

    case 'fault_tof_single_spike'
        % Injects an isolated downward VL53L0X glitch (0.45 m for 0.04 s at t=2 s)
        % -> ObstacleFilter must REJECT it and still complete both real switches!
        scen.obstacles = [
            4.00, 0.00, 0.22, 0.22;
            8.00, 0.40, 0.22, 0.22;
            0,    0,    0,    0;
            0,    0,    0,    0;
        ];
        scen.fault_tof_spike_en = 1.0;
        scen.fault_tof_spike_t_s = 2.0;
        scen.fault_tof_spike_dur_s = 0.04;
        scen.fault_tof_spike_dist_m = 0.45;
        scen.enable_noise = 0.0;

    case 'fault_tof_stale'
        % ToF stream freezes at t = 2.0..3.5 s (> 0.25 s + 0.50 s) -> SAFE_STOP
        scen.obstacles = [
            4.00, 0.00, 0.22, 0.22;
            8.00, 0.40, 0.22, 0.22;
            0,    0,    0,    0;
            0,    0,    0,    0;
        ];
        scen.fault_tof_freeze_en = 1.0;
        scen.fault_t_start_s = 2.0;
        scen.fault_t_end_s = 3.5;
        scen.t_stop = 10.0;

    case 'fault_lane_loss_midswitch'
        % Sustained camera confidence loss (1.6 s > 1.2 s) during Switch 1 -> SAFE_STOP
        scen.obstacles = [
            4.00, 0.00, 0.22, 0.22;
            8.00, 0.40, 0.22, 0.22;
            0,    0,    0,    0;
            0,    0,    0,    0;
        ];
        scen.fault_lane_drop_en = 1.0;
        scen.fault_t_start_s = 4.4;
        scen.fault_t_end_s = 6.2;
        scen.t_stop = 12.0;

    otherwise
        error('Unknown Task 2 scenario "%s".', name);
end
end
