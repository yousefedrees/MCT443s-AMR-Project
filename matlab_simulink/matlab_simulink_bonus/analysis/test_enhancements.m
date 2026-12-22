function test_enhancements()
%TEST_ENHANCEMENTS Experimental sweep for proposed figure-driven enhancements:
%   1. Task 1 k_soft sweep (0.15, 0.30, 0.40, 0.50 m/s) in Safe & Fast
%   2. Task 1 obstacle E-stop under lumped vs. explicit FOPDT (L_v=0.12, tau_v=0.10)
%   3. Task 2 fast_tuned + k_soft + blend_u + target_lane_blocked_dist_m = 0.45
%      across hardware, hardware_fopdt, hardware_fopdt_sag, hardware_raw_lag,
%      and BOTH +6 cm and -6 cm EKF slip, plus 0.22 m & 0.40 m blocked lanes.

this_dir  = fileparts(mfilename('fullpath'));
bonus_dir = fileparts(this_dir);
addpath(fullfile(bonus_dir, 'common'));
addpath(fullfile(bonus_dir, 'task1_lane_follow', 'supporting_scripts'));
addpath(fullfile(bonus_dir, 'task2_obstacle_avoidance', 'supporting_scripts'));

fprintf('Rebuilding Task 1 & Task 2 models with optional FOPDT Transport Delay...\n');
build_task1_model();
build_task2_model();

%% 1. Task 1 k_soft sweep
fprintf('\n=== [1] Task 1 k_soft Sweep (disturbance_std: +3cm/-5deg, lat4cm: -4cm) ===\n');
fprintf('%-5s | %-10s | k_soft | OS_mm | Ts_s  | RMSE_mm | min_psi_deg | w0_radps | lat4_tch | lat4_mgn_mm\n', ...
    'Mode', 'Plant');
fprintf('%s\n', repmat('-', 1, 102));

for md = {'safe', 'fast'}
    for pp = {'hardware', 'hardware_fopdt'}
        for ks = [0.15, 0.30, 0.40, 0.50]
            init_task1(md{1}, pp{1}, 'disturbance_std', 1);
            evalin('base', sprintf('ctrl.k_soft = %.3f;', ks));
            o1 = sim('task1_lane_follow');
            m1 = evaluate_task1_metrics(o1, evalin('base','robot'), evalin('base','track'), evalin('base','ctrl'));
            min_psi = min(rad2deg(squeeze(o1.log_yaw.Data(1:40))));
            w_vals = squeeze(o1.log_w_cmd.Data(1:20));
            [~, iw] = max(abs(w_vals)); w_init = w_vals(iw);

            init_task1(md{1}, pp{1}, 'disturbance_lat_only', 1);
            evalin('base', sprintf('ctrl.k_soft = %.3f;', ks));
            o2 = sim('task1_lane_follow');
            m2 = evaluate_task1_metrics(o2, evalin('base','robot'), evalin('base','track'), evalin('base','ctrl'));

            fprintf('%-5s | %-10s | %6.2f | %5.1f | %5.2f | %7.2f | %11.2f | %+8.3f | %8d | %+11.2f\n', ...
                md{1}, pp{1}(1:min(10,end)), ks, m1.overshoot_mm, m1.settling_time_s, m1.lat_rmse_mm, ...
                min_psi, w_init, m2.tape_touch_events, m2.min_tape_margin_mm);
        end
    end
end

%% 2. Task 1 Obstacle E-stop under FOPDT vs Lumped (compare vs HW Trial 9 = 0.218 m @ 0.72 m/s)
fprintf('\n=== [2] Task 1 Obstacle E-Stop (obs @ 4.0 m, HW Trial 9 ref = 0.218 m @ 0.72 m/s) ===\n');
for pp = {'hardware', 'hardware_fopdt'}
    init_task1('fast', pp{1}, 'obstacle_estop', 1);
    evalin('base', 'ctrl.v_cruise = 0.72;');
    o = sim('task1_lane_follow');
    m = evaluate_task1_metrics(o, evalin('base','robot'), evalin('base','track'), evalin('base','ctrl'));
    fprintf('  %-15s @ 0.72 m/s -> %-14s | final ToF gap = %.3f m\n', pp{1}, m.final_state, m.obs_dist_end_m);
end

%% 3. Task 2 Enhancement Comparison across Plant Profiles & +/-6 cm Slip
fprintf('\n=== [3] Task 2 Candidate Matrix (k_e_sw, k_soft, blend_u, blk_dist) ===\n');
configs = {
    'repo_fast',        1.5, 0.15, 0.50, 0.35, 0.00, 0.58;
    'ft_v1 (ke2.5)',    2.5, 0.15, 0.50, 0.35, 0.18, 0.58;
    'ft_v2 (+ks0.40)',  2.5, 0.40, 0.50, 0.45, 0.18, 0.58;
    'ft_v3 (+bl0.40)',  2.5, 0.40, 0.40, 0.45, 0.18, 0.58;
    'ft_v4 (ke2.8)',    2.8, 0.40, 0.40, 0.45, 0.18, 0.58;
};

cases = {
    'hw_sdf022',     'hardware',           'official_sdf_022',      0;
    'hw_box040',     'hardware',           'hw_full_lane_040',      0;
    'hw_slip+6',     'hardware',           'hw_full_lane_040_slip', +1;
    'hw_slip-6',     'hardware',           'hw_full_lane_040_slip', -1;
    'hw_blk022',     'hardware',           'blocked_target_lane',   0;
    'fopdt_sdf022',  'hardware_fopdt',     'official_sdf_022',      0;
    'fopdt_box040',  'hardware_fopdt',     'hw_full_lane_040',      0;
    'fopdt_slip+6',  'hardware_fopdt',     'hw_full_lane_040_slip', +1;
    'fopdt_slip-6',  'hardware_fopdt',     'hw_full_lane_040_slip', -1;
    'fopdt_blk022',  'hardware_fopdt',     'blocked_target_lane',   0;
    'fopdt_8m',      'hardware_fopdt',     'hw_track_8m_040',       0;
    'sag_8m',        'hardware_fopdt_sag', 'hw_track_8m_040',       0;
    'rawlag_sdf022', 'hardware_raw_lag',   'official_sdf_022',      0;
};

for ci = 1:size(configs, 1)
    cfg = configs(ci, :);
    fprintf('\n--- %s: ke_sw=%.1f, k_soft=%.2f, blend=%.2f, blk=%.2f, hestop=%.2f, vsw=%.2f ---\n', cfg{:});
    fprintf('  %-14s | %-14s | t_fin | Coll | Clr1/2_cm     | OS1/2_mm    | Tch | LF_RMSE | Sw_RMSE\n', 'Case', 'State');
    for ki = 1:size(cases, 1)
        cs = cases(ki, :);
        init_task2('fast', cs{2}, cs{3});
        evalin('base', sprintf(['ctrl.k_e_switch=%.3f; ctrl.k_soft=%.3f; ctrl.switch_blend_start_u=%.3f; ' ...
            'ctrl.target_lane_blocked_dist_m=%.3f; ctrl.hard_estop_dist_m=%.3f; ctrl.v_switch=%.3f;'], ...
            cfg{2}, cfg{3}, cfg{4}, cfg{5}, cfg{6}, cfg{7}));
        if cs{4} == -1
            evalin('base', 'scen.odom_switch_slip_rate_mps = -0.035;');
        end
        o = sim('task2_avoidance');
        m = evaluate_task2_metrics(o, evalin('base','robot'), evalin('base','track'), ...
            evalin('base','ctrl'), evalin('base','scen'));
        fprintf('  %-14s | %-14s | %5.2f | %4d | %5.2f / %5.2f | %4.1f / %4.1f | %3d | %7.2f | %7.2f\n', ...
            cs{1}, m.final_state, m.t_finish_s, double(m.collision), ...
            m.obs1_clearance_cm, m.obs2_clearance_cm, m.sw1_overshoot_mm, m.sw2_overshoot_mm, ...
            m.tape_touch_events, m.lf_lat_rmse_mm, m.sw_track_rmse_mm);
    end
end
fprintf('\n=== Enhancement test sweep complete ===\n');
end
