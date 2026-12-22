function results = run_task1_simulations(rebuild_model)
%RUN_TASK1_SIMULATIONS Execute full Task 1 test matrix & generate figures.
%   Tests:
%     1. Safe & Fast (HW YAML) + Fast/Safe (Gazebo profile) — centered & disturbed
%     2. Fair controller comparison (Fast & Safe, +3 cm / -5 deg disturbance,
%        clean & noisy, plus raw-lag tau_w = 0.35 s):
%          - Stanley + Yaw-Rate Damping (repo YAML)
%          - Pure Lateral PD (tuned, Ki=0)
%          - Pure Lateral PID (Ki=0.15)
%          - PD + Heading (kp_psi)
%     3. Fault & safety handling:
%          - Task 1 obstacle E-stop (obstacle at x = 4.0 m)
%          - Brief 0.15 s camera confidence drop (< 0.25 s grace -> recovers)
%          - Sustained camera confidence drop (-> SAFE_STOP)
%          - NaN on /perception/lane_state (-> SAFE_STOP)
%          - Stale /perception/lane_state (-> SAFE_STOP)
%          - Raw IMU liveness dropout (-> SAFE_STOP)
%          - High EKF covariance (-> SAFE_STOP)

if nargin < 1, rebuild_model = false; end

script_dir = fileparts(mfilename('fullpath'));
task1_dir  = fileparts(script_dir);
bonus_dir  = fileparts(task1_dir);
addpath(fullfile(bonus_dir, 'common'));
addpath(fullfile(task1_dir, 'parameters'));
addpath(script_dir);

mdl = 'task1_lane_follow';
mdl_path = fullfile(task1_dir, [mdl '.slx']);
if rebuild_model || ~isfile(mdl_path)
    build_task1_model();
end

% {run_id, mode, plant_profile, scenario, ctrl_type, pid_override_tag}
suite = {
    't1_safe_hw_centered',      'safe',        'hardware',         'centered',               1, 'default';
    't1_safe_hw_dist',          'safe',        'hardware',         'disturbance_std',        1, 'default';
    't1_safe_hw_lat4cm',        'safe',        'hardware',         'disturbance_lat_only',   1, 'default';
    't1_safe_hw_dist_noisy',    'safe',        'hardware',         'disturbance_noisy',      1, 'default';
    't1_fast_hw_centered',      'fast',        'hardware',         'centered',               1, 'default';
    't1_fast_hw_dist',          'fast',        'hardware',         'disturbance_std',        1, 'default';
    't1_fast_hw_lat4cm',        'fast',        'hardware',         'disturbance_lat_only',   1, 'default';
    't1_fast_hw_dist_noisy',    'fast',        'hardware',         'disturbance_noisy',      1, 'default';
    't1_fast_hw_rawlag_dist',   'fast',        'hardware_raw_lag', 'disturbance_std',        1, 'default';
    't1_safetuned_hw_dist',     'safe_tuned',  'hardware',         'disturbance_std',        1, 'default';
    't1_safetuned_hw_lat4cm',   'safe_tuned',  'hardware',         'disturbance_lat_only',   1, 'default';
    't1_safetuned_fopdt_lat4',  'safe_tuned',  'hardware_fopdt',   'disturbance_lat_only',   1, 'default';
    't1_fasttuned_hw_dist',     'fast_tuned',  'hardware',         'disturbance_std',        1, 'default';
    't1_fasttuned_hw_dist_n',   'fast_tuned',  'hardware',         'disturbance_noisy',      1, 'default';
    't1_fasttuned_hw_lat4cm',   'fast_tuned',  'hardware',         'disturbance_lat_only',   1, 'default';
    't1_fasttuned_fopdt_lat4',  'fast_tuned',  'hardware_fopdt',   'disturbance_lat_only',   1, 'default';
    't1_fast_fopdt_dist',       'fast',        'hardware_fopdt',   'disturbance_std',        1, 'default';
    't1_fast_fopdt_lat4cm',     'fast',        'hardware_fopdt',   'disturbance_lat_only',   1, 'default';
    't1_safe_gz_centered',      'safe_gazebo', 'gazebo',           'centered',               1, 'default';
    't1_fast_gz_centered',      'fast_gazebo', 'gazebo',           'centered',               1, 'default';
    % PID / PD comparison on identical disturbance (+3 cm, -5 deg)
    't1_safe_pd_dist',          'safe',        'hardware',         'disturbance_std',        2, 'default';
    't1_fast_pd_dist',          'fast',        'hardware',         'disturbance_std',        2, 'default';
    't1_fast_pid_ki_dist',      'fast',        'hardware',         'disturbance_std',        2, 'ki015';
    't1_fast_pdh_dist',         'fast',        'hardware',         'disturbance_std',        2, 'heading';
    't1_fast_pd_dist_noisy',    'fast',        'hardware',         'disturbance_noisy',      2, 'default';
    't1_fast_pdh_dist_noisy',   'fast',        'hardware',         'disturbance_noisy',      2, 'heading';
    % Safety & fault injection
    't1_fast_obs_estop',        'fast',        'hardware',         'obstacle_estop',         1, 'default';
    't1_safe_brief_glitch',     'safe',        'hardware',         'fault_lane_brief_glitch',1, 'default';
    't1_safe_fault_dropout',    'safe',        'hardware',         'fault_lane_dropout',     1, 'default';
    't1_safe_fault_nan',        'safe',        'hardware',         'fault_lane_nan',         1, 'default';
    't1_safe_fault_stale',      'safe',        'hardware',         'fault_lane_stale',       1, 'default';
    't1_safe_fault_imu',        'safe',        'hardware',         'fault_imu_dropout',      1, 'default';
    't1_safe_fault_cov',        'safe',        'hardware',         'fault_odom_cov',         1, 'default';
};

n = size(suite, 1);
results = struct([]);
saved_outs = struct();

fprintf('\n=== Running Task 1 Simulation Suite (%d runs) ===\n', n);
fprintf('%-24s | %-14s | t_fin  | RMSE_mm | SS_mm | Max_mm | OS_mm | Ts_s  | Touches | Margin_mm | w_max | SS/ES\n', 'Run ID', 'Final State');
fprintf('%s\n', repmat('-', 1, 118));

for i = 1:n
    rid  = suite{i, 1};
    mode = suite{i, 2};
    pprof= suite{i, 3};
    scnm = suite{i, 4};
    ctyp = suite{i, 5};
    ptag = suite{i, 6};

    init_task1(mode, pprof, scnm, ctyp);
    if strcmp(ptag, 'ki015')
        evalin('base', 'pid.ki_y = 0.15;');
    elseif strcmp(ptag, 'heading')
        evalin('base', 'pid.use_heading = 1.0; pid.kp_y = 3.0; pid.kd_y = 1.5; pid.kp_psi = 2.0;');
    end

    if ~bdIsLoaded(mdl), load_system(mdl_path); end
    out = sim(mdl);
    robot = evalin('base', 'robot');
    track = evalin('base', 'track');
    ctrl  = evalin('base', 'ctrl');
    m = evaluate_task1_metrics(out, robot, track, ctrl);
    m.run_id = rid;
    m.mode = mode;
    m.plant_profile = pprof;
    m.scenario = scnm;
    m.pid_tag = ptag;
    results = [results; m]; %#ok<AGROW>

    % Store trajectories needed for figures
    saved_outs.(rid) = out;

    fprintf('%-24s | %-14s | %6.2f | %7.2f | %5.2f | %6.2f | %5.1f | %5.2f | %7d | %9.2f | %.3f | %d/%d\n', ...
        rid, m.final_state, m.t_finish_s, m.lat_rmse_mm, m.lat_rmse_ss_mm, ...
        m.lat_max_mm, m.overshoot_mm, m.settling_time_s, m.tape_touch_events, ...
        m.min_tape_margin_mm, m.w_cmd_max_radps, double(m.ever_safe_stop), double(m.ever_estop));
end

% Save CSV & MAT results
res_dir = fullfile(task1_dir, 'results');
fig_dir = fullfile(bonus_dir, 'figures');
cmp_dir = fullfile(bonus_dir, 'analysis', 'comparisons');
if ~isfolder(res_dir), mkdir(res_dir); end
if ~isfolder(fig_dir), mkdir(fig_dir); end
if ~isfolder(cmp_dir), mkdir(cmp_dir); end

T_res = struct2table(results);
T_res = movevars(T_res, {'run_id','mode','plant_profile','scenario','ctrl_type','pid_tag','final_state'}, 'Before', 1);
writetable(T_res, fullfile(res_dir, 'task1_metrics_summary.csv'));
save(fullfile(res_dir, 'task1_results.mat'), 'results', 'T_res');

% Save PID vs Stanley comparison subset
cmp_ids = {'t1_fast_hw_dist','t1_fast_pd_dist','t1_fast_pid_ki_dist','t1_fast_pdh_dist', ...
           't1_fast_hw_dist_noisy','t1_fast_pd_dist_noisy','t1_fast_pdh_dist_noisy', ...
           't1_safe_hw_dist','t1_safe_pd_dist'};
T_cmp = T_res(ismember(T_res.run_id, cmp_ids), ...
    {'run_id','mode','scenario','lat_rmse_mm','lat_max_mm','overshoot_mm','settling_time_s','w_cmd_rms_radps','w_cmd_max_radps','tape_touch_events','min_tape_margin_mm'});
writetable(T_cmp, fullfile(cmp_dir, 'pid_vs_stanley_task1.csv'));

%% --- Generate Task 1 Figures ---
% Figure 1: Safe vs Fast vs Fast-Tuned (k_soft=0.40) Lane-Following (Disturbance +3 cm, -5 deg, noisy)
o_s  = saved_outs.t1_safe_hw_dist_noisy;
o_f  = saved_outs.t1_fast_hw_dist_noisy;
o_ft = saved_outs.t1_fasttuned_hw_dist_n;
fig1 = figure('Visible', 'off', 'Position', [80 80 1200 760], 'Color', 'w');

subplot(2, 2, 1); hold on; grid on;
yline(0.0425, 'k:', 'DisplayName', 'Center margin (\pm4.25 cm)');
yline(-0.0425, 'k:', 'HandleVisibility', 'off');
yline(0.0, 'g--', 'LineWidth', 1.1, 'DisplayName', 'Lane center');
plot(squeeze(o_s.log_x.Data), squeeze(o_s.log_y.Data), 'b-', 'LineWidth', 1.8, 'DisplayName', 'Safe Mode (0.55 m/s, k_{soft}=0.15)');
plot(squeeze(o_f.log_x.Data), squeeze(o_f.log_y.Data), 'r-', 'LineWidth', 1.8, 'DisplayName', 'Fast Mode (0.74 m/s, k_{soft}=0.15)');
plot(squeeze(o_ft.log_x.Data), squeeze(o_ft.log_y.Data), 'Color', [0.0 0.58 0.28], 'LineStyle', '--', 'LineWidth', 1.8, 'DisplayName', 'Fast-Tuned (0.74 m/s, k_{soft}=0.40)');
xlim([0 10.5]); ylim([-0.06 0.06]);
xlabel('X position [m]'); ylabel('Y position [m]');
title('Trajectory (y_0=+3 cm, \psi_0=-5^\circ, noisy; tape edges \pm0.19 m)');
legend('Location', 'northeast', 'FontSize', 7.5);

subplot(2, 2, 2); hold on; grid on;
plot(o_s.log_x.Time, -1000*squeeze(o_s.log_y.Data), 'b-', 'LineWidth', 1.6, 'DisplayName', 'Safe e_y');
plot(o_f.log_x.Time, -1000*squeeze(o_f.log_y.Data), 'r-', 'LineWidth', 1.6, 'DisplayName', 'Fast e_y');
plot(o_ft.log_x.Time, -1000*squeeze(o_ft.log_y.Data), 'Color', [0.0 0.58 0.28], 'LineStyle', '--', 'LineWidth', 1.6, 'DisplayName', 'Fast-Tuned e_y');
yline(0, 'k:', 'HandleVisibility', 'off');
xlabel('Time [s]'); ylabel('True lateral error e_y [mm]');
title('Lateral Error vs. Time');
legend('Location', 'southeast', 'FontSize', 8);

subplot(2, 2, 3); hold on; grid on;
plot(o_s.log_yaw.Time, rad2deg(squeeze(o_s.log_yaw.Data)), 'b-', 'LineWidth', 1.6, 'DisplayName', 'Safe \psi');
plot(o_f.log_yaw.Time, rad2deg(squeeze(o_f.log_yaw.Data)), 'r-', 'LineWidth', 1.6, 'DisplayName', 'Fast \psi');
plot(o_ft.log_yaw.Time, rad2deg(squeeze(o_ft.log_yaw.Data)), 'Color', [0.0 0.58 0.28], 'LineStyle', '--', 'LineWidth', 1.6, 'DisplayName', 'Fast-Tuned \psi (no dip)');
yline(0, 'k:', 'HandleVisibility', 'off');
xlabel('Time [s]'); ylabel('Heading \psi [deg]');
title('Heading Angle vs. Time');
legend('Location', 'southeast', 'FontSize', 8);

subplot(2, 2, 4); hold on; grid on;
yyaxis left;
plot(o_s.log_v_act.Time, squeeze(o_s.log_v_act.Data), 'b-', 'LineWidth', 1.5, 'DisplayName', 'Safe v_{act}');
plot(o_f.log_v_act.Time, squeeze(o_f.log_v_act.Data), 'r-', 'LineWidth', 1.5, 'DisplayName', 'Fast v_{act}');
ylabel('Linear speed v [m/s]');
yyaxis right;
plot(o_s.log_w_cmd.Time, squeeze(o_s.log_w_cmd.Data), 'b:', 'LineWidth', 1.3, 'DisplayName', 'Safe \omega_{cmd}');
plot(o_f.log_w_cmd.Time, squeeze(o_f.log_w_cmd.Data), 'r:', 'LineWidth', 1.3, 'DisplayName', 'Fast \omega_{cmd}');
ylabel('Angular cmd \omega_{cmd} [rad/s]');
xlabel('Time [s]');
title('Linear Velocity & Steering Command');
legend('Location', 'southwest', 'FontSize', 7.5);

sgtitle('Task 1: Single-Lane Following — Safe vs. Fast Mode (Hardware Plant, \tau_w = 0.20 s)', 'FontWeight', 'bold');
exportgraphics(fig1, fullfile(fig_dir, 'fig1_task1_safe_vs_fast.png'), 'Resolution', 200);
close(fig1);

% Figure 2: PID vs Stanley Comparison (Fast Mode, +3 cm, -5 deg, clean & noisy)
fig2 = figure('Visible', 'off', 'Position', [80 80 1200 680], 'Color', 'w');
o_st = saved_outs.t1_fast_hw_dist;
o_pd = saved_outs.t1_fast_pd_dist;
o_pi = saved_outs.t1_fast_pid_ki_dist;
o_ph = saved_outs.t1_fast_pdh_dist;

subplot(2, 2, 1); hold on; grid on;
plot(o_st.log_y.Time, 1000*squeeze(o_st.log_y.Data), 'b-', 'LineWidth', 2.0, 'DisplayName', 'Stanley + k_{d,yaw} (HW YAML)');
plot(o_pd.log_y.Time, 1000*squeeze(o_pd.log_y.Data), 'r--', 'LineWidth', 1.6, 'DisplayName', 'PD Lateral (K_p=2.5, K_d=4.5)');
plot(o_pi.log_y.Time, 1000*squeeze(o_pi.log_y.Data), 'm:', 'LineWidth', 1.6, 'DisplayName', 'PID Lateral (K_i=0.15)');
plot(o_ph.log_y.Time, 1000*squeeze(o_ph.log_y.Data), 'g-.', 'LineWidth', 1.6, 'DisplayName', 'PD + Heading (K_\psi=2.0)');
yline(0, 'k:', 'HandleVisibility', 'off'); xlim([0 10]);
xlabel('Time [s]'); ylabel('Lateral position y [mm]');
title('Noise-Free Disturbance Recovery (y_0=+30 mm, \psi_0=-5^\circ)');
legend('Location', 'northeast', 'FontSize', 8);

subplot(2, 2, 2); hold on; grid on;
plot(o_st.log_w_cmd.Time, squeeze(o_st.log_w_cmd.Data), 'b-', 'LineWidth', 1.8, 'DisplayName', 'Stanley + k_{d,yaw}');
plot(o_pd.log_w_cmd.Time, squeeze(o_pd.log_w_cmd.Data), 'r--', 'LineWidth', 1.4, 'DisplayName', 'PD Lateral');
plot(o_pi.log_w_cmd.Time, squeeze(o_pi.log_w_cmd.Data), 'm:', 'LineWidth', 1.4, 'DisplayName', 'PID (K_i=0.15)');
plot(o_ph.log_w_cmd.Time, squeeze(o_ph.log_w_cmd.Data), 'g-.', 'LineWidth', 1.4, 'DisplayName', 'PD + Heading');
xlim([0 10]);
xlabel('Time [s]'); ylabel('\omega_{cmd} [rad/s]');
title('Steering Effort (Noise-Free)');

o_stn = saved_outs.t1_fast_hw_dist_noisy;
o_pdn = saved_outs.t1_fast_pd_dist_noisy;
o_phn = saved_outs.t1_fast_pdh_dist_noisy;

subplot(2, 2, 3); hold on; grid on;
plot(o_stn.log_y.Time, 1000*squeeze(o_stn.log_y.Data), 'b-', 'LineWidth', 1.8, 'DisplayName', 'Stanley + k_{d,yaw}');
plot(o_pdn.log_y.Time, 1000*squeeze(o_pdn.log_y.Data), 'r--', 'LineWidth', 1.4, 'DisplayName', 'PD Lateral');
plot(o_phn.log_y.Time, 1000*squeeze(o_phn.log_y.Data), 'g-.', 'LineWidth', 1.4, 'DisplayName', 'PD + Heading');
yline(0, 'k:', 'HandleVisibility', 'off'); xlim([0 10]);
xlabel('Time [s]'); ylabel('Lateral position y [mm]');
title('With Realistic Camera/EKF Noise (\sigma_y=2 mm, \sigma_\psi=0.23^\circ)');
legend('Location', 'northeast', 'FontSize', 8);

subplot(2, 2, 4); hold on; grid on;
plot(o_stn.log_w_cmd.Time, squeeze(o_stn.log_w_cmd.Data), 'b-', 'LineWidth', 1.6, 'DisplayName', 'Stanley + k_{d,yaw}');
plot(o_pdn.log_w_cmd.Time, squeeze(o_pdn.log_w_cmd.Data), 'r-', 'LineWidth', 1.0, 'DisplayName', 'PD Lateral (deriv. noise)');
plot(o_phn.log_w_cmd.Time, squeeze(o_phn.log_w_cmd.Data), 'g-', 'LineWidth', 1.2, 'DisplayName', 'PD + Heading');
xlim([0 10]);
xlabel('Time [s]'); ylabel('\omega_{cmd} [rad/s]');
title('Steering Effort Under Sensor Noise');
legend('Location', 'northeast', 'FontSize', 8);

sgtitle('Task 1: Controller Comparison — Stanley vs. Tuned PD / PID (Fast Mode, 0.74 m/s)', 'FontWeight', 'bold');
exportgraphics(fig2, fullfile(fig_dir, 'fig2_task1_pid_vs_stanley.png'), 'Resolution', 200);
close(fig2);

% Figure 3: Task 1 Safety & Fault-Handling Verification
fig3 = figure('Visible', 'off', 'Position', [80 80 1150 420], 'Color', 'w');
o_es = saved_outs.t1_fast_obs_estop;
o_gl = saved_outs.t1_safe_brief_glitch;
o_dr = saved_outs.t1_safe_fault_dropout;

subplot(1, 3, 1); hold on; grid on;
plot(o_es.log_v_cmd.Time, squeeze(o_es.log_v_cmd.Data), 'r-', 'LineWidth', 1.6, 'DisplayName', 'v_{cmd}');
plot(o_es.log_v_act.Time, squeeze(o_es.log_v_act.Data), 'b--', 'LineWidth', 1.5, 'DisplayName', 'v_{act}');
plot(o_es.log_obs_dist.Time, squeeze(o_es.log_obs_dist.Data), 'k:', 'LineWidth', 1.4, 'DisplayName', 'ToF dist [m]');
yline(0.60, 'r:', 'Detect 0.60 m', 'HandleVisibility', 'off');
xlim([0 8]); xlabel('Time [s]'); ylabel('Speed [m/s] / Dist [m]');
title('Obstacle @ 4.0 m \rightarrow E-STOP'); legend('Location', 'southwest', 'FontSize', 7.5);

subplot(1, 3, 2); hold on; grid on;
plot(o_gl.log_v_cmd.Time, squeeze(o_gl.log_v_cmd.Data), 'b-', 'LineWidth', 1.6, 'DisplayName', 'v_{cmd}');
plot(o_gl.log_conf.Time, squeeze(o_gl.log_conf.Data), 'g--', 'LineWidth', 1.4, 'DisplayName', 'Confidence');
xlim([2 8]); xlabel('Time [s]'); ylabel('Speed [m/s] / Conf');
title('Brief 0.15 s Glitch \rightarrow Recovers'); legend('Location', 'southwest', 'FontSize', 8);

subplot(1, 3, 3); hold on; grid on;
plot(o_dr.log_v_cmd.Time, squeeze(o_dr.log_v_cmd.Data), 'b-', 'LineWidth', 1.6, 'DisplayName', 'v_{cmd}');
plot(o_dr.log_conf.Time, squeeze(o_dr.log_conf.Data), 'r--', 'LineWidth', 1.4, 'DisplayName', 'Confidence');
xlim([2 8]); xlabel('Time [s]'); ylabel('Speed [m/s] / Conf');
title('1.0 s Lane Dropout \rightarrow SAFE\_STOP'); legend('Location', 'southwest', 'FontSize', 8);

sgtitle('Task 1: Safety Monitor & Fault-Handling Verification', 'FontWeight', 'bold');
exportgraphics(fig3, fullfile(fig_dir, 'fig3_task1_safety_faults.png'), 'Resolution', 200);
close(fig3);

fprintf('Saved Task 1 results to %s and figures to %s\n', res_dir, fig_dir);
end
