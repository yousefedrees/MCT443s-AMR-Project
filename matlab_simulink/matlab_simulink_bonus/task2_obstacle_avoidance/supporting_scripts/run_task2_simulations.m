function results = run_task2_simulations(rebuild_model)
%RUN_TASK2_SIMULATIONS Execute full Task 2 test matrix & generate figures.
%   Tests official 10 m two-lane scenarios (4 m R, 8 m L) with both Gazebo SDF
%   0.22 m boxes and worst-case 0.40 m full-lane hardware boxes, Safe & Fast
%   modes, Gazebo profile, shifted obstacle positions (proving sensor-triggered
%   switching), left-lane start, 4WD lateral EKF slip, 8 m HW comparison,
%   blocked target lane, isolated ToF spike rejection, ToF staleness, and
%   mid-switch camera loss.

if nargin < 1, rebuild_model = false; end

script_dir = fileparts(mfilename('fullpath'));
task2_dir  = fileparts(script_dir);
bonus_dir  = fileparts(task2_dir);
addpath(fullfile(bonus_dir, 'common'));
addpath(fullfile(bonus_dir, 'task1_lane_follow', 'parameters'));
addpath(fullfile(task2_dir, 'parameters'));
addpath(script_dir);

mdl = 'task2_avoidance';
mdl_path = fullfile(task2_dir, [mdl '.slx']);
if rebuild_model || ~isfile(mdl_path)
    build_task2_model();
end

% {run_id, mode, plant_profile, scenario}
suite = {
    't2_safe_hw_sdf022',        'safe',              'hardware',          'official_sdf_022';
    't2_safe_hw_sdf022_noisy',  'safe',              'hardware',          'official_sdf_022_noisy';
    't2_safe_hw_box040',        'safe',              'hardware',          'hw_full_lane_040';
    't2_fast_hw_sdf022',        'fast',              'hardware',          'official_sdf_022';
    't2_fast_hw_sdf022_noisy',  'fast',              'hardware',          'official_sdf_022_noisy';
    't2_fast_hw_box040',        'fast',              'hardware',          'hw_full_lane_040';
    't2_fast_hw_box040_slip',   'fast',              'hardware',          'hw_full_lane_040_slip';
    't2_fast_hw_8m_box040',     'fast',              'hardware',          'hw_track_8m_040';
    't2_fast_hw_trackfit',      'fast',              'hardware_trackfit', 'official_sdf_022';
    't2_fast_hw_rawlag',        'fast',              'hardware_raw_lag',  'official_sdf_022';
    't2_fasttuned_hw_sdf022',   'fast_tuned',        'hardware',          'official_sdf_022';
    't2_fasttuned_hw_box040',   'fast_tuned',        'hardware',          'hw_full_lane_040';
    't2_fasttuned_hw_slip',     'fast_tuned',        'hardware',          'hw_full_lane_040_slip';
    't2_fasttuned_hw_rawlag',   'fast_tuned',        'hardware_raw_lag',  'official_sdf_022';
    't2_fasttuned_hw_slipneg',  'fast_tuned',        'hardware',          'hw_full_lane_040_slip_neg';
    't2_fast_fopdt_box040',     'fast',              'hardware_fopdt',    'hw_full_lane_040';
    't2_fasttuned_fopdt_box040','fast_tuned',        'hardware_fopdt',    'hw_full_lane_040';
    't2_fasttuned_fopdt_slip',  'fast_tuned',        'hardware_fopdt',    'hw_full_lane_040_slip';
    't2_fasttuned_fopdt_slipn', 'fast_tuned',        'hardware_fopdt',    'hw_full_lane_040_slip_neg';
    't2_fasttuned_fopdt_blk',   'fast_tuned',        'hardware_fopdt',    'blocked_target_lane';
    't2_fasttuned_sag_8m',      'fast_tuned',        'hardware_fopdt_sag','hw_track_8m_040';
    't2_safetuned_hw_box040',   'safe_tuned',        'hardware',          'hw_full_lane_040';
    't2_safetuned_fopdt_box040','safe_tuned',        'hardware_fopdt',    'hw_full_lane_040';
    't2_fast_hw_shifted',       'fast',              'hardware',          'shifted_positions_proof';
    't2_fast_hw_left_start',    'fast',              'hardware',          'left_lane_start';
    't2_fast_hw_disturbed',     'fast',              'hardware',          'disturbed_start';
    't2_safe_gz_sdf022',        'safe_gazebo',       'gazebo',            'official_sdf_022';
    't2_fast_gz_sdf022',        'fast_gazebo',       'gazebo',            'official_sdf_022';
    % Safety & fault injection
    't2_fast_blocked_lane',     'fast',              'hardware',          'blocked_target_lane';
    't2_safe_blocked_lane',     'safe',              'hardware',          'blocked_target_lane';
    't2_fast_tof_spike',        'fast',              'hardware',          'fault_tof_single_spike';
    't2_fast_tof_stale',        'fast',              'hardware',          'fault_tof_stale';
    't2_fast_cam_loss_midsw',   'fast',              'hardware',          'fault_lane_loss_midswitch';
};

n = size(suite, 1);
results = [];
saved_outs = struct();
saved_scens = struct();

fprintf('\n=== Running Task 2 Simulation Suite (%d runs) ===\n', n);
fprintf('%-24s | %-14s | Sw | t_fin | Coll | Clr1_cm | Clr2_cm | OS1_mm | OS2_mm | Touches | LF_RMSE | Sw_RMSE | SS/ES\n', 'Run ID', 'Final State');
fprintf('%s\n', repmat('-', 1, 122));

for i = 1:n
    rid   = suite{i, 1};
    mode  = suite{i, 2};
    pprof = suite{i, 3};
    scnm  = suite{i, 4};

    init_task2(mode, pprof, scnm);
    if ~bdIsLoaded(mdl), load_system(mdl_path); end
    out = sim(mdl);

    robot = evalin('base', 'robot');
    track = evalin('base', 'track');
    ctrl  = evalin('base', 'ctrl');
    scen  = evalin('base', 'scen');

    m = evaluate_task2_metrics(out, robot, track, ctrl, scen);
    m.run_id = rid;
    m.mode = mode;
    m.plant_profile = pprof;
    m.scenario = scnm;

    % Flat struct for CSV table (omit nested geom/sw_info structs)
    mf = rmfield(m, {'geom', 'sw_info'});
    results = [results; mf]; %#ok<AGROW>
    saved_outs.(rid) = out;
    saved_scens.(rid) = scen;

    fprintf('%-24s | %-14s | %2d | %5.2f | %4d | %7.2f | %7.2f | %6.1f | %6.1f | %7d | %7.2f | %7.2f | %d/%d\n', ...
        rid, m.final_state, m.switch_count, m.t_finish_s, double(m.collision), ...
        m.obs1_clearance_cm, m.obs2_clearance_cm, m.sw1_overshoot_mm, m.sw2_overshoot_mm, ...
        m.tape_touch_events, m.lf_lat_rmse_mm, m.sw_track_rmse_mm, double(m.ever_safe_stop), double(m.ever_estop));
end

res_dir = fullfile(task2_dir, 'results');
fig_dir = fullfile(bonus_dir, 'figures');
if ~isfolder(res_dir), mkdir(res_dir); end
if ~isfolder(fig_dir), mkdir(fig_dir); end

T_res = struct2table(results);
T_res = movevars(T_res, {'run_id','mode','plant_profile','scenario','final_state','switch_count','collision'}, 'Before', 1);
writetable(T_res, fullfile(res_dir, 'task2_metrics_summary.csv'));
save(fullfile(res_dir, 'task2_results.mat'), 'results', 'T_res');

robot = load_amr_params('fast', 'hardware');

%% --- Generate Task 2 Figures ---
% Figure 4: 2D Two-Lane Trajectories (Safe vs Fast vs Shifted vs Left-Start)
fig4 = figure('Visible', 'off', 'Position', [60 60 1280 820], 'Color', 'w');

subplot(3, 1, 1); hold on; grid on;
draw_two_lane(gca, saved_scens.t2_fast_hw_sdf022.obstacles);
os = saved_outs.t2_safe_hw_sdf022;
of = saved_outs.t2_fast_hw_sdf022;
y_sc_plot = squeeze(of.log_y_scurve_ref.Data);
y_sc_plot(squeeze(of.log_fsm_state.Data) == 2) = NaN;
plot(squeeze(of.log_x.Data), y_sc_plot, 'g--', 'LineWidth', 1.2, 'DisplayName', 'Fast S-curve ref');
plot(squeeze(os.log_x.Data), squeeze(os.log_y.Data), 'b-', 'LineWidth', 2.0, 'DisplayName', 'Safe Mode (0.55 / 0.36 m/s)');
plot(squeeze(of.log_x.Data), squeeze(of.log_y.Data), 'r-', 'LineWidth', 2.0, 'DisplayName', 'Fast Mode (0.74 / 0.58 m/s)');
% Draw robot footprint snapshots along Fast trajectory
draw_snapshots(gca, of, robot, [0.5, 2.8, 3.4, 4.0, 5.5, 6.8, 7.4, 8.0, 9.6], [0.85 0.25 0.10]);
xlim([-0.3 10.6]); ylim([-0.30 0.70]);
ylabel('Y [m]');
title('Official Track (4 m R, 8 m L, 0.22 \times 0.22 m SDF boxes): Safe vs. Fast Mode');
legend('Location', 'northwest', 'FontSize', 8, 'NumColumns', 3);

subplot(3, 1, 2); hold on; grid on;
draw_two_lane(gca, saved_scens.t2_fast_hw_box040.obstacles);
ob_s = saved_outs.t2_safe_hw_box040;
ob_f = saved_outs.t2_fast_hw_box040;
ob_l = saved_outs.t2_fast_hw_box040_slip;
plot(squeeze(ob_s.log_x.Data), squeeze(ob_s.log_y.Data), 'b-', 'LineWidth', 1.8, 'DisplayName', 'Safe (0.40 m box, noisy)');
plot(squeeze(ob_f.log_x.Data), squeeze(ob_f.log_y.Data), 'r-', 'LineWidth', 1.8, 'DisplayName', 'Fast (0.40 m box, noisy)');
plot(squeeze(ob_l.log_x.Data), squeeze(ob_l.log_y.Data), 'm--', 'LineWidth', 1.6, 'DisplayName', 'Fast (0.40 m + 6 cm slip, graze)');
ob_ft = saved_outs.t2_fasttuned_hw_slip;
plot(squeeze(ob_ft.log_x.Data), squeeze(ob_ft.log_y.Data), 'Color', [0.0 0.62 0.25], 'LineWidth', 1.8, 'DisplayName', 'Fast-Tuned (+6 cm slip, 0 hits)');
draw_snapshots(gca, ob_f, robot, [2.8, 3.5, 4.0, 6.8, 7.5, 8.0], [0.85 0.25 0.10]);
xlim([-0.3 10.6]); ylim([-0.30 0.70]);
ylabel('Y [m]');
title('Worst-Case Full-Lane 0.40 m Wide Hardware Obstacles (+ 6 cm EKF Slip Test)');
legend('Location', 'northwest', 'FontSize', 8, 'NumColumns', 3);

subplot(3, 1, 3); hold on; grid on;
draw_two_lane(gca, saved_scens.t2_fast_hw_shifted.obstacles);
osh = saved_outs.t2_fast_hw_shifted;
plot(squeeze(osh.log_x.Data), squeeze(osh.log_y.Data), 'Color', [0.0 0.55 0.45], 'LineWidth', 2.0, 'DisplayName', 'Fast (shifted obstacles: 3.1 m R, 7.2 m L)');
draw_snapshots(gca, osh, robot, [1.9, 2.6, 3.1, 6.0, 6.7, 7.2], [0.0 0.55 0.45]);
xlim([-0.3 10.6]); ylim([-0.30 0.70]);
xlabel('X [m]'); ylabel('Y [m]');
title('Sensor-Triggered Proof: Shifted Obstacle Positions (3.1 m R, 7.2 m L — Zero Hard-Coded Coordinates)');
legend('Location', 'northwest', 'FontSize', 8);

sgtitle('Task 2: Two-Lane Obstacle Avoidance Trajectories (Hardware Plant, VL53L0X 25^\circ ToF; Y-axis stretched)', 'FontWeight', 'bold');
exportgraphics(fig4, fullfile(fig_dir, 'fig4_task2_trajectories.png'), 'Resolution', 200);
close(fig4);

% Figure 5: Task 2 Control Signals, ToF Range & 9-State FSM Timeline (Fast Mode, SDF 0.22 m)
fig5 = figure('Visible', 'off', 'Position', [80 80 1200 760], 'Color', 'w');
t = of.log_x.Time;

subplot(4, 1, 1); hold on; grid on;
plot(t, squeeze(of.log_v_cmd.Data), 'b-', 'LineWidth', 1.4, 'DisplayName', 'v_{cmd}');
plot(t, squeeze(of.log_v_act.Data), 'r--', 'LineWidth', 1.5, 'DisplayName', 'v_{act}');
ylabel('v [m/s]'); xlim([0 17]); title('Linear Velocity'); legend('Location', 'southwest');

subplot(4, 1, 2); hold on; grid on;
plot(t, squeeze(of.log_w_cmd.Data), 'b-', 'LineWidth', 1.4, 'DisplayName', '\omega_{cmd}');
plot(t, squeeze(of.log_w_act.Data), 'r--', 'LineWidth', 1.5, 'DisplayName', '\omega_{act}');
ylabel('\omega [rad/s]'); xlim([0 17]); title('Angular Velocity (Feedforward S-Curve + Stanley)'); legend('Location', 'northeast');

subplot(4, 1, 3); hold on; grid on;
plot(t, squeeze(of.log_obs_raw.Data), 'c-', 'LineWidth', 1.0, 'DisplayName', 'ToF raw [m]');
plot(t, squeeze(of.log_obs_dist.Data), 'b-', 'LineWidth', 1.6, 'DisplayName', 'ToF filtered [m]');
yline(1.08, 'r--', 'Detect 1.08 m', 'HandleVisibility', 'off'); yline(1.28, 'g--', 'Clear 1.28 m', 'HandleVisibility', 'off');
ylabel('Range [m]'); xlim([0 17]); ylim([0 1.65]); title('Virtual VL53L0X ToF & ObstacleFilter Output'); legend('Location', 'southwest', 'NumColumns', 2);

subplot(4, 1, 4); hold on; grid on;
stairs(t, squeeze(of.log_fsm_state.Data), 'k-', 'LineWidth', 1.8, 'DisplayName', 'FSM State');
yticks(0:8);
yticklabels({'WAIT','FOLLOW','SW\_INIT','SW\_TRANS','SETTLE','COAST','FINISH','SAFE\_STP','E\_STOP'});
xlabel('Time [s]'); ylabel('FSM State'); xlim([0 17]); ylim([-0.5 8.5]);
title('9-State Supervisory FSM Timeline (Structured MATLAB Function)');

sgtitle('Task 2: Fast Mode Control Signals, ToF Detection & FSM Transitions (Official 4 m / 8 m)', 'FontWeight', 'bold');
exportgraphics(fig5, fullfile(fig_dir, 'fig5_task2_control_and_fsm.png'), 'Resolution', 200);
close(fig5);

% Figure 6: Task 2 Symmetry (Left-Lane Start), Blocked-Lane E-STOP & ToF Spike Rejection
fig6 = figure('Visible', 'off', 'Position', [80 80 1200 720], 'Color', 'w');

subplot(3, 1, 1); hold on; grid on;
draw_two_lane(gca, saved_scens.t2_fast_hw_left_start.obstacles);
ol = saved_outs.t2_fast_hw_left_start;
plot(squeeze(ol.log_x.Data), squeeze(ol.log_y.Data), 'b-', 'LineWidth', 2.0, 'DisplayName', 'Left-lane start (-1 \rightarrow +1 \rightarrow -1)');
draw_snapshots(gca, ol, robot, [2.8, 3.5, 4.0, 6.8, 7.5, 8.0], [0.1 0.45 0.85]);
xlim([-0.3 10.6]); ylim([-0.30 0.70]); ylabel('Y [m]');
title('Symmetry Check: Starting in Left Lane (Obs 1 Left @ 4 m, Obs 2 Right @ 8 m)');
legend('Location', 'southwest');

subplot(3, 1, 2); hold on; grid on;
draw_two_lane(gca, saved_scens.t2_fast_blocked_lane.obstacles);
obl = saved_outs.t2_fast_blocked_lane;
plot(squeeze(obl.log_x.Data), squeeze(obl.log_y.Data), 'r-', 'LineWidth', 2.0, 'DisplayName', 'Blocked target lane \rightarrow E-STOP');
draw_snapshots(gca, obl, robot, [2.9, squeeze(obl.log_x.Data(end))], [0.85 0.15 0.15]);
xlim([-0.3 6.0]); ylim([-0.30 0.70]); ylabel('Y [m]');
title('Safety Check: Both Lanes Blocked @ 4.0 m \rightarrow Latched EMERGENCY\_STOP');
legend('Location', 'northwest');

subplot(3, 1, 3); hold on; grid on;
osp = saved_outs.t2_fast_tof_spike;
plot(osp.log_obs_raw.Time, squeeze(osp.log_obs_raw.Data), 'r-', 'LineWidth', 1.2, 'DisplayName', 'Raw ToF (glitch @ t=2.0 s)');
plot(osp.log_obs_dist.Time, squeeze(osp.log_obs_dist.Data), 'b-', 'LineWidth', 1.8, 'DisplayName', 'Filtered ToF (spike rejected!)');
yline(1.08, 'k--', 'Detect 1.08 m', 'HandleVisibility', 'off');
xlim([0 6]); ylim([0.2 1.6]); xlabel('Time [s]'); ylabel('Range [m]');
title('Glitch Rejection: Isolated 0.45 m VL53L0X Spike Ignored by ObstacleFilter');
legend('Location', 'southwest');

sgtitle('Task 2: Symmetry, Blocked-Lane Safety & Spike-Rejection Verification (Y-axis stretched)', 'FontWeight', 'bold');
exportgraphics(fig6, fullfile(fig_dir, 'fig6_task2_safety_and_symmetry.png'), 'Resolution', 200);
close(fig6);

fprintf('Saved Task 2 results to %s and figures to %s\n', res_dir, fig_dir);
end

function draw_two_lane(ax, obstacles)
% Draw black electrical tape lines (2 cm wide) at y = -0.20, +0.20, +0.60
plot(ax, [-0.2 10.2], [-0.20 -0.20], 'k-', 'LineWidth', 2.5, 'HandleVisibility', 'off');
plot(ax, [-0.2 10.2], [ 0.20  0.20], 'k--', 'LineWidth', 1.5, 'HandleVisibility', 'off');
plot(ax, [-0.2 10.2], [ 0.60  0.60], 'k-', 'LineWidth', 2.5, 'HandleVisibility', 'off');
plot(ax, [0 10], [0.00 0.00], ':', 'Color', [0.6 0.6 0.6], 'HandleVisibility', 'off');
plot(ax, [0 10], [0.40 0.40], ':', 'Color', [0.6 0.6 0.6], 'HandleVisibility', 'off');
xline(ax, 0, 'g-', 'HandleVisibility', 'off');
xline(ax, 10, 'r-', 'HandleVisibility', 'off');
for j = 1:size(obstacles, 1)
    lx = obstacles(j, 3); wy = obstacles(j, 4);
    if lx <= 0 || wy <= 0, continue; end
    xc = obstacles(j, 1); yc = obstacles(j, 2);
    rectangle(ax, 'Position', [xc - 0.5*lx, yc - 0.5*wy, lx, wy], ...
        'FaceColor', [0.82 0.58 0.30], 'EdgeColor', [0.45 0.25 0.05], 'LineWidth', 1.5);
end
end

function draw_snapshots(ax, out, robot, x_marks, col)
xv = squeeze(out.log_x.Data);
yv = squeeze(out.log_y.Data);
psiv = squeeze(out.log_yaw.Data);
first = true;
for xm = x_marks
    idx = find(xv >= xm, 1, 'first');
    if ~isempty(idx)
        hp = plot_robot_footprint(ax, xv(idx), yv(idx), psiv(idx), robot.length_m, robot.width_m, col, 0.14);
        if first
            set(hp, 'DisplayName', 'Robot footprint');
            first = false;
        else
            set(hp, 'HandleVisibility', 'off');
        end
    end
end
end
