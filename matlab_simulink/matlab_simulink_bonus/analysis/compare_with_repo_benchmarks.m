function T_bench = compare_with_repo_benchmarks()
%COMPARE_WITH_REPO_BENCHMARKS Compare Simulink results vs Gazebo & HW reports.
%   Reads the actual Simulink CSV summaries produced by run_task1_simulations
%   and run_task2_simulations alongside the existing repository's Gazebo
%   benchmark_summary.csv (relative path, read-only) and the physical hardware
%   figures documented in README.md and TASK1/TASK2_HARDWARE_VALIDATION_REPORT.md.
%
%   NOTE: Physical hardware runs were executed on an 8.0 m practice track;
%   projected 10.0 m hardware values from README.md are explicitly labeled.

this_dir  = fileparts(mfilename('fullpath'));
bonus_dir = fileparts(this_dir);
repo_root = fileparts(bonus_dir);

t1_csv = fullfile(bonus_dir, 'task1_lane_follow', 'results', 'task1_metrics_summary.csv');
t2_csv = fullfile(bonus_dir, 'task2_obstacle_avoidance', 'results', 'task2_metrics_summary.csv');
gz_csv = fullfile(repo_root, 'docs', 'simulation', 'benchmark_summary.csv');

T1 = readtable(t1_csv, 'TextType', 'string');
T2 = readtable(t2_csv, 'TextType', 'string');
Tgz = readtable(gz_csv, 'TextType', 'string');

get1 = @(id) T1(T1.run_id == id, :);
get2 = @(id) T2(T2.run_id == id, :);
getg = @(id) Tgz(Tgz.run_id == id, :);

r_t1_s = get1("t1_safe_hw_centered");
r_t1_f = get1("t1_fast_hw_centered");
r_t1_sg = get1("t1_safe_gz_centered");
r_t1_fg = get1("t1_fast_gz_centered");

r_t2_s = get2("t2_safe_hw_sdf022");
r_t2_f = get2("t2_fast_hw_sdf022");
r_t2_f40 = get2("t2_fast_hw_box040");
r_t2_f8 = get2("t2_fast_hw_8m_box040");
r_t2_sg = get2("t2_safe_gz_sdf022");
r_t2_fg = get2("t2_fast_gz_sdf022");

g_t1_s = getg("task1_safe_ref");
g_t1_f = getg("task1_fast_run2"); % best of 3
g_t2_s = getg("task2_safe_ref");
g_t2_f = getg("task2_fast_run1"); % best of 3

rows = {
    'Task 1 Safe (10 m, 0.55 m/s)',     'Simulink (HW YAML)',  r_t1_s.t_finish_s,  r_t1_s.lat_rmse_mm,  r_t1_s.tape_touch_events, NaN;
    'Task 1 Safe (10 m, 0.55 m/s)',     'Physical HW (proj.)', 18.60,              6.70,                0,                        NaN;
    'Task 1 Fast (10 m, 0.74 m/s)',     'Simulink (HW YAML)',  r_t1_f.t_finish_s,  r_t1_f.lat_rmse_mm,  r_t1_f.tape_touch_events, NaN;
    'Task 1 Fast (10 m, 0.72-0.75)',    'Physical HW (proj.)', 14.50,              10.45,               0,                        NaN;
    'Task 1 Safe (10 m, 0.35 m/s)',     'Simulink (Gz prof.)', r_t1_sg.t_finish_s, r_t1_sg.lat_rmse_mm, r_t1_sg.tape_touch_events,NaN;
    'Task 1 Safe (10 m, 0.35 m/s)',     'Gazebo Harmonic',     g_t1_s.completion_time_s, g_t1_s.lat_rmse_mm, g_t1_s.outer_tape_touches, NaN;
    'Task 1 Fast (10 m, 0.95 m/s)',     'Simulink (Gz prof.)', r_t1_fg.t_finish_s, r_t1_fg.lat_rmse_mm, r_t1_fg.tape_touch_events,NaN;
    'Task 1 Fast (10 m, 0.95 m/s)',     'Gazebo Harmonic',     g_t1_f.completion_time_s, g_t1_f.lat_rmse_mm, g_t1_f.outer_tape_touches, NaN;
    'Task 2 Safe (10 m, 0.55/0.36)',    'Simulink (HW, 0.22)', r_t2_s.t_finish_s,  r_t2_s.lf_lat_rmse_mm, r_t2_s.tape_touch_events, r_t2_s.obs_min_clearance_cm;
    'Task 2 Fast (10 m, 0.74/0.58)',    'Simulink (HW, 0.22)', r_t2_f.t_finish_s,  r_t2_f.lf_lat_rmse_mm, r_t2_f.tape_touch_events, r_t2_f.obs_min_clearance_cm;
    'Task 2 Fast (10 m, 0.74/0.58)',    'Simulink (HW, 0.40)', r_t2_f40.t_finish_s,r_t2_f40.lf_lat_rmse_mm, r_t2_f40.tape_touch_events, r_t2_f40.obs_min_clearance_cm;
    'Task 2 Fast (8 m, 0.74/0.58)',     'Simulink (HW, 0.40)', r_t2_f8.t_finish_s, r_t2_f8.lf_lat_rmse_mm, r_t2_f8.tape_touch_events, r_t2_f8.obs_min_clearance_cm;
    'Task 2 Fast (8 m, 0.74/0.58)',     'Physical HW (Run 15)',13.72,              9.80,                0,                        NaN;
    'Task 2 Fast (10 m, 0.74/0.58)',    'Physical HW (proj.)', 16.45,              9.10,                0,                        NaN;
    'Task 2 Safe (10 m, 0.35/0.25)',    'Simulink (Gz, 0.22)', r_t2_sg.t_finish_s, r_t2_sg.lf_lat_rmse_mm, r_t2_sg.tape_touch_events, r_t2_sg.obs_min_clearance_cm;
    'Task 2 Safe (10 m, 0.35/0.25)',    'Gazebo Harmonic',     g_t2_s.completion_time_s, g_t2_s.lat_rmse_mm, g_t2_s.outer_tape_touches, 100*min(g_t2_s.obs1_clearance_m, g_t2_s.obs2_clearance_m);
    'Task 2 Fast (10 m, 0.95/0.60)',    'Simulink (Gz, 0.22)', r_t2_fg.t_finish_s, r_t2_fg.lf_lat_rmse_mm, r_t2_fg.tape_touch_events, r_t2_fg.obs_min_clearance_cm;
    'Task 2 Fast (10 m, 0.95/0.60)',    'Gazebo Harmonic',     g_t2_f.completion_time_s, g_t2_f.lat_rmse_mm, g_t2_f.outer_tape_touches, 100*min(g_t2_f.obs1_clearance_m, g_t2_f.obs2_clearance_m);
};

T_bench = cell2table(rows, 'VariableNames', ...
    {'Scenario','Source','CompletionTime_s','LateralRMSE_mm','TapeTouches','MinOBBClearance_cm'});

cmp_dir = fullfile(this_dir, 'comparisons');
fig_dir = fullfile(bonus_dir, 'figures');
if ~isfolder(cmp_dir), mkdir(cmp_dir); end
writetable(T_bench, fullfile(cmp_dir, 'simulink_vs_gazebo_vs_hardware.csv'));

% Bar chart comparison (10 m & 8 m completion times)
cats = categorical({
    'T1 Safe 10m (HW proj.)';
    'T1 Fast 10m (HW proj.)';
    'T2 Fast 8m (HW)';
    'T2 Fast 10m (HW proj.)';
    'T1 Safe (Gz 0.35)';
    'T1 Fast (Gz 0.95)';
    'T2 Safe (Gz 0.35)';
    'T2 Fast (Gz 0.95)';
});
cats = reordercats(cats, cellstr(cats));

sim_vals = [r_t1_s.t_finish_s; r_t1_f.t_finish_s; r_t2_f8.t_finish_s; r_t2_f.t_finish_s; ...
            r_t1_sg.t_finish_s; r_t1_fg.t_finish_s; r_t2_sg.t_finish_s; r_t2_fg.t_finish_s];
ref_vals = [18.60; 14.50; 13.72; 16.45; ...
            g_t1_s.completion_time_s; g_t1_f.completion_time_s; ...
            g_t2_s.completion_time_s; g_t2_f.completion_time_s];

fig = figure('Visible', 'off', 'Position', [100 100 1060 440], 'Color', 'w');
b = bar(cats, [sim_vals, ref_vals], 'grouped');
b(1).FaceColor = [0.15 0.48 0.78];
b(2).FaceColor = [0.85 0.42 0.15];
grid on; ylabel('Completion Time [s]');
legend('Simulink (Role 5)', 'Repo Benchmark (HW or Gazebo)', 'Location', 'northwest');
title('Cross-Validation: Simulink Completion Time vs. Existing Gazebo & Physical Hardware Benchmarks');
for k = 1:2
    xt = b(k).XEndPoints; yt = b(k).YEndPoints;
    for j = 1:numel(yt)
        if isfinite(yt(j))
            text(xt(j), yt(j) + 0.5, sprintf('%.1f', yt(j) + 1e-9), ...
                'HorizontalAlignment', 'center', 'FontSize', 7.5);
        end
    end
end
exportgraphics(fig, fullfile(fig_dir, 'fig7_cross_platform_benchmark.png'), 'Resolution', 200);
close(fig);

disp(T_bench);
fprintf('Saved cross-platform benchmark CSV and fig7_cross_platform_benchmark.png\n');
end
