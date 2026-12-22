%% MCT443s AMR — Master Runner for Role 5 MATLAB/Simulink Bonus
% =========================================================================
% Runs the complete, reproducible Role 5 verification pipeline using ONLY
% relative paths anchored to this file's directory:
%   1. Actuator step-response lag estimation (read-only repo CSVs)
%   2. Repeatable PID & Stanley controller tuning (requires Control System Toolbox)
%   3. Linearized stability & robustness analysis (requires Control System Toolbox)
%   4. Build/verify Task 1 model (task1_lane_follow.slx) & run 33-run test suite
%   5. Build/verify Task 2 model (task2_avoidance.slx) & run 33-run test suite
%   6. Cross-platform comparison vs. repo Gazebo & physical hardware benchmarks
%   7. Export Simulink block-diagram PNG screenshots
%
% NOTE:
%   - All Simulink build caches (slprj, *.slxc) are redirected into
%     matlab_simulink_bonus/build_cache/ so the original repository stays clean.
%   - The two .slx models themselves require ONLY base MATLAB + Simulink
%     (no Stateflow or ROS Toolbox needed).
% =========================================================================

clear; clc; close all;

bonus_dir = fileparts(mfilename('fullpath'));
addpath(fullfile(bonus_dir, 'common'));
addpath(fullfile(bonus_dir, 'analysis'));
addpath(fullfile(bonus_dir, 'task1_lane_follow', 'supporting_scripts'));
addpath(fullfile(bonus_dir, 'task1_lane_follow', 'parameters'));
addpath(fullfile(bonus_dir, 'task2_obstacle_avoidance', 'supporting_scripts'));
addpath(fullfile(bonus_dir, 'task2_obstacle_avoidance', 'parameters'));

configure_simulink_cache();
fprintf('=== MCT443s AMR Role 5 Master Pipeline (%s) ===\n', bonus_dir);

rebuild_models = false; % Set true to regenerate .slx files from builder scripts

% 1. Empirical actuator lag check
fprintf('\n[1/7] Estimating actuator lag from repo hardware CSVs...\n');
lag_info = estimate_actuator_lag_from_csv(true);

% 2 & 3. Tuning and linearized stability (require Control System Toolbox)
if license('test', 'Control_Toolbox')
    fprintf('\n[2/7] Running controller tuning sweep...\n');
    tune = tune_controllers(true);
    fprintf('\n[3/7] Running linearized stability analysis...\n');
    stab = stability_analysis(true);
else
    warning('Control System Toolbox not licensed; skipping steps 2 & 3 (Simulink models still run).');
end

% 4. Task 1 simulation suite
fprintf('\n[4/7] Running Task 1 lane-following simulations...\n');
t1_results = run_task1_simulations(rebuild_models);

% 5. Task 2 simulation suite
fprintf('\n[5/7] Running Task 2 obstacle-avoidance simulations...\n');
t2_results = run_task2_simulations(rebuild_models);

% 6. Cross-platform comparison
fprintf('\n[6/7] Comparing Simulink results against Gazebo & Hardware benchmarks...\n');
T_bench = compare_with_repo_benchmarks();

% 7. Export Simulink model block-diagram screenshots
fprintf('\n[7/7] Exporting Simulink block-diagram PNGs...\n');
export_model_diagrams();

fprintf('\n=== Pipeline complete. All outputs saved inside matlab_simulink_bonus/. ===\n');
