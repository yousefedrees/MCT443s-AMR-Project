function init_task2(mode, plant_profile, scenario_name)
%INIT_TASK2 Initialize workspace parameters & ROS 2 buses for Task 2 model.
%   Safe to call standalone, from PreLoadFcn, or from batch run scripts.
%   Uses only relative paths anchored to this file's location.
%
%   Usage:
%       init_task2()                                         % fast, hardware, official_sdf_022
%       init_task2('safe', 'hardware', 'official_sdf_022')
%       init_task2('fast_gazebo', 'gazebo', 'official_sdf_022')

if nargin < 1 || isempty(mode),          mode = 'fast'; end
if nargin < 2 || isempty(plant_profile), plant_profile = 'hardware'; end
if nargin < 3 || isempty(scenario_name), scenario_name = 'official_sdf_022'; end

script_dir = fileparts(mfilename('fullpath'));
task2_dir  = fileparts(script_dir);
bonus_dir  = fileparts(task2_dir);
addpath(fullfile(bonus_dir, 'common'));
addpath(task2_dir);
addpath(fullfile(bonus_dir, 'task1_lane_follow', 'parameters'));
addpath(fullfile(task2_dir, 'parameters'));
addpath(script_dir);

configure_simulink_cache();
define_ros2_buses(true);

[robot, track, plant, sensor, ctrl, pid] = load_amr_params(mode, plant_profile);
ctrl.enable_lane_switch = 1.0;
ctrl.ctrl_type = 1.0;
track.bev_y_half_m = 0.42; % core.launch.py Task 2 override

% Set Task 2 ToF detection hysteresis matching repo launch commands:
%   - Gazebo (sim.launch.py): 1.00 / 1.10 m
%   - Hardware fast/safe (README.md / Task 2 HW report): 1.08 / 1.28 m
if strcmpi(plant_profile, 'gazebo')
    sensor.obs_detect_dist_m = 1.00;
    sensor.obs_clear_dist_m  = 1.10;
else
    sensor.obs_detect_dist_m = 1.08;
    sensor.obs_clear_dist_m  = 1.28;
    % Allow VL53L0X max clear sentinel > 1.28 m so hysteresis can release cleanly
    sensor.tof_max_range_m   = 1.50;
end

scen = task2_scenarios(scenario_name);
if strcmpi(scenario_name, 'hw_track_8m_040')
    ctrl.target_distance_m = 8.00;
end

is_short_fault = strcmpi(scenario_name, 'blocked_target_lane') || ...
                 strcmpi(scenario_name, 'fault_tof_stale') || ...
                 strcmpi(scenario_name, 'fault_lane_loss_midswitch');
if ~is_short_fault && ~strcmpi(scenario_name, 'hw_track_8m_040')
    if strcmpi(mode, 'safe_gazebo')
        scen.t_stop = 42.0;
    elseif strcmpi(mode, 'safe') || strcmpi(mode, 'safe_tuned')
        scen.t_stop = 30.0;
    else
        scen.t_stop = 22.0;
    end
end

register_param_buses(robot, track, plant, sensor, ctrl, pid, scen);

assignin('base', 'robot', robot);
assignin('base', 'track', track);
assignin('base', 'plant', plant);
assignin('base', 'sensor', sensor);
assignin('base', 'ctrl', ctrl);
assignin('base', 'pid', pid);
assignin('base', 'scen', scen);
assignin('base', 'T_stop', scen.t_stop);
assignin('base', 'active_task_id', 2);
end
