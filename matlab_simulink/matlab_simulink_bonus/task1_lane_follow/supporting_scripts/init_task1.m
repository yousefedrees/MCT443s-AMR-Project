function init_task1(mode, plant_profile, scenario_name, ctrl_type)
%INIT_TASK1 Initialize workspace parameters & ROS 2 buses for Task 1 model.
%   Safe to call standalone, from PreLoadFcn, or from batch run scripts.
%   Uses only relative paths anchored to this file's location.
%
%   Usage:
%       init_task1()                                       % safe, hardware, nominal_disturbance, Stanley
%       init_task1('fast', 'hardware', 'disturbance_std', 1)

if nargin < 1 || isempty(mode),          mode = 'safe'; end
if nargin < 2 || isempty(plant_profile), plant_profile = 'hardware'; end
if nargin < 3 || isempty(scenario_name), scenario_name = 'nominal_disturbance'; end
if nargin < 4 || isempty(ctrl_type),     ctrl_type = 1.0; end

script_dir = fileparts(mfilename('fullpath'));
task1_dir  = fileparts(script_dir);
bonus_dir  = fileparts(task1_dir);
addpath(fullfile(bonus_dir, 'common'));
addpath(task1_dir);
addpath(fullfile(task1_dir, 'parameters'));
addpath(script_dir);

configure_simulink_cache();
define_ros2_buses(true);

[robot, track, plant, sensor, ctrl, pid] = load_amr_params(mode, plant_profile);
ctrl.enable_lane_switch = 0.0;
ctrl.ctrl_type = double(ctrl_type);
track.bev_y_half_m = 0.36; % Task 1 default (lane_vision.yaml)

scen = task1_scenarios(scenario_name);
is_short_fault = startsWith(lower(scenario_name), 'fault_') || strcmpi(scenario_name, 'obstacle_estop');
if ~is_short_fault
    if strcmpi(mode, 'safe_gazebo')
        scen.t_stop = max(scen.t_stop, 34.0);
    elseif strcmpi(mode, 'safe') || strcmpi(mode, 'safe_tuned')
        scen.t_stop = max(scen.t_stop, 24.0);
    else
        scen.t_stop = max(scen.t_stop, 18.0);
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
assignin('base', 'active_task_id', 1);
end
