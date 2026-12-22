function model_path = build_task2_model()
%BUILD_TASK2_MODEL Programmatically create task2_avoidance.slx.
%   Builds a portable, Stateflow-free Simulink model for Task 2 (10 m two-lane
%   obstacle avoidance with sensor-triggered lane switching). Uses ONLY base
%   MATLAB + Simulink blocks and MATLAB Function blocks (the 9-state FSM is a
%   structured MATLAB Function matching control_node.py verbatim).
%
%   Subsystems:
%     - TwoLane_World_and_LanePerception   (30 Hz -> LaneStateBus, y_ref_true)
%     - Virtual_ToF_and_ObstacleFilter     (30 Hz raycast + filter -> 25 Hz ObstacleStateBus)
%     - Sensor_Odom_Interface              (50 Hz -> Odometry2DBus)
%     - Task2_Supervisory_FSM_and_Controller (50 Hz -> CmdVelBus, fsm_state, active_lane, ...)
%     - AMR_4WD_Plant                      (continuous, shared minimal 4WD plant)
%     - Scopes_and_Logging                 (50 Hz To Workspace + GUI Scopes)

script_dir = fileparts(mfilename('fullpath'));
task2_dir  = fileparts(script_dir);
bonus_dir  = fileparts(task2_dir);
addpath(fullfile(bonus_dir, 'common'));
addpath(fullfile(bonus_dir, 'task1_lane_follow', 'parameters'));
addpath(fullfile(task2_dir, 'parameters'));
addpath(script_dir);

init_task2('fast', 'hardware', 'official_sdf_022');

mdl = 'task2_avoidance';
model_path = fullfile(task2_dir, [mdl '.slx']);

if bdIsLoaded(mdl)
    close_system(mdl, 0);
end
if isfile(model_path)
    delete(model_path);
end

new_system(mdl);

% Solver config: FixedStep = 1/300 s is exact GCD of 50, 30, 25, 20 Hz
set_param(mdl, ...
    'SolverType', 'Fixed-step', ...
    'Solver', 'ode4', ...
    'FixedStep', '1/300', ...
    'StartTime', '0.0', ...
    'StopTime', 'T_stop', ...
    'EnableMultiTasking', 'off', ...
    'AutoInsertRateTranBlk', 'on', ...
    'ReturnWorkspaceOutputs', 'on', ...
    'ReturnWorkspaceOutputsName', 'out', ...
    'SaveTime', 'on', ...
    'TimeSaveName', 'tout', ...
    'SaveOutput', 'off', ...
    'SignalLogging', 'off', ...
    'UnderspecifiedInitializationDetection', 'Simplified');

preload_cmd = strjoin({
    'f_mdl = get_param(bdroot, ''FileName'');'
    'if ~isempty(f_mdl)'
    '    d_t2 = fileparts(f_mdl);'
    '    d_bn = fileparts(d_t2);'
    '    addpath(fullfile(d_t2, ''supporting_scripts''));'
    '    addpath(fullfile(d_bn, ''common''));'
    '    configure_simulink_cache();'
    '    if ~evalin(''base'', ''exist(''''active_task_id'''',''''var'''') && active_task_id == 2 && exist(''''ctrl'''',''''var'''') && exist(''''LaneStateBus'''',''''var'''') && exist(''''CtrlParamsBus'''',''''var'''')'')'
    '        init_task2(''fast'', ''hardware'', ''official_sdf_022'');'
    '    end'
    'end'
}, newline);
set_param(mdl, 'PreLoadFcn', preload_cmd);

ann = Simulink.Annotation([mdl '/Header']);
ann.Text = sprintf([ ...
    'MCT443s AMR — Task 2: Sensor-Triggered Obstacle Avoidance & Lane Switching (Role 5 Bonus)\n' ...
    'Two 0.40 m lanes: Right (+1) y = 0.00 m, Left (-1) y = +0.40 m | Outer tape inner edges y = -0.190, +0.590 m\n' ...
    'FSM: Structured MATLAB Function (no Stateflow license needed), 9 states matching control_node.py verbatim.\n' ...
    'Lane switching is 100%% triggered by /perception/obstacle_state.detected (zero hard-coded obstacle positions).']);
ann.Position = [50, 12];
ann.FontSize = 10;
ann.HorizontalAlignment = 'left';

% Clock & 1-tick feedback delays (break algebraic loops & model ROS 2 pub rates)
add_block('simulink/Sources/Clock', [mdl '/Sim_Time'], ...
    'Position', [40 130 70 160], 'DisplayTime', 'on');
add_block('simulink/Discrete/Unit Delay', [mdl '/Active_Lane_20Hz_Delay'], ...
    'Position', [80 230 115 260], ...
    'InitialCondition', 'scen.start_lane', 'SampleTime', '1/20');
add_block('simulink/Discrete/Unit Delay', [mdl '/In_Switch_Delay'], ...
    'Position', [80 565 115 595], ...
    'InitialCondition', '0', 'SampleTime', '1/50');

% Perception, ToF & Odom subsystems
add_lane_perception_subsystem(mdl, 'TwoLane_World_and_LanePerception', [190 115 410 275]);
add_tof_obstacle_subsystem(mdl, 'Virtual_ToF_and_ObstacleFilter', [190 310 410 445]);
add_odom_interface_subsystem(mdl, 'Sensor_Odom_Interface', [190 480 410 640]);

% Supervisory FSM + S-Curve + Stanley Controller (50 Hz)
add_task2_controller_subsystem(mdl, 'Task2_Supervisory_FSM_and_Controller', [520 175 775 495]);

% Bus Selector for CmdVelBus (do NOT rename lines exiting Bus Selector)
add_block('simulink/Signal Routing/Bus Selector', [mdl '/Unpack_CmdVel'], ...
    'Position', [840 190 850 270], ...
    'OutputSignals', 'linear_x,angular_z');

% Shared minimal 4WD skid-steer + actuator lag plant
add_amr_plant_subsystem(mdl, 'AMR_4WD_Plant', [915 160 1125 410]);

% Logging & Scopes
add_task2_logging_subsystem(mdl, 'Scopes_and_Logging', [1215 130 1400 540]);

% --- Top-level wiring ---
add_line(mdl, 'Sim_Time/1', 'TwoLane_World_and_LanePerception/5', 'autorouting', 'smart');
add_line(mdl, 'Sim_Time/1', 'Virtual_ToF_and_ObstacleFilter/4', 'autorouting', 'smart');
add_line(mdl, 'Sim_Time/1', 'Sensor_Odom_Interface/7', 'autorouting', 'smart');
add_line(mdl, 'Sim_Time/1', 'Task2_Supervisory_FSM_and_Controller/4', 'autorouting', 'smart');

hal = add_line(mdl, 'Task2_Supervisory_FSM_and_Controller/3', 'Active_Lane_20Hz_Delay/1', 'autorouting', 'smart');
set_param(hal, 'Name', '/task/active_lane');
add_line(mdl, 'Active_Lane_20Hz_Delay/1', 'TwoLane_World_and_LanePerception/4', 'autorouting', 'smart');
add_line(mdl, 'Task2_Supervisory_FSM_and_Controller/4', 'In_Switch_Delay/1', 'autorouting', 'smart');
add_line(mdl, 'In_Switch_Delay/1', 'Sensor_Odom_Interface/6', 'autorouting', 'smart');

hl = add_line(mdl, 'TwoLane_World_and_LanePerception/1', 'Task2_Supervisory_FSM_and_Controller/1', 'autorouting', 'smart');
set_param(hl, 'Name', '/perception/lane_state');
ho = add_line(mdl, 'Virtual_ToF_and_ObstacleFilter/1', 'Task2_Supervisory_FSM_and_Controller/2', 'autorouting', 'smart');
set_param(ho, 'Name', '/perception/obstacle_state');
he = add_line(mdl, 'Sensor_Odom_Interface/1', 'Task2_Supervisory_FSM_and_Controller/3', 'autorouting', 'smart');
set_param(he, 'Name', '/odometry/filtered');

hc = add_line(mdl, 'Task2_Supervisory_FSM_and_Controller/1', 'Unpack_CmdVel/1', 'autorouting', 'smart');
set_param(hc, 'Name', '/cmd_vel');
add_line(mdl, 'Unpack_CmdVel/1', 'AMR_4WD_Plant/1', 'autorouting', 'smart');
add_line(mdl, 'Unpack_CmdVel/2', 'AMR_4WD_Plant/2', 'autorouting', 'smart');

% Plant -> Sensors
add_line(mdl, 'AMR_4WD_Plant/1', 'TwoLane_World_and_LanePerception/1', 'autorouting', 'smart');
add_line(mdl, 'AMR_4WD_Plant/2', 'TwoLane_World_and_LanePerception/2', 'autorouting', 'smart');
add_line(mdl, 'AMR_4WD_Plant/3', 'TwoLane_World_and_LanePerception/3', 'autorouting', 'smart');

add_line(mdl, 'AMR_4WD_Plant/1', 'Virtual_ToF_and_ObstacleFilter/1', 'autorouting', 'smart');
add_line(mdl, 'AMR_4WD_Plant/2', 'Virtual_ToF_and_ObstacleFilter/2', 'autorouting', 'smart');
add_line(mdl, 'AMR_4WD_Plant/3', 'Virtual_ToF_and_ObstacleFilter/3', 'autorouting', 'smart');

add_line(mdl, 'AMR_4WD_Plant/1', 'Sensor_Odom_Interface/1', 'autorouting', 'smart');
add_line(mdl, 'AMR_4WD_Plant/2', 'Sensor_Odom_Interface/2', 'autorouting', 'smart');
add_line(mdl, 'AMR_4WD_Plant/3', 'Sensor_Odom_Interface/3', 'autorouting', 'smart');
add_line(mdl, 'AMR_4WD_Plant/4', 'Sensor_Odom_Interface/4', 'autorouting', 'smart');
add_line(mdl, 'AMR_4WD_Plant/5', 'Sensor_Odom_Interface/5', 'autorouting', 'smart');

% Logging connections (ports 1..17)
add_line(mdl, 'AMR_4WD_Plant/1', 'Scopes_and_Logging/1', 'autorouting', 'smart');
add_line(mdl, 'AMR_4WD_Plant/2', 'Scopes_and_Logging/2', 'autorouting', 'smart');
add_line(mdl, 'AMR_4WD_Plant/3', 'Scopes_and_Logging/3', 'autorouting', 'smart');
add_line(mdl, 'AMR_4WD_Plant/4', 'Scopes_and_Logging/4', 'autorouting', 'smart');
add_line(mdl, 'AMR_4WD_Plant/5', 'Scopes_and_Logging/5', 'autorouting', 'smart');
add_line(mdl, 'AMR_4WD_Plant/6', 'Scopes_and_Logging/6', 'autorouting', 'smart');
add_line(mdl, 'AMR_4WD_Plant/7', 'Scopes_and_Logging/7', 'autorouting', 'smart');
add_line(mdl, 'Unpack_CmdVel/1', 'Scopes_and_Logging/8', 'autorouting', 'smart');
add_line(mdl, 'Unpack_CmdVel/2', 'Scopes_and_Logging/9', 'autorouting', 'smart');
add_line(mdl, 'TwoLane_World_and_LanePerception/1', 'Scopes_and_Logging/10', 'autorouting', 'smart');
add_line(mdl, 'Virtual_ToF_and_ObstacleFilter/1',   'Scopes_and_Logging/11', 'autorouting', 'smart');
add_line(mdl, 'Task2_Supervisory_FSM_and_Controller/2', 'Scopes_and_Logging/12', 'autorouting', 'smart');
add_line(mdl, 'Task2_Supervisory_FSM_and_Controller/3', 'Scopes_and_Logging/13', 'autorouting', 'smart');
add_line(mdl, 'Task2_Supervisory_FSM_and_Controller/5', 'Scopes_and_Logging/14', 'autorouting', 'smart');
add_line(mdl, 'Task2_Supervisory_FSM_and_Controller/6', 'Scopes_and_Logging/15', 'autorouting', 'smart');
add_line(mdl, 'Task2_Supervisory_FSM_and_Controller/7', 'Scopes_and_Logging/16', 'autorouting', 'smart');
add_line(mdl, 'TwoLane_World_and_LanePerception/2', 'Scopes_and_Logging/17', 'autorouting', 'smart');

set_param(mdl, 'ZoomFactor', 'FitSystem');
save_system(mdl, model_path);
fprintf('Built and saved: %s\n', model_path);
end

%% ========================================================================
function add_tof_obstacle_subsystem(parent_path, sub_name, pos)
sub = [parent_path '/' sub_name];
add_block('simulink/Ports & Subsystems/Subsystem', sub, ...
    'Position', pos, 'BackgroundColor', '[0.88 0.94 1.0]');
Simulink.SubSystem.deleteContents(sub);

ann = Simulink.Annotation([sub '/Title']);
ann.Text = sprintf(['Virtual 1D ToF Cone Raycaster (30 Hz) + ObstacleFilter (obstacle_node.py replica -> 25 Hz)\n' ...
    'Configurable FOV: 25 deg (real VL53L0X) or 16 deg (Gazebo VL53L1X) | 9 rays | Median + Spike + Hysteresis']);
ann.Position = [35, 12];
ann.FontSize = 9;
ann.HorizontalAlignment = 'left';

in_names = {'x','y','yaw','t_now'};
for i = 1:4
    yy = 65 + (i-1)*45;
    add_block('simulink/Sources/In1', [sub '/' in_names{i}], ...
        'Position', [35 yy 65 yy+14], 'Port', num2str(i));
end
add_block('simulink/Sources/Random Number', [sub '/Noise_ToF'], ...
    'Position', [35 250 65 280], 'Mean', '0', 'Variance', '1', 'Seed', '301', 'SampleTime', '1/30');

% 1. 30 Hz ToF 2D Cone Raycaster
ray = [sub '/ToF_Cone_Raycaster'];
add_block('simulink/User-Defined Functions/MATLAB Function', ray, ...
    'Position', [150 60 350 280], 'BackgroundColor', '[0.94 0.97 1.0]');

ray_code = strjoin({
    'function [raw_m, range_valid, stamp_s] = ToF_Cone_Raycaster(x, y, yaw, t_now, z_noise, robot, sensor, scen)'
    '% 2D horizontal 9-ray cone cast from tof_link against up to 4 AABB obstacles.'
    'persistent last_raw last_stamp has_init'
    'if isempty(has_init)'
    '    has_init = true; last_raw = sensor.tof_max_range_m; last_stamp = t_now;'
    'end'
    'if scen.fault_tof_freeze_en > 0.5 && t_now >= scen.fault_t_start_s && t_now <= scen.fault_t_end_s'
    '    raw_m = last_raw; range_valid = false; stamp_s = last_stamp; return;'
    'end'
    'if scen.fault_tof_nan_en > 0.5 && t_now >= scen.fault_t_start_s && t_now <= scen.fault_t_end_s'
    '    raw_m = NaN; range_valid = false; stamp_s = t_now; return;'
    'end'
    'cs = cos(yaw); sn = sin(yaw);'
    'ox = x + robot.tof_x_m * cs - robot.tof_y_m * sn;'
    'oy = y + robot.tof_x_m * sn + robot.tof_y_m * cs;'
    'd_min = sensor.tof_max_range_m;'
    'hit_any = false;'
    'n_rays = 9;'
    'half_fov = 0.5 * sensor.tof_fov_rad;'
    'for r = 1:n_rays'
    '    ang = yaw - half_fov + (r - 1) * (2.0 * half_fov) / (n_rays - 1);'
    '    dx = cos(ang); dy = sin(ang);'
    '    for j = 1:4'
    '        lx = scen.obstacles(j, 3); wy = scen.obstacles(j, 4);'
    '        if lx <= 0.0 || wy <= 0.0, continue; end'
    '        xc = scen.obstacles(j, 1); yc = scen.obstacles(j, 2);'
    '        xmin = xc - 0.5 * lx; xmax = xc + 0.5 * lx;'
    '        ymin = yc - 0.5 * wy; ymax = yc + 0.5 * wy;'
    '        % Slab ray-AABB intersection'
    '        if abs(dx) > 1e-9'
    '            tx1 = (xmin - ox) / dx; tx2 = (xmax - ox) / dx;'
    '            tmin = min(tx1, tx2); tmax = max(tx1, tx2);'
    '        else'
    '            if ox < xmin || ox > xmax, continue; end'
    '            tmin = -1e9; tmax = 1e9;'
    '        end'
    '        if abs(dy) > 1e-9'
    '            ty1 = (ymin - oy) / dy; ty2 = (ymax - oy) / dy;'
    '            tmin = max(tmin, min(ty1, ty2)); tmax = min(tmax, max(ty1, ty2));'
    '        else'
    '            if oy < ymin || oy > ymax, continue; end'
    '        end'
    '        if tmax >= max(0.0, tmin)'
    '            d_hit = max(0.0, tmin);'
    '            if d_hit < d_min'
    '                d_min = d_hit; hit_any = true;'
    '            end'
    '        end'
    '    end'
    'end'
    'if hit_any && scen.enable_noise > 0.5'
    '    d_min = d_min + sensor.tof_noise_std_m * z_noise;'
    'end'
    'raw_m = max(sensor.tof_min_range_m, min(sensor.tof_max_range_m, d_min));'
    '% Optional downward glitch spike injection (tests ObstacleFilter spike rejection)'
    'if scen.fault_tof_spike_en > 0.5 && t_now >= scen.fault_tof_spike_t_s && ...'
    '   t_now <= (scen.fault_tof_spike_t_s + scen.fault_tof_spike_dur_s)'
    '    raw_m = scen.fault_tof_spike_dist_m;'
    'end'
    'range_valid = true; stamp_s = t_now;'
    'last_raw = raw_m; last_stamp = stamp_s;'
    'end'
}, newline);

set_mlfn_script(ray, ray_code, ...
    {'robot','Bus: RobotParamsBus',true; 'sensor','Bus: SensorParamsBus',true; 'scen','Bus: ScenParamsBus',true}, ...
    {}, '1/30');

% 2. 30 Hz ObstacleFilter (exact replica of obstacle_node.py callback logic)
flt = [sub '/ObstacleFilter_Update'];
add_block('simulink/User-Defined Functions/MATLAB Function', flt, ...
    'Position', [425 75 645 265], 'BackgroundColor', '[0.94 0.97 1.0]');

flt_code = strjoin({
    'function obs_bus = ObstacleFilter_Update(raw_m, range_valid, stamp_s, t_now, sensor)'
    '% 3-sample median, confirmed-step spike rejection, asymmetric hysteresis,'
    '% and 0.25 s staleness watchdog — matches obstacle_node.py verbatim.'
    'persistent buf n_buf pend n_pend det_latch last_valid_t last_bus has_init'
    'if isempty(has_init)'
    '    has_init = true; buf = zeros(1, 3); n_buf = 0;'
    '    pend = zeros(1, 16); n_pend = 0; det_latch = false;'
    '    last_valid_t = t_now;'
    '    last_bus = struct(''detected'', false, ''dist_m'', sensor.tof_max_range_m, ...'
    '        ''raw_m'', sensor.tof_max_range_m, ''stamp_s'', t_now);'
    'end'
    'if ~range_valid || ~isfinite(raw_m) || raw_m <= 0.0'
    '    if (t_now - last_valid_t) > sensor.obs_timeout_s'
    '        n_buf = 0; n_pend = 0; det_latch = false;'
    '    end'
    '    % Hold frozen timestamp so control_node staleness watchdog fires'
    '    obs_bus = last_bus;'
    '    return;'
    'end'
    'if (t_now - last_valid_t) > sensor.obs_timeout_s'
    '    n_buf = 0; n_pend = 0; det_latch = false;'
    'end'
    'last_valid_t = stamp_s;'
    ''
    '% Compute current median of buf(1:n_buf)'
    'med_cur = buf_median(buf, n_buf);'
    'if n_buf >= 2 && abs(raw_m - med_cur) > sensor.obs_spike_thresh_m && abs(raw_m - buf(n_buf)) > sensor.obs_spike_thresh_m'
    '    if raw_m > med_cur'
    '        needed = 2;'
    '    else'
    '        needed = max(2, round(sensor.obs_confirm_samples));'
    '    end'
    '    tol = min(sensor.obs_spike_thresh_m, max(0.02, sensor.obs_confirm_tol_m));'
    '    if n_pend == 0 || abs(raw_m - pend(1)) > tol'
    '        pend(1) = raw_m; n_pend = 1;'
    '    else'
    '        n_pend = min(16, n_pend + 1); pend(n_pend) = raw_m;'
    '        if n_pend >= needed'
    '            k_take = min(3, n_pend);'
    '            for ii = 1:k_take, buf(ii) = pend(n_pend - k_take + ii); end'
    '            n_buf = k_take; n_pend = 0;'
    '        end'
    '    end'
    'else'
    '    n_pend = 0;'
    '    if n_buf < 3'
    '        n_buf = n_buf + 1; buf(n_buf) = raw_m;'
    '    else'
    '        buf(1) = buf(2); buf(2) = buf(3); buf(3) = raw_m;'
    '    end'
    'end'
    'dist_m = buf_median(buf, n_buf);'
    'if dist_m <= sensor.obs_detect_dist_m'
    '    det_latch = true;'
    'elseif dist_m >= sensor.obs_clear_dist_m'
    '    det_latch = false;'
    'end'
    'obs_bus = struct(''detected'', det_latch, ''dist_m'', dist_m, ''raw_m'', raw_m, ''stamp_s'', stamp_s);'
    'last_bus = obs_bus;'
    'end'
    ''
    'function m = buf_median(b, n)'
    'if n <= 0'
    '    m = 0.0;'
    'elseif n == 1'
    '    m = b(1);'
    'elseif n == 2'
    '    m = 0.5 * (b(1) + b(2));'
    'else'
    '    a = b(1); c = b(2); d = b(3);'
    '    if a > c, tmp = a; a = c; c = tmp; end'
    '    if c > d, tmp = c; c = d; d = tmp; end'
    '    if a > c, tmp = a; a = c; c = tmp; end'
    '    m = c;'
    'end'
    'end'
}, newline);

set_mlfn_script(flt, flt_code, ...
    {'sensor','Bus: SensorParamsBus',true}, ...
    {'obs_bus','Bus: ObstacleStateBus'}, '1/30');

% 3. 25 Hz publisher rate transition (matches obstacle_node.py publish_rate_hz = 25)
add_block('simulink/Signal Attributes/Rate Transition', [sub '/Pub_25Hz'], ...
    'Position', [715 150 755 190], 'OutPortSampleTimeOpt', 'Specify', ...
    'OutPortSampleTime', '1/25', 'Integrity', 'on', 'Deterministic', 'off');

add_block('simulink/Sinks/Out1', [sub '/obs_bus'], ...
    'Position', [820 163 850 177], 'Port', '1', 'OutDataTypeStr', 'Bus: ObstacleStateBus');

for i = 1:4
    add_line(sub, [in_names{i} '/1'], ['ToF_Cone_Raycaster/' num2str(i)], 'autorouting', 'smart');
end
add_line(sub, 'Noise_ToF/1', 'ToF_Cone_Raycaster/5', 'autorouting', 'smart');
add_line(sub, 'ToF_Cone_Raycaster/1', 'ObstacleFilter_Update/1', 'autorouting', 'smart');
add_line(sub, 'ToF_Cone_Raycaster/2', 'ObstacleFilter_Update/2', 'autorouting', 'smart');
add_line(sub, 'ToF_Cone_Raycaster/3', 'ObstacleFilter_Update/3', 'autorouting', 'smart');
add_line(sub, 't_now/1', 'ObstacleFilter_Update/4', 'autorouting', 'smart');
add_line(sub, 'ObstacleFilter_Update/1', 'Pub_25Hz/1', 'autorouting', 'smart');
add_line(sub, 'Pub_25Hz/1', 'obs_bus/1', 'autorouting', 'smart');
end

%% ========================================================================
function add_task2_controller_subsystem(parent_path, sub_name, pos)
sub = [parent_path '/' sub_name];
add_block('simulink/Ports & Subsystems/Subsystem', sub, ...
    'Position', pos, 'BackgroundColor', '[0.86 0.96 0.88]');
Simulink.SubSystem.deleteContents(sub);

ann = Simulink.Annotation([sub '/Title']);
ann.Text = sprintf(['50 Hz Task 2 Supervisory FSM + Skewed-Cosine S-Curve + Stanley Controller\n' ...
    'States: 0=WAIT_SENSORS, 1=LANE_FOLLOW, 2=SWITCH_INITIATE, 3=SWITCH_TRANSITION,\n' ...
    '        4=LANE_SETTLE, 5=FINISH_COAST, 6=FINISHED, 7=SAFE_STOP, 8=EMERGENCY_STOP']);
ann.Position = [35, 10];
ann.FontSize = 9;
ann.HorizontalAlignment = 'left';

add_block('simulink/Sources/In1', [sub '/lane_bus'], 'Position', [35 110 65 124], 'Port', '1', 'OutDataTypeStr', 'Bus: LaneStateBus');
add_block('simulink/Sources/In1', [sub '/obs_bus'],  'Position', [35 180 65 194], 'Port', '2', 'OutDataTypeStr', 'Bus: ObstacleStateBus');
add_block('simulink/Sources/In1', [sub '/odom_bus'], 'Position', [35 250 65 264], 'Port', '3', 'OutDataTypeStr', 'Bus: Odometry2DBus');
add_block('simulink/Sources/In1', [sub '/t_now'],    'Position', [35 320 65 334], 'Port', '4');

% Structured 9-state FSM + S-curve + Stanley MATLAB Function (no Stateflow!)
fsm_blk = [sub '/Task2_9State_FSM_Controller'];
add_block('simulink/User-Defined Functions/MATLAB Function', fsm_blk, ...
    'Position', [160 80 470 385], 'BackgroundColor', '[0.80 0.94 0.82]');

fsm_code = strjoin({
    'function [v_target, w_target, allow_slew, fsm_state, active_lane, in_switch, s_traveled, switch_count, y_scurve_ref] = ...'
    '    Task2_9State_FSM_Controller(lane_bus, obs_bus, odom_bus, t_now, ctrl, track, scen)'
    '% Structured 9-state FSM mirroring ros2_ws/src/amr_robot/amr_robot/control_node.py.'
    '% NOTE: Does NOT access scen.obstacles (only reads scen.start_lane at t=0).'
    '%'
    '% State codes:'
    '%   0 = WAIT_SENSORS      1 = LANE_FOLLOW       2 = SWITCH_INITIATE'
    '%   3 = SWITCH_TRANSITION 4 = LANE_SETTLE       5 = FINISH_COAST'
    '%   6 = FINISHED          7 = SAFE_STOP         8 = EMERGENCY_STOP'
    'persistent st lane_cur s_acc latched_code has_latched lane_valid_ever last_good_conf_t'
    'persistent coast_yaw has_coast prev_cmd_v initialized'
    'persistent sw_dir sw_init_t sw_start_t sw_sx sw_sy sw_lane_yaw sw_d0 sw_d_tgt'
    'persistent sw_last_cam_t sw_cnt act_v_sw act_L_sw'
    'persistent set_start_s set_start_t'
    'dt = 0.02;'
    ''
    'if isempty(initialized)'
    '    initialized = true;'
    '    st = 0.0;'
    '    lane_cur = 1.0; if scen.start_lane < 0, lane_cur = -1.0; end'
    '    s_acc = 0.0; latched_code = 0.0; has_latched = false;'
    '    lane_valid_ever = false; last_good_conf_t = -1e9;'
    '    coast_yaw = 0.0; has_coast = false; prev_cmd_v = 0.0;'
    '    sw_dir = 1.0; sw_init_t = 0.0; sw_start_t = 0.0;'
    '    sw_sx = 0.0; sw_sy = 0.0; sw_lane_yaw = 0.0; sw_d0 = 0.0; sw_d_tgt = 0.0;'
    '    sw_last_cam_t = 0.0; sw_cnt = 0.0;'
    '    act_v_sw = ctrl.v_switch; act_L_sw = ctrl.switch_length_m;'
    '    set_start_s = 0.0; set_start_t = 0.0;'
    'end'
    ''
    'v_target = 0.0; w_target = 0.0; allow_slew = 1.0;'
    'if lane_cur >= 0, y_scurve_ref = track.y_right_lane_m; else, y_scurve_ref = track.y_left_lane_m; end'
    ''
    '% Track valid lane detections'
    'lane_fin = isfinite(lane_bus.e_y) && isfinite(lane_bus.e_psi) && isfinite(lane_bus.confidence);'
    'if lane_fin && lane_bus.confidence >= ctrl.min_confidence && (t_now - lane_bus.stamp_s) <= ctrl.lane_timeout_s'
    '    lane_valid_ever = true;'
    '    last_good_conf_t = lane_bus.stamp_s;'
    'end'
    ''
    '% Terminal FINISHED latch'
    'if st == 6.0'
    '    allow_slew = 0.0; prev_cmd_v = 0.0;'
    '    [fsm_state, active_lane, in_switch, s_traveled, switch_count] = pack_out(st, lane_cur, s_acc, sw_cnt);'
    '    return;'
    'end'
    ''
    '% Unrecoverable latched fault (E-stop or mid-maneuver fault)'
    'if has_latched'
    '    st = latched_code;'
    '    if st == 8.0, allow_slew = 0.0; end'
    '    prev_cmd_v = 0.0;'
    '    [fsm_state, active_lane, in_switch, s_traveled, switch_count] = pack_out(st, lane_cur, s_acc, sw_cnt);'
    '    return;'
    'end'
    ''
    '% --- Safety Checks (mirrors _check_safety) ---'
    'fault_code = 0.0;'
    'if ctrl.require_obstacle_topic > 0.5 && (t_now - obs_bus.stamp_s) > ctrl.obstacle_timeout_s'
    '    fault_code = 7.0;'
    'elseif ctrl.hard_estop_dist_m > 0.0 && isfinite(obs_bus.dist_m) && ...'
    '       obs_bus.dist_m > 0.01 && obs_bus.dist_m < ctrl.hard_estop_dist_m'
    '    fault_code = 8.0;'
    'end'
    'odom_fin = isfinite(odom_bus.x) && isfinite(odom_bus.y) && isfinite(odom_bus.yaw) && ...'
    '           isfinite(odom_bus.vx) && isfinite(odom_bus.wz) && isfinite(odom_bus.vx_cov) && isfinite(odom_bus.wz_cov);'
    'if fault_code == 0.0 && ((t_now - odom_bus.stamp_s) > ctrl.odom_timeout_s || ~odom_fin || ...'
    '   odom_bus.vx_cov < 0 || odom_bus.wz_cov < 0 || ...'
    '   odom_bus.vx_cov > ctrl.max_ekf_vx_cov || odom_bus.wz_cov > ctrl.max_ekf_wz_cov || ...'
    '   ~odom_bus.raw_odom_ok || ~odom_bus.raw_imu_ok)'
    '    fault_code = 7.0;'
    'end'
    'if fault_code == 0.0 && ((t_now - lane_bus.stamp_s) > ctrl.lane_timeout_s || ~lane_fin)'
    '    fault_code = 7.0;'
    'end'
    'if fault_code > 0.0'
    '    in_maneuver = (st == 2.0 || st == 3.0 || st == 4.0);'
    '    if (fault_code == 8.0 && ctrl.latch_emergency_stop > 0.5) || in_maneuver'
    '        has_latched = true; latched_code = fault_code;'
    '    end'
    '    st = fault_code;'
    '    if st == 8.0, allow_slew = 0.0; end'
    '    prev_cmd_v = 0.0;'
    '    [fsm_state, active_lane, in_switch, s_traveled, switch_count] = pack_out(st, lane_cur, s_acc, sw_cnt);'
    '    return;'
    'end'
    ''
    'ex = odom_bus.x; ey_o = odom_bus.y; yaw = odom_bus.yaw; ev = odom_bus.vx; ew = odom_bus.wz;'
    'ey = lane_bus.e_y; epsi = lane_bus.e_psi; conf = lane_bus.confidence;'
    ''
    '% --- Corridor progress integration ---'
    'if st == 2.0 || st == 3.0'
    '    cos_h = max(0.0, cos(wrap_ang(yaw - sw_lane_yaw)));'
    'elseif conf >= ctrl.min_confidence'
    '    cos_h = max(0.0, cos(epsi));'
    'elseif has_coast'
    '    cos_h = max(0.0, cos(wrap_ang(yaw - coast_yaw)));'
    'else'
    '    cos_h = 1.0;'
    'end'
    'if t_now > 0.0'
    '    s_acc = s_acc + max(0.0, ev) * cos_h * dt;'
    'end'
    'd_rem = ctrl.target_distance_m - s_acc;'
    'stop_tol = 0.0; if ctrl.brake_after_target < 0.5, stop_tol = ctrl.finish_stop_tol_m; end'
    'if d_rem <= stop_tol'
    '    st = 6.0; allow_slew = 0.0; prev_cmd_v = 0.0;'
    '    [fsm_state, active_lane, in_switch, s_traveled, switch_count] = pack_out(st, lane_cur, s_acc, sw_cnt);'
    '    return;'
    'end'
    'if ctrl.brake_after_target > 0.5'
    '    v_cap = ctrl.v_cruise;'
    'else'
    '    v_cap = sqrt(max(0.0, 2.0 * ctrl.finish_decel_m_s2 * d_rem));'
    'end'
    ''
    '% --- State 2: SWITCH_INITIATE ---'
    'if st == 2.0'
    '    y_orig = track.y_right_lane_m; if sw_dir < 0, y_orig = track.y_left_lane_m; end'
    '    y_scurve_ref = y_orig + sw_d0;'
    '    v_sw_eff = min(act_v_sw, ctrl.v_cruise);'
    '    v_target = min(v_sw_eff, v_cap);'
    '    w_target = ctrl.k_psi_coast * wrap_ang(sw_lane_yaw - yaw) - ctrl.k_d_yaw * ew;'
    '    if (t_now - sw_init_t) >= ctrl.switch_initiate_hold_s'
    '        dx = ex - sw_sx; dy = ey_o - sw_sy;'
    '        cl = cos(sw_lane_yaw); sl = sin(sw_lane_yaw);'
    '        sw_d0 = max(-0.08, min(0.08, sw_d0 + (-dx * sl + dy * cl)));'
    '        sw_sx = ex; sw_sy = ey_o; sw_start_t = t_now; sw_last_cam_t = t_now;'
    '        st = 3.0;'
    '    end'
    '    prev_cmd_v = v_target;'
    '    [fsm_state, active_lane, in_switch, s_traveled, switch_count] = pack_out(st, lane_cur, s_acc, sw_cnt);'
    '    return;'
    'end'
    ''
    '% --- State 3: SWITCH_TRANSITION ---'
    'if st == 3.0'
    '    dx = ex - sw_sx; dy = ey_o - sw_sy;'
    '    cl = cos(sw_lane_yaw); sl = sin(sw_lane_yaw);'
    '    s_sw = dx * cl + dy * sl;'
    '    d_sw = sw_d0 + (-dx * sl + dy * cl);'
    '    psi_rel = wrap_ang(yaw - sw_lane_yaw);'
    '    lat_prog = (d_sw - sw_d0) * sw_dir;'
    ''
    '    % 1. Blocked target lane check'
    '    if lat_prog >= ctrl.target_lane_check_lat_m && obs_bus.detected && ...'
    '       isfinite(obs_bus.dist_m) && obs_bus.dist_m < ctrl.target_lane_blocked_dist_m'
    '        has_latched = true; latched_code = 8.0; st = 8.0; allow_slew = 0.0; prev_cmd_v = 0.0;'
    '        [fsm_state, active_lane, in_switch, s_traveled, switch_count] = pack_out(st, lane_cur, s_acc, sw_cnt);'
    '        return;'
    '    end'
    '    % 2. Bounded time, distance, and lateral corridor guards'
    '    active_len = max(0.60, act_L_sw);'
    '    if (t_now - sw_start_t) > ctrl.max_switch_time_s || ...'
    '       s_sw > (active_len + ctrl.max_switch_overshoot_m) || ...'
    '       (sw_dir * d_sw) > (ctrl.lane_width_m + 0.14) || (sw_dir * d_sw) < -0.14'
    '        has_latched = true; latched_code = 7.0; st = 7.0; prev_cmd_v = 0.0;'
    '        [fsm_state, active_lane, in_switch, s_traveled, switch_count] = pack_out(st, lane_cur, s_acc, sw_cnt);'
    '        return;'
    '    end'
    '    % Sustained camera loss during switch'
    '    if conf >= ctrl.min_confidence'
    '        sw_last_cam_t = t_now;'
    '    elseif (t_now - sw_last_cam_t) > ctrl.switch_lane_loss_timeout_s'
    '        has_latched = true; latched_code = 7.0; st = 7.0; prev_cmd_v = 0.0;'
    '        [fsm_state, active_lane, in_switch, s_traveled, switch_count] = pack_out(st, lane_cur, s_acc, sw_cnt);'
    '        return;'
    '    end'
    ''
    '    % 3. Skewed-cosine S-curve reference (with switch_lead_s lookahead for psi/kappa)'
    '    u = max(0.0, min(1.0, s_sw / active_len));'
    '    delta_d = sw_d_tgt - sw_d0;'
    '    if s_sw < active_len'
    '        [f_u, ~, ~] = eval_switch_profile(u, ctrl.switch_profile_skew);'
    '        d_ref = sw_d0 + delta_d * f_u;'
    '    else'
    '        d_ref = sw_d_tgt;'
    '    end'
    '    s_lead = s_sw + max(0.0, ev) * ctrl.switch_lead_s;'
    '    if s_lead < active_len'
    '        u_lead = max(0.0, min(1.0, s_lead / active_len));'
    '        [~, df_du, d2f_du2] = eval_switch_profile(u_lead, ctrl.switch_profile_skew);'
    '        dd_ds = (delta_d / active_len) * df_du;'
    '        d2d_ds2 = (delta_d / (active_len * active_len)) * d2f_du2;'
    '        psi_ref = atan(dd_ds);'
    '        kappa_ref = d2d_ds2 / ((1.0 + dd_ds * dd_ds)^1.5);'
    '    else'
    '        psi_ref = 0.0; kappa_ref = 0.0;'
    '    end'
    '    % World-frame Y of S-curve reference (for plotting)'
    '    y_orig = track.y_right_lane_m; if sw_dir < 0, y_orig = track.y_left_lane_m; end'
    '    y_scurve_ref = y_orig + d_ref;'
    ''
    '    % 4. Smooth EKF -> Camera handover blend (u >= switch_blend_start_u)'
    '    d_est = d_sw; psi_est = psi_rel; cam_agrees = false;'
    '    if conf >= ctrl.switch_blend_min_conf'
    '        d_cam = sw_d_tgt - ey * cos(epsi);'
    '        psi_cam = -epsi;'
    '        if abs(d_cam - d_sw) <= ctrl.switch_cam_agree_m && abs(wrap_ang(psi_cam - psi_rel)) <= 0.25'
    '            cam_agrees = true;'
    '            if u >= ctrl.switch_blend_start_u'
    '                blend_end_u = max(ctrl.switch_blend_start_u + 0.10, 0.86);'
    '                alpha = min(1.0, (u - ctrl.switch_blend_start_u) / max(1e-3, blend_end_u - ctrl.switch_blend_start_u));'
    '                d_est = (1.0 - alpha) * d_sw + alpha * d_cam;'
    '                psi_est = wrap_ang((1.0 - alpha) * psi_rel + alpha * psi_cam);'
    '            end'
    '        end'
    '    end'
    ''
    '    % 5. Complete switch only on progress + confirmed camera target lock'
    '    if u >= 0.96 && cam_agrees && conf >= ctrl.switch_complete_min_conf && ...'
    '       abs(ey) <= ctrl.switch_complete_ey_tol && abs(epsi) <= ctrl.switch_complete_epsi_tol'
    '        set_start_s = s_acc; set_start_t = t_now;'
    '        coast_yaw = wrap_ang(yaw + epsi); has_coast = true;'
    '        st = 4.0;'
    '        if abs(ey) <= 0.035 && abs(epsi) <= 0.07'
    '            v_scap = v_cap;'
    '        else'
    '            v_scap = min([v_cap, ctrl.v_cruise, max(ctrl.v_switch, 0.25)]);'
    '        end'
    '        [v_target, w_target] = compute_stanley(ey, epsi, ev, ew, v_scap, ctrl);'
    '        prev_cmd_v = v_target;'
    '        [fsm_state, active_lane, in_switch, s_traveled, switch_count] = pack_out(st, lane_cur, s_acc, sw_cnt);'
    '        return;'
    '    end'
    ''
    '    % 6. ICR-scaled curvature feedforward + Stanley feedback + yaw damping'
    '    v_eff = max(ev, 0.0);'
    '    w_ff = ctrl.switch_ff_scale * v_eff * kappa_ref;'
    '    w_fb = ctrl.k_psi_switch * wrap_ang(psi_ref - psi_est) + ...'
    '           ctrl.k_w_switch * atan2(ctrl.k_e_switch * (d_ref - d_est), v_eff + ctrl.k_soft) - ...'
    '           ctrl.k_d_yaw_switch * ew;'
    '    w_target = w_ff + w_fb;'
    '    v_target = min(min(act_v_sw, ctrl.v_cruise), v_cap);'
    '    prev_cmd_v = v_target;'
    '    [fsm_state, active_lane, in_switch, s_traveled, switch_count] = pack_out(st, lane_cur, s_acc, sw_cnt);'
    '    return;'
    'end'
    ''
    '% --- State 4: LANE_SETTLE ---'
    'if st == 4.0'
    '    set_el = t_now - set_start_t; set_d = s_acc - set_start_s;'
    '    if obs_bus.detected'
    '        od = obs_bus.dist_m;'
    '        can_next = isfinite(od) && od >= ctrl.target_lane_blocked_dist_m && ...'
    '                   set_d >= ctrl.settle_dist_m && set_el >= ctrl.settle_min_time_s && ...'
    '                   conf >= ctrl.min_confidence && abs(ey) <= 0.06 && abs(epsi) <= 0.14 && ...'
    '                   d_rem >= ctrl.min_switch_remaining_dist_m && lane_valid_ever;'
    '        if can_next'
    '            [lane_cur, sw_dir, sw_lane_yaw, sw_d0, sw_d_tgt, sw_sx, sw_sy, sw_init_t, sw_start_t, sw_last_cam_t, sw_cnt, act_v_sw, act_L_sw] = ...'
    '                init_switch(lane_cur, sw_cnt, t_now, ex, ey_o, yaw, ey, epsi, conf, has_coast, coast_yaw, obs_bus.dist_m, ctrl);'
    '            st = 2.0;'
    '            y_orig = track.y_right_lane_m; if sw_dir < 0, y_orig = track.y_left_lane_m; end'
    '            y_scurve_ref = y_orig + sw_d0;'
    '            v_target = min(min(act_v_sw, ctrl.v_cruise), v_cap);'
    '            w_target = ctrl.k_psi_coast * wrap_ang(sw_lane_yaw - yaw) - ctrl.k_d_yaw * ew;'
    '            prev_cmd_v = v_target;'
    '            [fsm_state, active_lane, in_switch, s_traveled, switch_count] = pack_out(st, lane_cur, s_acc, sw_cnt);'
    '            return;'
    '        end'
    '        has_latched = true; latched_code = 8.0; st = 8.0; allow_slew = 0.0; prev_cmd_v = 0.0;'
    '        [fsm_state, active_lane, in_switch, s_traveled, switch_count] = pack_out(st, lane_cur, s_acc, sw_cnt);'
    '        return;'
    '    end'
    '    if conf < ctrl.min_confidence && lane_valid_ever && d_rem <= ctrl.finish_coast_zone_m'
    '        st = 5.0; v_target = min(ctrl.v_cruise, v_cap);'
    '        ref_y = yaw; if has_coast, ref_y = coast_yaw; end'
    '        w_target = ctrl.k_psi_coast * wrap_ang(ref_y - yaw) - ctrl.k_d_yaw * ew;'
    '        prev_cmd_v = v_target;'
    '        [fsm_state, active_lane, in_switch, s_traveled, switch_count] = pack_out(st, lane_cur, s_acc, sw_cnt);'
    '        return;'
    '    end'
    '    if set_el > ctrl.max_settle_time_s'
    '        has_latched = true; latched_code = 7.0; st = 7.0; prev_cmd_v = 0.0;'
    '        [fsm_state, active_lane, in_switch, s_traveled, switch_count] = pack_out(st, lane_cur, s_acc, sw_cnt);'
    '        return;'
    '    end'
    '    if conf < ctrl.min_confidence'
    '        if (t_now - last_good_conf_t) <= ctrl.confidence_grace_s'
    '            v_target = min(0.5 * prev_cmd_v, v_cap); w_target = -ctrl.k_d_yaw * ew;'
    '        else'
    '            has_latched = true; latched_code = 7.0; st = 7.0; v_target = 0.0; w_target = 0.0;'
    '        end'
    '        prev_cmd_v = v_target;'
    '        [fsm_state, active_lane, in_switch, s_traveled, switch_count] = pack_out(st, lane_cur, s_acc, sw_cnt);'
    '        return;'
    '    end'
    '    coast_yaw = wrap_ang(yaw + epsi); has_coast = true;'
    '    if set_d >= ctrl.settle_dist_m && set_el >= ctrl.settle_min_time_s && ...'
    '       abs(ey) <= ctrl.settle_ey_tol && abs(epsi) <= ctrl.settle_epsi_tol'
    '        st = 1.0;'
    '        [v_target, w_target] = compute_stanley(ey, epsi, ev, ew, v_cap, ctrl);'
    '    else'
    '        if abs(ey) <= 0.035 && abs(epsi) <= 0.07'
    '            v_scap = v_cap;'
    '        else'
    '            v_scap = min([v_cap, ctrl.v_cruise, max(ctrl.v_switch, 0.25)]);'
    '        end'
    '        [v_target, w_target] = compute_stanley(ey, epsi, ev, ew, v_scap, ctrl);'
    '    end'
    '    prev_cmd_v = v_target;'
    '    [fsm_state, active_lane, in_switch, s_traveled, switch_count] = pack_out(st, lane_cur, s_acc, sw_cnt);'
    '    return;'
    'end'
    ''
    '% --- Trigger switch from LANE_FOLLOW / WAIT_SENSORS (strictly sensor-triggered!) ---'
    'if ctrl.enable_lane_switch > 0.5 && obs_bus.detected'
    '    if d_rem < ctrl.min_switch_remaining_dist_m || ~lane_valid_ever'
    '        has_latched = true; latched_code = 8.0; st = 8.0; allow_slew = 0.0; prev_cmd_v = 0.0;'
    '    else'
    '        [lane_cur, sw_dir, sw_lane_yaw, sw_d0, sw_d_tgt, sw_sx, sw_sy, sw_init_t, sw_start_t, sw_last_cam_t, sw_cnt, act_v_sw, act_L_sw] = ...'
    '            init_switch(lane_cur, sw_cnt, t_now, ex, ey_o, yaw, ey, epsi, conf, has_coast, coast_yaw, obs_bus.dist_m, ctrl);'
    '        st = 2.0;'
    '        y_orig = track.y_right_lane_m; if sw_dir < 0, y_orig = track.y_left_lane_m; end'
    '        y_scurve_ref = y_orig + sw_d0;'
    '        v_target = min(min(act_v_sw, ctrl.v_cruise), v_cap);'
    '        w_target = ctrl.k_psi_coast * wrap_ang(sw_lane_yaw - yaw) - ctrl.k_d_yaw * ew;'
    '        prev_cmd_v = v_target;'
    '    end'
    '    [fsm_state, active_lane, in_switch, s_traveled, switch_count] = pack_out(st, lane_cur, s_acc, sw_cnt);'
    '    return;'
    'end'
    ''
    '% --- State 1: LANE_FOLLOW ---'
    'if conf >= ctrl.min_confidence'
    '    st = 1.0;'
    '    coast_yaw = wrap_ang(yaw + epsi); has_coast = true;'
    '    [v_target, w_target] = compute_stanley(ey, epsi, ev, ew, v_cap, ctrl);'
    '    prev_cmd_v = v_target;'
    'elseif lane_valid_ever && d_rem <= ctrl.finish_coast_zone_m'
    '    st = 5.0; v_target = min(ctrl.v_cruise, v_cap);'
    '    ref_y = yaw; if has_coast, ref_y = coast_yaw; end'
    '    w_target = ctrl.k_psi_coast * wrap_ang(ref_y - yaw) - ctrl.k_d_yaw * ew;'
    '    prev_cmd_v = v_target;'
    'elseif (t_now - last_good_conf_t) <= ctrl.confidence_grace_s'
    '    st = 7.0; v_target = min(0.5 * prev_cmd_v, v_cap); w_target = -ctrl.k_d_yaw * ew;'
    '    prev_cmd_v = v_target;'
    'else'
    '    st = 7.0; v_target = 0.0; w_target = 0.0; prev_cmd_v = 0.0;'
    'end'
    '[fsm_state, active_lane, in_switch, s_traveled, switch_count] = pack_out(st, lane_cur, s_acc, sw_cnt);'
    'end'
    ''
    '% ======================== Local Helper Functions ========================'
    'function [fsm_state, active_lane, in_switch, s_traveled, switch_count] = pack_out(st, lane_cur, s_acc, sw_cnt)'
    'fsm_state = st;'
    'active_lane = lane_cur;'
    'in_switch = double(st == 3.0);'
    's_traveled = s_acc;'
    'switch_count = sw_cnt;'
    'end'
    ''
    'function a = wrap_ang(x)'
    'a = atan2(sin(x), cos(x));'
    'end'
    ''
    'function [f, df, d2f] = eval_switch_profile(u, q)'
    'uc = max(0.0, min(1.0, u));'
    'om = max(0.0, 1.0 - uc);'
    'w = 1.0 - om^q;'
    'if om > 1e-9'
    '    dw = q * om^(q - 1.0);'
    '    if q > 1.0, d2w = -q * (q - 1.0) * om^(q - 2.0); else, d2w = 0.0; end'
    'else'
    '    dw = 0.0; d2w = 0.0;'
    'end'
    'spw = sin(pi * w); cpw = cos(pi * w);'
    'f = 0.5 * (1.0 - cpw);'
    'df = 0.5 * pi * spw * dw;'
    'd2f = 0.5 * (pi^2) * cpw * (dw^2) + 0.5 * pi * spw * d2w;'
    'end'
    ''
    'function [v_tgt, w_tgt] = compute_stanley(ey, epsi, ev, ew, v_cap, ctrl)'
    'ey_ex = max(0.0, abs(ey) - 0.005);'
    'ep_ex = max(0.0, abs(epsi) - 0.015);'
    'v_err = ctrl.v_cruise / (1.0 + ctrl.speed_scale_ey * ey_ex + ctrl.speed_scale_epsi * ep_ex);'
    'v_tgt = min(max(ctrl.v_min, v_err), v_cap);'
    'w_tgt = ctrl.k_psi * epsi + ctrl.k_w * atan2(ctrl.k_e * ey, max(ev, 0.0) + ctrl.k_soft) - ctrl.k_d_yaw * ew;'
    'end'
    ''
    'function [lane_cur, sw_dir, sw_yaw, sw_d0, sw_dtgt, sw_sx, sw_sy, sw_it, sw_st, sw_ct, sw_cnt, v_eff, L_eff] = ...'
    '    init_switch(lane_cur, sw_cnt, t_now, ex, ey_o, yaw, ey, epsi, conf, has_coast, coast_yaw, obs_d, ctrl)'
    'if lane_cur >= 0, sw_dir = 1.0; lane_cur = -1.0; else, sw_dir = -1.0; lane_cur = 1.0; end'
    'if conf >= ctrl.min_confidence'
    '    sw_yaw = wrap_ang(yaw + epsi);'
    '    sw_d0 = max(-0.08, min(0.08, -ey * cos(epsi)));'
    'elseif has_coast'
    '    sw_yaw = coast_yaw; sw_d0 = 0.0;'
    'else'
    '    sw_yaw = yaw; sw_d0 = 0.0;'
    'end'
    'sw_dtgt = sw_dir * ctrl.lane_width_m;'
    'sw_sx = ex; sw_sy = ey_o; sw_it = t_now; sw_st = t_now; sw_ct = t_now;'
    'sw_cnt = sw_cnt + 1.0;'
    'vmax = min(ctrl.v_switch, ctrl.v_cruise);'
    'if ctrl.adaptive_switch_plan > 0.5 && isfinite(obs_d) && obs_d < ctrl.switch_full_speed_dist_m'
    '    ratio = max(0.0, min(1.0, (obs_d - ctrl.switch_tight_dist_m) / max(1e-3, ctrl.switch_full_speed_dist_m - ctrl.switch_tight_dist_m)));'
    '    v_lo = min(ctrl.switch_v_min_mps, vmax);'
    '    l_lo = min(ctrl.switch_length_min_m, ctrl.switch_length_m);'
    '    v_eff = v_lo + ratio * (vmax - v_lo);'
    '    L_eff = l_lo + ratio * (ctrl.switch_length_m - l_lo);'
    'else'
    '    v_eff = vmax; L_eff = ctrl.switch_length_m;'
    'end'
    'end'
}, newline);

set_mlfn_script(fsm_blk, fsm_code, ...
    {'ctrl','Bus: CtrlParamsBus',true; 'track','Bus: TrackParamsBus',true; 'scen','Bus: ScenParamsBus',true}, ...
    {'lane_bus','Bus: LaneStateBus'; 'obs_bus','Bus: ObstacleStateBus'; 'odom_bus','Bus: Odometry2DBus'}, ...
    '1/50');

% Command slew limiter (50 Hz)
sl = [sub '/Command_Slew_Limiter'];
add_block('simulink/User-Defined Functions/MATLAB Function', sl, ...
    'Position', [565 80 745 195], 'BackgroundColor', '[0.93 0.96 0.93]');
sl_code = strjoin({
    'function [v_cmd, w_cmd] = Command_Slew_Limiter(v_target, w_target, allow_slew, ctrl)'
    'persistent cmd_v cmd_w'
    'dt = 0.02;'
    'if isempty(cmd_v), cmd_v = 0.0; cmd_w = 0.0; end'
    'if allow_slew < 0.5'
    '    cmd_v = max(0.0, min(ctrl.v_cruise, v_target));'
    '    cmd_w = max(-ctrl.max_ang_vel, min(ctrl.max_ang_vel, w_target));'
    'else'
    '    dv = max(-ctrl.max_lin_decel * dt, min(ctrl.max_lin_accel * dt, v_target - cmd_v));'
    '    cmd_v = max(0.0, min(ctrl.v_cruise, cmd_v + dv));'
    '    wc = max(-ctrl.max_ang_vel, min(ctrl.max_ang_vel, w_target));'
    '    dw = max(-ctrl.max_ang_accel * dt, min(ctrl.max_ang_accel * dt, wc - cmd_w));'
    '    cmd_w = max(-ctrl.max_ang_vel, min(ctrl.max_ang_vel, cmd_w + dw));'
    'end'
    'v_cmd = cmd_v; w_cmd = cmd_w;'
    'end'
}, newline);
set_mlfn_script(sl, sl_code, {'ctrl','Bus: CtrlParamsBus',true}, {}, '1/50');

% Pack CmdVelBus
add_block('simulink/Signal Routing/Bus Creator', [sub '/Pack_CmdVelBus'], ...
    'Position', [810 90 820 185], 'Inputs', '2', ...
    'OutDataTypeStr', 'Bus: CmdVelBus', 'NonVirtualBus', 'on');

% Outports
add_block('simulink/Sinks/Out1', [sub '/cmd_vel'],     'Position', [885 130 915 144], 'Port', '1', 'OutDataTypeStr', 'Bus: CmdVelBus');
add_block('simulink/Sinks/Out1', [sub '/fsm_state'],   'Position', [885 215 915 229], 'Port', '2');
add_block('simulink/Sinks/Out1', [sub '/active_lane'], 'Position', [885 250 915 264], 'Port', '3');
add_block('simulink/Sinks/Out1', [sub '/in_switch'],   'Position', [885 285 915 299], 'Port', '4');
add_block('simulink/Sinks/Out1', [sub '/s_traveled'],  'Position', [885 320 915 334], 'Port', '5');
add_block('simulink/Sinks/Out1', [sub '/switch_count'],'Position', [885 355 915 369], 'Port', '6');
add_block('simulink/Sinks/Out1', [sub '/y_scurve_ref'],'Position', [885 390 915 404], 'Port', '7');

% Wiring
add_line(sub, 'lane_bus/1', 'Task2_9State_FSM_Controller/1', 'autorouting', 'smart');
add_line(sub, 'obs_bus/1',  'Task2_9State_FSM_Controller/2', 'autorouting', 'smart');
add_line(sub, 'odom_bus/1', 'Task2_9State_FSM_Controller/3', 'autorouting', 'smart');
add_line(sub, 't_now/1',    'Task2_9State_FSM_Controller/4', 'autorouting', 'smart');

add_line(sub, 'Task2_9State_FSM_Controller/1', 'Command_Slew_Limiter/1', 'autorouting', 'smart');
add_line(sub, 'Task2_9State_FSM_Controller/2', 'Command_Slew_Limiter/2', 'autorouting', 'smart');
add_line(sub, 'Task2_9State_FSM_Controller/3', 'Command_Slew_Limiter/3', 'autorouting', 'smart');
add_line(sub, 'Task2_9State_FSM_Controller/4', 'fsm_state/1', 'autorouting', 'smart');
add_line(sub, 'Task2_9State_FSM_Controller/5', 'active_lane/1', 'autorouting', 'smart');
add_line(sub, 'Task2_9State_FSM_Controller/6', 'in_switch/1', 'autorouting', 'smart');
add_line(sub, 'Task2_9State_FSM_Controller/7', 's_traveled/1', 'autorouting', 'smart');
add_line(sub, 'Task2_9State_FSM_Controller/8', 'switch_count/1', 'autorouting', 'smart');
add_line(sub, 'Task2_9State_FSM_Controller/9', 'y_scurve_ref/1', 'autorouting', 'smart');

hlx = add_line(sub, 'Command_Slew_Limiter/1', 'Pack_CmdVelBus/1', 'autorouting', 'smart'); set_param(hlx, 'Name', 'linear_x');
haz = add_line(sub, 'Command_Slew_Limiter/2', 'Pack_CmdVelBus/2', 'autorouting', 'smart'); set_param(haz, 'Name', 'angular_z');
add_line(sub, 'Pack_CmdVelBus/1', 'cmd_vel/1', 'autorouting', 'smart');
end

%% ========================================================================
function add_task2_logging_subsystem(parent_path, sub_name, pos)
sub = [parent_path '/' sub_name];
add_block('simulink/Ports & Subsystems/Subsystem', sub, ...
    'Position', pos, 'BackgroundColor', '[0.93 0.93 0.93]');
Simulink.SubSystem.deleteContents(sub);

scalar_names = {'x','y','yaw','v_act','w_act','vL_act','vR_act','v_cmd','w_cmd', ...
                'fsm_state','active_lane','s_traveled','switch_count','y_scurve_ref','y_ref'};
scalar_ports = [1, 2, 3, 4, 5, 6, 7, 8, 9, 12, 13, 14, 15, 16, 17];

for i = 1:numel(scalar_names)
    yy = 25 + (i-1)*36;
    nm = scalar_names{i};
    add_block('simulink/Sources/In1', [sub '/in_' nm], ...
        'Position', [35 yy 65 yy+14], 'Port', num2str(scalar_ports(i)));
    add_block('simulink/Sinks/To Workspace', [sub '/log_' nm], ...
        'Position', [170 yy-4 280 yy+18], ...
        'VariableName', ['log_' nm], 'SaveFormat', 'Timeseries', 'SampleTime', '1/50');
    add_line(sub, ['in_' nm '/1'], ['log_' nm '/1'], 'autorouting', 'smart');
end

% Lane bus (port 10)
add_block('simulink/Sources/In1', [sub '/in_lane'], ...
    'Position', [35 585 65 599], 'Port', '10', 'OutDataTypeStr', 'Bus: LaneStateBus');
add_block('simulink/Signal Routing/Bus Selector', [sub '/sel_lane'], ...
    'Position', [115 565 125 630], 'OutputSignals', 'e_y,e_psi,confidence');
add_line(sub, 'in_lane/1', 'sel_lane/1', 'autorouting', 'smart');
lnames = {'e_y','e_psi','conf'};
for i = 1:3
    yy = 565 + (i-1)*30;
    add_block('simulink/Sinks/To Workspace', [sub '/log_' lnames{i}], ...
        'Position', [175 yy-4 285 yy+18], ...
        'VariableName', ['log_' lnames{i}], 'SaveFormat', 'Timeseries', 'SampleTime', '1/50');
    add_line(sub, ['sel_lane/' num2str(i)], ['log_' lnames{i} '/1'], 'autorouting', 'smart');
end

% Obstacle bus (port 11)
add_block('simulink/Sources/In1', [sub '/in_obs'], ...
    'Position', [35 675 65 689], 'Port', '11', 'OutDataTypeStr', 'Bus: ObstacleStateBus');
add_block('simulink/Signal Routing/Bus Selector', [sub '/sel_obs'], ...
    'Position', [115 655 125 720], 'OutputSignals', 'detected,dist_m,raw_m');
add_line(sub, 'in_obs/1', 'sel_obs/1', 'autorouting', 'smart');
onames = {'obs_det','obs_dist','obs_raw'};
for i = 1:3
    yy = 655 + (i-1)*30;
    add_block('simulink/Sinks/To Workspace', [sub '/log_' onames{i}], ...
        'Position', [175 yy-4 285 yy+18], ...
        'VariableName', ['log_' onames{i}], 'SaveFormat', 'Timeseries', 'SampleTime', '1/50');
    add_line(sub, ['sel_obs/' num2str(i)], ['log_' onames{i} '/1'], 'autorouting', 'smart');
end

% GUI Scopes
add_block('simulink/Sinks/Scope', [sub '/Scope_Lateral_Track'], ...
    'Position', [390 50 425 95], 'NumInputPorts', '3');
add_line(sub, 'in_y/1', 'Scope_Lateral_Track/1', 'autorouting', 'smart');
add_line(sub, 'in_y_scurve_ref/1', 'Scope_Lateral_Track/2', 'autorouting', 'smart');
add_line(sub, 'in_yaw/1', 'Scope_Lateral_Track/3', 'autorouting', 'smart');

add_block('simulink/Sinks/Scope', [sub '/Scope_Commands'], ...
    'Position', [390 190 425 245], 'NumInputPorts', '4');
add_line(sub, 'in_v_cmd/1', 'Scope_Commands/1', 'autorouting', 'smart');
add_line(sub, 'in_v_act/1', 'Scope_Commands/2', 'autorouting', 'smart');
add_line(sub, 'in_w_cmd/1', 'Scope_Commands/3', 'autorouting', 'smart');
add_line(sub, 'in_w_act/1', 'Scope_Commands/4', 'autorouting', 'smart');

add_block('simulink/Sinks/Scope', [sub '/Scope_FSM_and_ToF'], ...
    'Position', [390 360 425 415], 'NumInputPorts', '3');
add_line(sub, 'in_fsm_state/1', 'Scope_FSM_and_ToF/1', 'autorouting', 'smart');
add_line(sub, 'in_active_lane/1', 'Scope_FSM_and_ToF/2', 'autorouting', 'smart');
add_line(sub, 'sel_obs/2', 'Scope_FSM_and_ToF/3', 'autorouting', 'smart');
end
