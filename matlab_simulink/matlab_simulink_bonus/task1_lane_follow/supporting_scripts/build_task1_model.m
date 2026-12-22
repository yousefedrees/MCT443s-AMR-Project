function model_path = build_task1_model()
%BUILD_TASK1_MODEL Programmatically create task1_lane_follow.slx.
%   Builds a clean, portable, well-organized Simulink model using ONLY base
%   MATLAB + Simulink blocks and MATLAB Function blocks (no Stateflow or
%   ROS Toolbox dependency required to open/run).
%
%   Subsystems:
%     - Lane_Reference_and_Perception (30 Hz -> LaneStateBus)
%     - Task1_Obstacle_Sensor         (25 Hz -> ObstacleStateBus)
%     - Sensor_Odom_Interface         (50 Hz -> Odometry2DBus)
%     - Task1_Safety_and_Controller   (50 Hz -> CmdVelBus, fsm_state, active_lane)
%         * Safety_and_Speed_Supervisor
%         * Stanley_Controller (matches control_node.py)
%         * PID_Controller     (benchmark comparison)
%         * Command_Slew_Limiter
%     - AMR_4WD_Plant                 (continuous, minimal 4WD skid-steer + lag)
%     - Scopes_and_Logging            (50 Hz To Workspace + GUI Scopes)

script_dir = fileparts(mfilename('fullpath'));
task1_dir  = fileparts(script_dir);
bonus_dir  = fileparts(task1_dir);
addpath(fullfile(bonus_dir, 'common'));
addpath(fullfile(task1_dir, 'parameters'));
addpath(script_dir);

init_task1('safe', 'hardware', 'nominal_disturbance', 1);

mdl = 'task1_lane_follow';
model_path = fullfile(task1_dir, [mdl '.slx']);

if bdIsLoaded(mdl)
    close_system(mdl, 0);
end
if isfile(model_path)
    delete(model_path);
end

new_system(mdl);

% Solver & execution config (1/300 s is exact GCD of 50, 30, 25, 20 Hz)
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

% Portable relative-path PreLoadFcn (never uses hardcoded absolute paths)
preload_cmd = strjoin({
    'f_mdl = get_param(bdroot, ''FileName'');'
    'if ~isempty(f_mdl)'
    '    d_t1 = fileparts(f_mdl);'
    '    addpath(fullfile(d_t1, ''supporting_scripts''));'
    '    addpath(fullfile(fileparts(d_t1), ''common''));'
    '    configure_simulink_cache();'
    '    if ~evalin(''base'', ''exist(''''active_task_id'''',''''var'''') && active_task_id == 1 && exist(''''ctrl'''',''''var'''') && exist(''''LaneStateBus'''',''''var'''') && exist(''''CtrlParamsBus'''',''''var'''')'')'
    '        init_task1(''safe'', ''hardware'', ''nominal_disturbance'', 1);'
    '    end'
    'end'
}, newline);
set_param(mdl, 'PreLoadFcn', preload_cmd);

% Top-level title annotation
ann = Simulink.Annotation([mdl '/Header']);
ann.Text = sprintf([ ...
    'MCT443s AMR — Task 1: Single-Lane Following (Role 5 MATLAB/Simulink Bonus)\n' ...
    'Track: 10.0 m x 0.40 m (tape width 0.02 m, inner edges y = +/-0.190 m) | ROS REP-103 (+X fwd, +Y left, +Z up)\n' ...
    'Rates: Controller/Odom 50 Hz | Lane Perception 30 Hz | Obstacle 25 Hz | Plant continuous (ode4, dt = 1/300 s)\n' ...
    'Select controller via ctrl.ctrl_type: 1 = Stanley + Yaw-Rate Damping (default), 2 = Classical PID']);
ann.Position = [50, 15];
ann.FontSize = 10;
ann.HorizontalAlignment = 'left';

% Clock & constant active lane (+1 Right) and in_switch (0)
add_block('simulink/Sources/Clock', [mdl '/Sim_Time'], ...
    'Position', [45 140 75 170], 'DisplayTime', 'on');
add_block('simulink/Sources/Constant', [mdl '/Active_Lane_Const'], ...
    'Position', [45 205 90 235], 'Value', '1', 'OutDataTypeStr', 'double');
add_block('simulink/Sources/Constant', [mdl '/In_Switch_Zero'], ...
    'Position', [45 530 90 560], 'Value', '0', 'OutDataTypeStr', 'double');

% Shared perception & odom subsystems
add_lane_perception_subsystem(mdl, 'Lane_Reference_and_Perception', [190 120 400 280]);
add_task1_obstacle_subsystem(mdl, 'Task1_Obstacle_Sensor', [190 315 400 415]);
add_odom_interface_subsystem(mdl, 'Sensor_Odom_Interface', [190 450 400 610]);

% Controller subsystem
add_task1_controller_subsystem(mdl, 'Task1_Safety_and_Controller', [510 190 740 430]);

% Bus Selector for CmdVelBus
add_block('simulink/Signal Routing/Bus Selector', [mdl '/Unpack_CmdVel'], ...
    'Position', [805 215 815 295], ...
    'OutputSignals', 'linear_x,angular_z');

% Minimal 4WD skid-steer + actuator lag plant
add_amr_plant_subsystem(mdl, 'AMR_4WD_Plant', [885 180 1095 430]);

% Scopes & Logging subsystem
add_task1_logging_subsystem(mdl, 'Scopes_and_Logging', [1185 160 1365 490]);

% --- Top-level wiring ---
% Sim_Time
add_line(mdl, 'Sim_Time/1', 'Lane_Reference_and_Perception/5', 'autorouting', 'smart');
add_line(mdl, 'Sim_Time/1', 'Task1_Obstacle_Sensor/2', 'autorouting', 'smart');
add_line(mdl, 'Sim_Time/1', 'Sensor_Odom_Interface/7', 'autorouting', 'smart');
add_line(mdl, 'Sim_Time/1', 'Task1_Safety_and_Controller/4', 'autorouting', 'smart');

% Constants
add_line(mdl, 'Active_Lane_Const/1', 'Lane_Reference_and_Perception/4', 'autorouting', 'smart');
add_line(mdl, 'In_Switch_Zero/1', 'Sensor_Odom_Interface/6', 'autorouting', 'smart');

% Sensor buses -> Controller
hl = add_line(mdl, 'Lane_Reference_and_Perception/1', 'Task1_Safety_and_Controller/1', 'autorouting', 'smart');
set_param(hl, 'Name', '/perception/lane_state');
ho = add_line(mdl, 'Task1_Obstacle_Sensor/1', 'Task1_Safety_and_Controller/2', 'autorouting', 'smart');
set_param(ho, 'Name', '/perception/obstacle_state');
he = add_line(mdl, 'Sensor_Odom_Interface/1', 'Task1_Safety_and_Controller/3', 'autorouting', 'smart');
set_param(he, 'Name', '/odometry/filtered');

% Controller -> Plant
hc = add_line(mdl, 'Task1_Safety_and_Controller/1', 'Unpack_CmdVel/1', 'autorouting', 'smart');
set_param(hc, 'Name', '/cmd_vel');
add_line(mdl, 'Unpack_CmdVel/1', 'AMR_4WD_Plant/1', 'autorouting', 'smart');
add_line(mdl, 'Unpack_CmdVel/2', 'AMR_4WD_Plant/2', 'autorouting', 'smart');

% Plant feedback -> Sensors
hx   = add_line(mdl, 'AMR_4WD_Plant/1', 'Lane_Reference_and_Perception/1', 'autorouting', 'smart'); set_param(hx, 'Name', 'x');
hy   = add_line(mdl, 'AMR_4WD_Plant/2', 'Lane_Reference_and_Perception/2', 'autorouting', 'smart'); set_param(hy, 'Name', 'y');
hyaw = add_line(mdl, 'AMR_4WD_Plant/3', 'Lane_Reference_and_Perception/3', 'autorouting', 'smart'); set_param(hyaw, 'Name', 'yaw');

add_line(mdl, 'AMR_4WD_Plant/1', 'Task1_Obstacle_Sensor/1', 'autorouting', 'smart');

add_line(mdl, 'AMR_4WD_Plant/1', 'Sensor_Odom_Interface/1', 'autorouting', 'smart');
add_line(mdl, 'AMR_4WD_Plant/2', 'Sensor_Odom_Interface/2', 'autorouting', 'smart');
add_line(mdl, 'AMR_4WD_Plant/3', 'Sensor_Odom_Interface/3', 'autorouting', 'smart');
hva = add_line(mdl, 'AMR_4WD_Plant/4', 'Sensor_Odom_Interface/4', 'autorouting', 'smart'); set_param(hva, 'Name', 'v_act');
hwa = add_line(mdl, 'AMR_4WD_Plant/5', 'Sensor_Odom_Interface/5', 'autorouting', 'smart'); set_param(hwa, 'Name', 'w_act');

% Logging connections
add_line(mdl, 'AMR_4WD_Plant/1', 'Scopes_and_Logging/1', 'autorouting', 'smart');
add_line(mdl, 'AMR_4WD_Plant/2', 'Scopes_and_Logging/2', 'autorouting', 'smart');
add_line(mdl, 'AMR_4WD_Plant/3', 'Scopes_and_Logging/3', 'autorouting', 'smart');
add_line(mdl, 'AMR_4WD_Plant/4', 'Scopes_and_Logging/4', 'autorouting', 'smart');
add_line(mdl, 'AMR_4WD_Plant/5', 'Scopes_and_Logging/5', 'autorouting', 'smart');
add_line(mdl, 'AMR_4WD_Plant/6', 'Scopes_and_Logging/6', 'autorouting', 'smart');
add_line(mdl, 'AMR_4WD_Plant/7', 'Scopes_and_Logging/7', 'autorouting', 'smart');
add_line(mdl, 'Unpack_CmdVel/1', 'Scopes_and_Logging/8', 'autorouting', 'smart');
add_line(mdl, 'Unpack_CmdVel/2', 'Scopes_and_Logging/9', 'autorouting', 'smart');
add_line(mdl, 'Lane_Reference_and_Perception/1', 'Scopes_and_Logging/10', 'autorouting', 'smart');
add_line(mdl, 'Task1_Safety_and_Controller/2', 'Scopes_and_Logging/11', 'autorouting', 'smart');
add_line(mdl, 'Task1_Safety_and_Controller/3', 'Scopes_and_Logging/12', 'autorouting', 'smart');
add_line(mdl, 'Task1_Obstacle_Sensor/1', 'Scopes_and_Logging/13', 'autorouting', 'smart');
add_line(mdl, 'Lane_Reference_and_Perception/2', 'Scopes_and_Logging/14', 'autorouting', 'smart');

% Tidy appearance & zoom
set_param(mdl, 'ZoomFactor', 'FitSystem');
save_system(mdl, model_path);
fprintf('Built and saved: %s\n', model_path);
end

%% ========================================================================
function add_task1_obstacle_subsystem(parent_path, sub_name, pos)
sub = [parent_path '/' sub_name];
add_block('simulink/Ports & Subsystems/Subsystem', sub, ...
    'Position', pos, 'BackgroundColor', '[0.88 0.94 1.0]');
Simulink.SubSystem.deleteContents(sub);

add_block('simulink/Sources/In1', [sub '/x'],     'Position', [40 70 70 84], 'Port', '1');
add_block('simulink/Sources/In1', [sub '/t_now'], 'Position', [40 130 70 144], 'Port', '2');

fn = [sub '/Eval_T1_Obstacle'];
add_block('simulink/User-Defined Functions/MATLAB Function', fn, ...
    'Position', [150 55 360 165], 'BackgroundColor', '[0.94 0.97 1.0]');

code = strjoin({
    'function obs_bus = Eval_T1_Obstacle(x, t_now, robot, sensor, scen)'
    '% 25 Hz Task 1 obstacle sensor (clear unless scen.t1_obs_enable == 1).'
    'persistent det_latch'
    'if isempty(det_latch), det_latch = false; end'
    'raw_m = sensor.tof_max_range_m;'
    'if scen.t1_obs_enable > 0.5'
    '    d_true = scen.t1_obs_x_front_m - (x + robot.tof_x_m);'
    '    if d_true >= 0.0 && d_true <= sensor.tof_max_range_m'
    '        raw_m = max(sensor.tof_min_range_m, d_true);'
    '    elseif d_true < 0.0'
    '        raw_m = sensor.tof_min_range_m;'
    '    end'
    'end'
    'dist_m = raw_m;'
    'if dist_m <= sensor.obs_detect_dist_m'
    '    det_latch = true;'
    'elseif dist_m >= sensor.obs_clear_dist_m'
    '    det_latch = false;'
    'end'
    'obs_bus = struct(''detected'', det_latch, ''dist_m'', dist_m, ''raw_m'', raw_m, ''stamp_s'', t_now);'
    'end'
}, newline);

set_mlfn_script(fn, code, ...
    {'robot','Bus: RobotParamsBus',true; 'sensor','Bus: SensorParamsBus',true; 'scen','Bus: ScenParamsBus',true}, ...
    {'obs_bus','Bus: ObstacleStateBus'}, '1/25');

add_block('simulink/Sinks/Out1', [sub '/obs_bus'], ...
    'Position', [430 103 460 117], 'Port', '1', 'OutDataTypeStr', 'Bus: ObstacleStateBus');

add_line(sub, 'x/1', 'Eval_T1_Obstacle/1', 'autorouting', 'smart');
add_line(sub, 't_now/1', 'Eval_T1_Obstacle/2', 'autorouting', 'smart');
add_line(sub, 'Eval_T1_Obstacle/1', 'obs_bus/1', 'autorouting', 'smart');
end

%% ========================================================================
function add_task1_controller_subsystem(parent_path, sub_name, pos)
sub = [parent_path '/' sub_name];
add_block('simulink/Ports & Subsystems/Subsystem', sub, ...
    'Position', pos, 'BackgroundColor', '[0.86 0.96 0.88]');
Simulink.SubSystem.deleteContents(sub);

ann = Simulink.Annotation([sub '/Title']);
ann.Text = sprintf(['50 Hz Task 1 Controller (Matches control_node.py Stanley Law + PID Benchmark)\n' ...
    'FSM: 0=WAIT, 1=LANE_FOLLOW, 5=FINISH_COAST, 6=FINISHED, 7=SAFE_STOP, 8=EMERGENCY_STOP']);
ann.Position = [40, 12];
ann.FontSize = 9;
ann.HorizontalAlignment = 'left';

% Inports
add_block('simulink/Sources/In1', [sub '/lane_bus'], 'Position', [35 110 65 124], 'Port', '1', 'OutDataTypeStr', 'Bus: LaneStateBus');
add_block('simulink/Sources/In1', [sub '/obs_bus'],  'Position', [35 175 65 189], 'Port', '2', 'OutDataTypeStr', 'Bus: ObstacleStateBus');
add_block('simulink/Sources/In1', [sub '/odom_bus'], 'Position', [35 240 65 254], 'Port', '3', 'OutDataTypeStr', 'Bus: Odometry2DBus');
add_block('simulink/Sources/In1', [sub '/t_now'],    'Position', [35 305 65 319], 'Port', '4');

% 1. Safety & Speed Supervisor (50 Hz)
sup = [sub '/Safety_and_Speed_Supervisor'];
add_block('simulink/User-Defined Functions/MATLAB Function', sup, ...
    'Position', [140 85 370 345], 'BackgroundColor', '[0.99 0.97 0.84]');

sup_code = strjoin({
    'function [fsm_state, v_target, w_override, use_override, allow_slew, ey_safe, epsi_safe, v_est, w_est, reset_pid, s_traveled] = ...'
    '    Safety_and_Speed_Supervisor(lane_bus, obs_bus, odom_bus, t_now, ctrl)'
    '% Matches control_node.py Task 1 safety guards, progress integration, and finish logic.'
    'persistent s_acc state_code latched_estop lane_valid_ever last_good_conf_t coast_yaw has_coast prev_cmd_v'
    'dt = 0.02;'
    'if isempty(s_acc)'
    '    s_acc = 0.0; state_code = 0.0; latched_estop = false;'
    '    lane_valid_ever = false; last_good_conf_t = -1e9;'
    '    coast_yaw = 0.0; has_coast = false; prev_cmd_v = 0.0;'
    'end'
    'v_target = 0.0; w_override = 0.0; use_override = 1.0; allow_slew = 1.0;'
    'ey_safe = 0.0; epsi_safe = 0.0; v_est = 0.0; w_est = 0.0; reset_pid = 1.0;'
    ''
    '% Track valid lane updates'
    'lane_fin = isfinite(lane_bus.e_y) && isfinite(lane_bus.e_psi) && isfinite(lane_bus.confidence);'
    'if lane_fin && lane_bus.confidence >= ctrl.min_confidence && (t_now - lane_bus.stamp_s) <= ctrl.lane_timeout_s'
    '    lane_valid_ever = true;'
    '    last_good_conf_t = lane_bus.stamp_s;'
    'end'
    ''
    '% Latched terminal states'
    'if state_code == 6.0'
    '    allow_slew = 0.0; prev_cmd_v = 0.0;'
    '    fsm_state = state_code; s_traveled = s_acc; return;'
    'end'
    'if latched_estop'
    '    state_code = 8.0; allow_slew = 0.0; prev_cmd_v = 0.0;'
    '    fsm_state = state_code; s_traveled = s_acc; return;'
    'end'
    ''
    '% 1. Obstacle E-stop & freshness'
    'if ctrl.require_obstacle_topic > 0.5'
    '    if (t_now - obs_bus.stamp_s) > ctrl.obstacle_timeout_s'
    '        state_code = 7.0; fsm_state = state_code; s_traveled = s_acc; return;'
    '    end'
    '    if obs_bus.detected || (isfinite(obs_bus.dist_m) && obs_bus.dist_m > 0.01 && obs_bus.dist_m < ctrl.obstacle_stop_dist_m)'
    '        if ctrl.latch_emergency_stop > 0.5, latched_estop = true; end'
    '        state_code = 8.0; allow_slew = 0.0; prev_cmd_v = 0.0;'
    '        fsm_state = state_code; s_traveled = s_acc; return;'
    '    end'
    'end'
    ''
    '% 2. Odometry freshness, finiteness, covariance, and raw IMU/odom liveness'
    'odom_fin = isfinite(odom_bus.x) && isfinite(odom_bus.y) && isfinite(odom_bus.yaw) && ...'
    '           isfinite(odom_bus.vx) && isfinite(odom_bus.wz) && isfinite(odom_bus.vx_cov) && isfinite(odom_bus.wz_cov);'
    'if (t_now - odom_bus.stamp_s) > ctrl.odom_timeout_s || ~odom_fin || ...'
    '   odom_bus.vx_cov < 0 || odom_bus.wz_cov < 0 || ...'
    '   odom_bus.vx_cov > ctrl.max_ekf_vx_cov || odom_bus.wz_cov > ctrl.max_ekf_wz_cov || ...'
    '   ~odom_bus.raw_odom_ok || ~odom_bus.raw_imu_ok'
    '    state_code = 7.0; fsm_state = state_code; s_traveled = s_acc; return;'
    'end'
    ''
    '% 3. Lane freshness & finiteness'
    'if (t_now - lane_bus.stamp_s) > ctrl.lane_timeout_s || ~lane_fin'
    '    state_code = 7.0; fsm_state = state_code; s_traveled = s_acc; return;'
    'end'
    ''
    'v_est = odom_bus.vx; w_est = odom_bus.wz; yaw_est = odom_bus.yaw;'
    'ey = lane_bus.e_y; epsi = lane_bus.e_psi; conf = lane_bus.confidence;'
    ''
    '% Progress integration (matches control_node.py lines 841-851)'
    'if conf >= ctrl.min_confidence'
    '    cos_h = max(0.0, cos(epsi));'
    'elseif has_coast'
    '    dh = atan2(sin(yaw_est - coast_yaw), cos(yaw_est - coast_yaw));'
    '    cos_h = max(0.0, cos(dh));'
    'else'
    '    cos_h = 1.0;'
    'end'
    'if t_now > 0.0'
    '    s_acc = s_acc + max(0.0, v_est) * cos_h * dt;'
    'end'
    ''
    'd_rem = ctrl.target_distance_m - s_acc;'
    'stop_tol = 0.0; if ctrl.brake_after_target < 0.5, stop_tol = ctrl.finish_stop_tol_m; end'
    'if d_rem <= stop_tol'
    '    state_code = 6.0; allow_slew = 0.0; prev_cmd_v = 0.0;'
    '    fsm_state = state_code; s_traveled = s_acc; return;'
    'end'
    ''
    'if ctrl.brake_after_target > 0.5'
    '    v_cap = ctrl.v_cruise;'
    'else'
    '    v_cap = sqrt(max(0.0, 2.0 * ctrl.finish_decel_m_s2 * d_rem));'
    'end'
    ''
    '% Normal lane following'
    'if conf >= ctrl.min_confidence'
    '    state_code = 1.0;'
    '    coast_yaw = atan2(sin(yaw_est + epsi), cos(yaw_est + epsi));'
    '    has_coast = true;'
    '    ey_ex = max(0.0, abs(ey) - 0.005);'
    '    ep_ex = max(0.0, abs(epsi) - 0.015);'
    '    v_err = ctrl.v_cruise / (1.0 + ctrl.speed_scale_ey * ey_ex + ctrl.speed_scale_epsi * ep_ex);'
    '    v_target = min(max(ctrl.v_min, v_err), v_cap);'
    '    ey_safe = ey; epsi_safe = epsi;'
    '    use_override = 0.0; reset_pid = 0.0;'
    '    prev_cmd_v = v_target;'
    '    fsm_state = state_code; s_traveled = s_acc; return;'
    'end'
    ''
    '% Case A: Finish heading-hold coast'
    'if lane_valid_ever && d_rem <= ctrl.finish_coast_zone_m'
    '    state_code = 5.0;'
    '    v_target = min(ctrl.v_cruise, v_cap);'
    '    if has_coast'
    '        herr = atan2(sin(coast_yaw - yaw_est), cos(coast_yaw - yaw_est));'
    '        w_override = ctrl.k_psi_coast * herr - ctrl.k_d_yaw * w_est;'
    '    else'
    '        w_override = -ctrl.k_d_yaw * w_est;'
    '    end'
    '    prev_cmd_v = v_target;'
    '    fsm_state = state_code; s_traveled = s_acc; return;'
    'end'
    ''
    '% Case B: Brief confidence drop grace'
    'if (t_now - last_good_conf_t) <= ctrl.confidence_grace_s'
    '    state_code = 7.0;'
    '    v_target = min(0.5 * prev_cmd_v, v_cap);'
    '    w_override = -ctrl.k_d_yaw * w_est;'
    '    prev_cmd_v = v_target;'
    '    fsm_state = state_code; s_traveled = s_acc; return;'
    'end'
    ''
    '% Case C: Sustained lost lane -> safe stop'
    'state_code = 7.0; v_target = 0.0; w_override = 0.0; prev_cmd_v = 0.0;'
    'fsm_state = state_code; s_traveled = s_acc;'
    'end'
}, newline);

set_mlfn_script(sup, sup_code, ...
    {'ctrl','Bus: CtrlParamsBus',true}, ...
    {'lane_bus','Bus: LaneStateBus'; 'obs_bus','Bus: ObstacleStateBus'; 'odom_bus','Bus: Odometry2DBus'}, ...
    '1/50');

% 2. Stanley + Yaw-Rate Damping Controller (50 Hz)
st = [sub '/Stanley_Controller'];
add_block('simulink/User-Defined Functions/MATLAB Function', st, ...
    'Position', [470 140 655 260], 'BackgroundColor', '[0.80 0.94 0.82]');
st_code = strjoin({
    'function w_stanley = Stanley_Controller(e_y, e_psi, v_est, w_est, ctrl)'
    '% Nonlinear Stanley-inspired lateral & heading control + EKF yaw-rate damping.'
    'v_eff = max(v_est, 0.0);'
    'w_stanley = ctrl.k_psi * e_psi + ctrl.k_w * atan2(ctrl.k_e * e_y, v_eff + ctrl.k_soft) - ctrl.k_d_yaw * w_est;'
    'end'
}, newline);
set_mlfn_script(st, st_code, {'ctrl','Bus: CtrlParamsBus',true}, {}, '1/50');

% 3. Classical PID Benchmark Controller (50 Hz)
pb = [sub '/PID_Controller'];
add_block('simulink/User-Defined Functions/MATLAB Function', pb, ...
    'Position', [470 295 655 415], 'BackgroundColor', '[0.88 0.90 0.98]');
pb_code = strjoin({
    'function w_pid = PID_Controller(e_y, e_psi, reset_pid, pid)'
    '% Discrete PID lateral controller with filtered derivative & anti-windup clamp.'
    'persistent int_ey prev_ey dey_filt initialized'
    'dt = 0.02;'
    'if isempty(initialized) || reset_pid > 0.5'
    '    initialized = true; int_ey = 0.0; prev_ey = e_y; dey_filt = 0.0;'
    'end'
    'int_ey = int_ey + pid.ki_y * e_y * dt;'
    'int_ey = max(-pid.i_clamp, min(pid.i_clamp, int_ey));'
    'dey_raw = (e_y - prev_ey) / dt;'
    'alpha_d = dt / max(pid.d_tau_s + dt, dt);'
    'dey_filt = (1.0 - alpha_d) * dey_filt + alpha_d * dey_raw;'
    'prev_ey = e_y;'
    'w_pid = pid.kp_y * e_y + int_ey + pid.kd_y * dey_filt;'
    'if pid.use_heading > 0.5'
    '    w_pid = w_pid + pid.kp_psi * e_psi;'
    'end'
    'end'
}, newline);
set_mlfn_script(pb, pb_code, {'pid','Bus: PidParamsBus',true}, {}, '1/50');

% 4. Controller selector & override switch
add_block('simulink/Sources/Constant', [sub '/Ctrl_Type_Const'], ...
    'Position', [470 435 565 460], 'Value', 'ctrl.ctrl_type', 'OutDataTypeStr', 'double');
add_block('simulink/Signal Routing/Switch', [sub '/Select_Stanley_vs_PID'], ...
    'Position', [715 245 755 305], 'Criteria', 'u2 > Threshold', 'Threshold', '1.5');
add_block('simulink/Signal Routing/Switch', [sub '/Select_Override_w'], ...
    'Position', [805 190 845 250], 'Criteria', 'u2 > Threshold', 'Threshold', '0.5');

% 5. Command Slew-Rate Limiter (50 Hz)
sl = [sub '/Command_Slew_Limiter'];
add_block('simulink/User-Defined Functions/MATLAB Function', sl, ...
    'Position', [905 120 1085 240], 'BackgroundColor', '[0.93 0.96 0.93]');
sl_code = strjoin({
    'function [v_cmd, w_cmd] = Command_Slew_Limiter(v_target, w_target, allow_slew, ctrl)'
    '% Asymmetric acceleration slew limiter matching control_node.py _slew_limit.'
    'persistent cmd_v cmd_w'
    'dt = 0.02;'
    'if isempty(cmd_v), cmd_v = 0.0; cmd_w = 0.0; end'
    'if allow_slew < 0.5'
    '    cmd_v = max(0.0, min(ctrl.v_cruise, v_target));'
    '    cmd_w = max(-ctrl.max_ang_vel, min(ctrl.max_ang_vel, w_target));'
    'else'
    '    dv = v_target - cmd_v;'
    '    dv = max(-ctrl.max_lin_decel * dt, min(ctrl.max_lin_accel * dt, dv));'
    '    cmd_v = max(0.0, min(ctrl.v_cruise, cmd_v + dv));'
    '    wc = max(-ctrl.max_ang_vel, min(ctrl.max_ang_vel, w_target));'
    '    dw = max(-ctrl.max_ang_accel * dt, min(ctrl.max_ang_accel * dt, wc - cmd_w));'
    '    cmd_w = max(-ctrl.max_ang_vel, min(ctrl.max_ang_vel, cmd_w + dw));'
    'end'
    'v_cmd = cmd_v; w_cmd = cmd_w;'
    'end'
}, newline);
set_mlfn_script(sl, sl_code, {'ctrl','Bus: CtrlParamsBus',true}, {}, '1/50');

% 6. Pack CmdVelBus
bc = [sub '/Pack_CmdVelBus'];
add_block('simulink/Signal Routing/Bus Creator', bc, ...
    'Position', [1145 130 1155 230], 'Inputs', '2', ...
    'OutDataTypeStr', 'Bus: CmdVelBus', 'NonVirtualBus', 'on');

% Outports
add_block('simulink/Sinks/Out1', [sub '/cmd_vel'],   'Position', [1215 173 1245 187], 'Port', '1', 'OutDataTypeStr', 'Bus: CmdVelBus');
add_block('simulink/Sinks/Out1', [sub '/fsm_state'], 'Position', [1215 70  1245 84],  'Port', '2');
add_block('simulink/Sinks/Out1', [sub '/s_traveled'],'Position', [1215 390 1245 404], 'Port', '3');

% Wiring
add_line(sub, 'lane_bus/1', 'Safety_and_Speed_Supervisor/1', 'autorouting', 'smart');
add_line(sub, 'obs_bus/1',  'Safety_and_Speed_Supervisor/2', 'autorouting', 'smart');
add_line(sub, 'odom_bus/1', 'Safety_and_Speed_Supervisor/3', 'autorouting', 'smart');
add_line(sub, 't_now/1',    'Safety_and_Speed_Supervisor/4', 'autorouting', 'smart');

% Supervisor outputs: 1=fsm, 2=v_tgt, 3=w_ovr, 4=use_ovr, 5=allow_slew, 6=ey, 7=epsi, 8=v_est, 9=w_est, 10=rst, 11=s
add_line(sub, 'Safety_and_Speed_Supervisor/1',  'fsm_state/1', 'autorouting', 'smart');
add_line(sub, 'Safety_and_Speed_Supervisor/2',  'Command_Slew_Limiter/1', 'autorouting', 'smart');
add_line(sub, 'Safety_and_Speed_Supervisor/3',  'Select_Override_w/1', 'autorouting', 'smart');
add_line(sub, 'Safety_and_Speed_Supervisor/4',  'Select_Override_w/2', 'autorouting', 'smart');
add_line(sub, 'Safety_and_Speed_Supervisor/5',  'Command_Slew_Limiter/3', 'autorouting', 'smart');
add_line(sub, 'Safety_and_Speed_Supervisor/6',  'Stanley_Controller/1', 'autorouting', 'smart');
add_line(sub, 'Safety_and_Speed_Supervisor/7',  'Stanley_Controller/2', 'autorouting', 'smart');
add_line(sub, 'Safety_and_Speed_Supervisor/8',  'Stanley_Controller/3', 'autorouting', 'smart');
add_line(sub, 'Safety_and_Speed_Supervisor/9',  'Stanley_Controller/4', 'autorouting', 'smart');
add_line(sub, 'Safety_and_Speed_Supervisor/6',  'PID_Controller/1', 'autorouting', 'smart');
add_line(sub, 'Safety_and_Speed_Supervisor/7',  'PID_Controller/2', 'autorouting', 'smart');
add_line(sub, 'Safety_and_Speed_Supervisor/10', 'PID_Controller/3', 'autorouting', 'smart');
add_line(sub, 'Safety_and_Speed_Supervisor/11', 's_traveled/1', 'autorouting', 'smart');

add_line(sub, 'PID_Controller/1',     'Select_Stanley_vs_PID/1', 'autorouting', 'smart');
add_line(sub, 'Ctrl_Type_Const/1',    'Select_Stanley_vs_PID/2', 'autorouting', 'smart');
add_line(sub, 'Stanley_Controller/1', 'Select_Stanley_vs_PID/3', 'autorouting', 'smart');
add_line(sub, 'Select_Stanley_vs_PID/1', 'Select_Override_w/3', 'autorouting', 'smart');
add_line(sub, 'Select_Override_w/1',     'Command_Slew_Limiter/2', 'autorouting', 'smart');

hlx = add_line(sub, 'Command_Slew_Limiter/1', 'Pack_CmdVelBus/1', 'autorouting', 'smart'); set_param(hlx, 'Name', 'linear_x');
haz = add_line(sub, 'Command_Slew_Limiter/2', 'Pack_CmdVelBus/2', 'autorouting', 'smart'); set_param(haz, 'Name', 'angular_z');
add_line(sub, 'Pack_CmdVelBus/1', 'cmd_vel/1', 'autorouting', 'smart');
end

%% ========================================================================
function add_task1_logging_subsystem(parent_path, sub_name, pos)
sub = [parent_path '/' sub_name];
add_block('simulink/Ports & Subsystems/Subsystem', sub, ...
    'Position', pos, 'BackgroundColor', '[0.93 0.93 0.93]');
Simulink.SubSystem.deleteContents(sub);

scalar_names = {'x','y','yaw','v_act','w_act','vL_act','vR_act','v_cmd','w_cmd', ...
                'fsm_state','s_traveled','y_ref'};
scalar_ports = [1, 2, 3, 4, 5, 6, 7, 8, 9, 11, 12, 14];

for i = 1:numel(scalar_names)
    yy = 30 + (i-1)*40;
    nm = scalar_names{i};
    add_block('simulink/Sources/In1', [sub '/in_' nm], ...
        'Position', [40 yy 70 yy+14], 'Port', num2str(scalar_ports(i)));
    add_block('simulink/Sinks/To Workspace', [sub '/log_' nm], ...
        'Position', [170 yy-4 270 yy+18], ...
        'VariableName', ['log_' nm], 'SaveFormat', 'Timeseries', 'SampleTime', '1/50');
    add_line(sub, ['in_' nm '/1'], ['log_' nm '/1'], 'autorouting', 'smart');
end

% Unpack lane_bus (port 10)
add_block('simulink/Sources/In1', [sub '/in_lane'], ...
    'Position', [40 530 70 544], 'Port', '10', 'OutDataTypeStr', 'Bus: LaneStateBus');
add_block('simulink/Signal Routing/Bus Selector', [sub '/sel_lane'], ...
    'Position', [115 510 125 580], 'OutputSignals', 'e_y,e_psi,confidence');
add_line(sub, 'in_lane/1', 'sel_lane/1', 'autorouting', 'smart');
lnames = {'e_y','e_psi','conf'};
for i = 1:3
    yy = 510 + (i-1)*32;
    add_block('simulink/Sinks/To Workspace', [sub '/log_' lnames{i}], ...
        'Position', [175 yy-4 275 yy+18], ...
        'VariableName', ['log_' lnames{i}], 'SaveFormat', 'Timeseries', 'SampleTime', '1/50');
    add_line(sub, ['sel_lane/' num2str(i)], ['log_' lnames{i} '/1'], 'autorouting', 'smart');
end

% Unpack obs_bus (port 13)
add_block('simulink/Sources/In1', [sub '/in_obs'], ...
    'Position', [40 625 70 639], 'Port', '13', 'OutDataTypeStr', 'Bus: ObstacleStateBus');
add_block('simulink/Signal Routing/Bus Selector', [sub '/sel_obs'], ...
    'Position', [115 612 125 656], 'OutputSignals', 'detected,dist_m');
add_line(sub, 'in_obs/1', 'sel_obs/1', 'autorouting', 'smart');
onames = {'obs_det','obs_dist'};
for i = 1:2
    yy = 612 + (i-1)*32;
    add_block('simulink/Sinks/To Workspace', [sub '/log_' onames{i}], ...
        'Position', [175 yy-4 275 yy+18], ...
        'VariableName', ['log_' onames{i}], 'SaveFormat', 'Timeseries', 'SampleTime', '1/50');
    add_line(sub, ['sel_obs/' num2str(i)], ['log_' onames{i} '/1'], 'autorouting', 'smart');
end

% Interactive GUI Scopes for quick student inspection
add_block('simulink/Sinks/Scope', [sub '/Scope_Lateral_Error'], ...
    'Position', [380 55 415 95], 'NumInputPorts', '2');
add_line(sub, 'in_y/1', 'Scope_Lateral_Error/1', 'autorouting', 'smart');
add_line(sub, 'in_yaw/1', 'Scope_Lateral_Error/2', 'autorouting', 'smart');

add_block('simulink/Sinks/Scope', [sub '/Scope_Velocities'], ...
    'Position', [380 190 415 245], 'NumInputPorts', '4');
add_line(sub, 'in_v_cmd/1', 'Scope_Velocities/1', 'autorouting', 'smart');
add_line(sub, 'in_v_act/1', 'Scope_Velocities/2', 'autorouting', 'smart');
add_line(sub, 'in_w_cmd/1', 'Scope_Velocities/3', 'autorouting', 'smart');
add_line(sub, 'in_w_act/1', 'Scope_Velocities/4', 'autorouting', 'smart');

add_block('simulink/Sinks/Scope', [sub '/Scope_FSM_State'], ...
    'Position', [380 415 415 450], 'NumInputPorts', '1');
add_line(sub, 'in_fsm_state/1', 'Scope_FSM_State/1', 'autorouting', 'smart');
end
