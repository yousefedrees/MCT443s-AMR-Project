function add_lane_perception_subsystem(parent_path, sub_name, pos)
%ADD_LANE_PERCEPTION_SUBSYSTEM 30 Hz virtual /perception/lane_state model.
%   Reuses the exact lane_node.py output geometry & sign convention (REP-103):
%     - active_lane = +1 -> Right lane center y_lane = track.y_right_lane_m (0.00 m)
%     - active_lane = -1 -> Left  lane center y_lane = track.y_left_lane_m  (0.40 m)
%     - e_y   = (y_lane - y) / cos(yaw)  [+ = lane center is LEFT of robot]
%     - e_psi = wrap(-yaw)               [+ = lane direction points LEFT of robot]
%   Applies EMA smoothing (alpha = 0.75, reset on lane flip), finish-zone BEV
%   tape cutoff (x > sensor.lane_lost_x_m), seeded noise, and optional faults
%   (NaN, confidence dropout, stream freeze). Does NOT duplicate camera driver
%   or OpenCV pipeline.
%
%   Inports:  1: x, 2: y, 3: yaw, 4: active_lane (+1/-1), 5: t_now
%   Outports: 1: lane_bus (LaneStateBus), 2: y_ref_true [m]

sub = [parent_path '/' sub_name];
add_block('simulink/Ports & Subsystems/Subsystem', sub, ...
    'Position', pos, ...
    'BackgroundColor', '[0.88 0.94 1.0]');
Simulink.SubSystem.deleteContents(sub);

ann = Simulink.Annotation([sub '/Title']);
ann.Text = sprintf(['30 Hz Lane Perception Abstraction (Mirrors /perception/lane_state)\n' ...
    'REP-103: e_y = (y_lane - y)/cos(yaw) at X_robot=0, e_psi = wrap(-yaw), EMA alpha=0.75']);
ann.Position = [40, 15];
ann.FontSize = 9;
ann.HorizontalAlignment = 'left';

names = {'x','y','yaw','active_lane','t_now'};
for i = 1:numel(names)
    yy = 70 + (i-1)*45;
    add_block('simulink/Sources/In1', [sub '/' names{i}], ...
        'Position', [40 yy 70 yy+14], 'Port', num2str(i));
end

add_block('simulink/Sources/Random Number', [sub '/Noise_Lane'], ...
    'Position', [40 305 70 335], ...
    'Mean', '[0 0]', ...
    'Variance', '[1 1]', ...
    'Seed', '[101 102]', ...
    'SampleTime', '1/30');

fn = [sub '/Compute_LaneStateBus'];
add_block('simulink/User-Defined Functions/MATLAB Function', fn, ...
    'Position', [190 65 400 340], ...
    'BackgroundColor', '[0.94 0.97 1.0]');

code = strjoin({
    'function [lane_bus, y_ref_true] = Compute_LaneStateBus(x, y, yaw, active_lane, t_now, z_noise, track, sensor, scen)'
    '% Virtual 30 Hz lane_node output (no duplicate OpenCV pipeline).'
    'persistent filt_ey filt_epsi has_filt prev_lane last_valid_ey last_valid_epsi last_valid_t last_bus'
    'if isempty(has_filt)'
    '    has_filt = false;'
    '    filt_ey = 0.0; filt_epsi = 0.0;'
    '    prev_lane = active_lane;'
    '    last_valid_ey = 0.0; last_valid_epsi = 0.0; last_valid_t = t_now;'
    '    last_bus = struct(''e_y'', 0.0, ''e_psi'', 0.0, ''confidence'', sensor.lane_nom_conf, ''stamp_s'', t_now);'
    'end'
    'if active_lane >= 0'
    '    y_ref_true = track.y_right_lane_m;'
    'else'
    '    y_ref_true = track.y_left_lane_m;'
    'end'
    ''
    '% Reset EMA filter when target active lane flips (prevents cross-lane lag)'
    'if (active_lane >= 0) ~= (prev_lane >= 0)'
    '    has_filt = false;'
    '    prev_lane = active_lane;'
    'end'
    ''
    '% Optional stream freeze fault (staleness timeout)'
    'if scen.fault_lane_freeze_en > 0.5 && t_now >= scen.fault_t_start_s && t_now <= scen.fault_t_end_s'
    '    lane_bus = last_bus;'
    '    return;'
    'end'
    ''
    '% Exact REP-103 intersection of straight lane y = y_ref_true with robot axis X_r = 0'
    'e_psi_true = atan2(sin(-yaw), cos(-yaw));'
    'cos_p = cos(yaw);'
    'if abs(cos_p) < 0.25'
    '    cos_p = 0.25 * sign(cos_p + (cos_p == 0));'
    'end'
    'e_y_true = (y_ref_true - y) / cos_p;'
    ''
    '% Check tape visibility in BEV (ends near x = lane_lost_x_m)'
    'conf = sensor.lane_nom_conf;'
    'if x > sensor.lane_lost_x_m && scen.enable_finish_tape_loss > 0.5'
    '    conf = 0.0;'
    'end'
    '% Optional low-confidence dropout fault'
    'if scen.fault_lane_drop_en > 0.5 && t_now >= scen.fault_t_start_s && t_now <= scen.fault_t_end_s'
    '    conf = 0.05;'
    'end'
    ''
    'ns = double(scen.enable_noise > 0.5);'
    'if conf >= 0.30'
    '    ey_raw = e_y_true + ns * sensor.lane_ey_noise_std_m * z_noise(1);'
    '    epsi_raw = e_psi_true + ns * sensor.lane_epsi_noise_rad * z_noise(2);'
    '    a = sensor.lane_ema_alpha;'
    '    if ~has_filt'
    '        filt_ey = ey_raw; filt_epsi = epsi_raw; has_filt = true;'
    '    else'
    '        filt_ey = a * ey_raw + (1.0 - a) * filt_ey;'
    '        filt_epsi = a * epsi_raw + (1.0 - a) * filt_epsi;'
    '    end'
    '    ey_out = filt_ey; epsi_out = filt_epsi;'
    '    last_valid_ey = ey_out; last_valid_epsi = epsi_out; last_valid_t = t_now;'
    'else'
    '    % Matches lane_node.py lines 577-584 hold/reset behavior'
    '    if (t_now - last_valid_t) > sensor.lane_lost_timeout_s'
    '        ey_out = 0.0; epsi_out = 0.0; has_filt = false;'
    '    else'
    '        ey_out = last_valid_ey; epsi_out = last_valid_epsi;'
    '    end'
    'end'
    ''
    '% Optional NaN injection fault'
    'if scen.fault_lane_nan_en > 0.5 && t_now >= scen.fault_t_start_s && t_now <= scen.fault_t_end_s'
    '    ey_out = NaN;'
    'end'
    ''
    'lane_bus = struct(''e_y'', ey_out, ''e_psi'', epsi_out, ''confidence'', conf, ''stamp_s'', t_now);'
    'last_bus = lane_bus;'
    'end'
}, newline);

set_mlfn_script(fn, code, ...
    {'track', 'Bus: TrackParamsBus', true; ...
     'sensor', 'Bus: SensorParamsBus', true; ...
     'scen', 'Bus: ScenParamsBus', true}, ...
    {'lane_bus', 'Bus: LaneStateBus'}, ...
    '1/30');

add_block('simulink/Sinks/Out1', [sub '/lane_bus'], ...
    'Position', [480 135 510 149], 'Port', '1', ...
    'OutDataTypeStr', 'Bus: LaneStateBus');
add_block('simulink/Sinks/Out1', [sub '/y_ref_true'], ...
    'Position', [480 260 510 274], 'Port', '2');

for i = 1:numel(names)
    add_line(sub, [names{i} '/1'], ['Compute_LaneStateBus/' num2str(i)], 'autorouting', 'smart');
end
add_line(sub, 'Noise_Lane/1', 'Compute_LaneStateBus/6', 'autorouting', 'smart');
h = add_line(sub, 'Compute_LaneStateBus/1', 'lane_bus/1', 'autorouting', 'smart');
set_param(h, 'Name', 'LaneStateBus');
add_line(sub, 'Compute_LaneStateBus/2', 'y_ref_true/1', 'autorouting', 'smart');
end
