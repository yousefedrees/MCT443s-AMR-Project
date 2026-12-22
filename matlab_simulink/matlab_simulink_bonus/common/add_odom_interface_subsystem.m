function add_odom_interface_subsystem(parent_path, sub_name, pos)
%ADD_ODOM_INTERFACE_SUBSYSTEM 50 Hz virtual /odometry/filtered interface.
%   Samples true plant state at 50 Hz (Ts = 1/50 s), adds optional seeded
%   Gaussian noise, optional 4WD lateral slip bias during lane switches, and
%   optional fault injection (NaN, staleness, raw IMU/odom dropout), and packs
%   Odometry2DBus mirroring /odometry/filtered + /wheel/odom_raw + /imu/data_raw.
%
%   Note: Does NOT duplicate Role 4's EKF implementation; represents the
%   already-implemented robot_localization EKF output stream contract.
%
%   Inports:  1: x, 2: y, 3: yaw, 4: v_act, 5: w_act, 6: in_switch (0/1), 7: t_now
%   Outports: 1: odom_bus (Odometry2DBus)

sub = [parent_path '/' sub_name];
add_block('simulink/Ports & Subsystems/Subsystem', sub, ...
    'Position', pos, ...
    'BackgroundColor', '[0.88 0.94 1.0]');
Simulink.SubSystem.deleteContents(sub);

ann = Simulink.Annotation([sub '/Title']);
ann.Text = sprintf(['50 Hz EKF Odometry Interface (Mirrors /odometry/filtered + Raw Liveness)\n' ...
    'Reproducible seeded noise (scen.enable_noise) + optional fault injection']);
ann.Position = [40, 15];
ann.FontSize = 9;
ann.HorizontalAlignment = 'left';

names = {'x','y','yaw','v_act','w_act','in_switch','t_now'};
for i = 1:numel(names)
    yy = 65 + (i-1)*38;
    add_block('simulink/Sources/In1', [sub '/' names{i}], ...
        'Position', [40 yy 70 yy+14], 'Port', num2str(i));
end

% 4 seeded standard-normal Random Number sources at 50 Hz
add_block('simulink/Sources/Random Number', [sub '/Noise_Odom'], ...
    'Position', [40 345 70 375], ...
    'Mean', '[0 0 0 0 0]', ...
    'Variance', '[1 1 1 1 1]', ...
    'Seed', '[201 202 203 204 205]', ...
    'SampleTime', '1/50');

% MATLAB Function @ 50 Hz producing Odometry2DBus
fn = [sub '/Pack_Odometry2DBus'];
add_block('simulink/User-Defined Functions/MATLAB Function', fn, ...
    'Position', [190 60 390 385], ...
    'BackgroundColor', '[0.94 0.97 1.0]');

code = strjoin({
    'function odom_bus = Pack_Odometry2DBus(x, y, yaw, v_act, w_act, in_switch, t_now, z_noise, sensor, scen)'
    '% 50 Hz EKF odometry abstraction with optional slip drift & fault injection.'
    'persistent last_bus slip_bias_y initialized prev_in_sw'
    'if isempty(initialized)'
    '    initialized = true;'
    '    slip_bias_y = 0.0;'
    '    prev_in_sw = 0.0;'
    '    last_bus = struct(''x'', x, ''y'', y, ''yaw'', yaw, ''vx'', v_act, ''wz'', w_act, ...'
    '        ''vx_cov'', sensor.odom_nom_vx_cov, ''wz_cov'', sensor.odom_nom_wz_cov, ...'
    '        ''stamp_s'', t_now, ''raw_odom_ok'', true, ''raw_imu_ok'', true);'
    'end'
    'dt = 0.02;'
    '% Accumulate small lateral EKF slip bias during active lane switch if configured'
    'if in_switch > 0.5 && abs(scen.odom_switch_slip_rate_mps) > 0.0'
    '    slip_dir = 1.0; if scen.odom_switch_slip_rate_mps < 0, slip_dir = -1.0; end'
    '    slip_bias_y = slip_bias_y + scen.odom_switch_slip_rate_mps * dt;'
    '    max_s = abs(scen.odom_switch_slip_max_m);'
    '    if max_s > 0 && abs(slip_bias_y) > max_s'
    '        slip_bias_y = slip_dir * max_s;'
    '    end'
    'elseif prev_in_sw > 0.5 && in_switch <= 0.5'
    '    % Reset slip accumulator after switch settles so second switch starts clean'
    '    slip_bias_y = 0.0;'
    'end'
    'prev_in_sw = in_switch;'
    ''
    '% Fault 4: Odom stream freeze (staleness timeout test)'
    'if scen.fault_odom_freeze_en > 0.5 && t_now >= scen.fault_t_start_s && t_now <= scen.fault_t_end_s'
    '    odom_bus = last_bus;'
    '    return;'
    'end'
    ''
    'ns = double(scen.enable_noise > 0.5);'
    'xm = x + ns * sensor.odom_pos_noise_std * z_noise(1);'
    'ym = y + slip_bias_y + ns * sensor.odom_pos_noise_std * z_noise(2);'
    'yawm = atan2(sin(yaw + ns * sensor.odom_yaw_noise_std * z_noise(3)), ...'
    '             cos(yaw + ns * sensor.odom_yaw_noise_std * z_noise(3)));'
    'vm = v_act + ns * sensor.odom_vx_noise_std * z_noise(4);'
    'wm = w_act + ns * sensor.odom_wz_noise_std * z_noise(5);'
    'vxc = sensor.odom_nom_vx_cov;'
    'wzc = sensor.odom_nom_wz_cov;'
    'raw_odom_ok = true;'
    'raw_imu_ok = true;'
    ''
    '% Optional high EKF covariance fault'
    'if scen.fault_odom_cov_en > 0.5 && t_now >= scen.fault_t_start_s && t_now <= scen.fault_t_end_s'
    '    vxc = 0.50;'
    'end'
    '% Optional raw IMU dropout fault (independent liveness monitor)'
    'if scen.fault_imu_drop_en > 0.5 && t_now >= scen.fault_t_start_s && t_now <= scen.fault_t_end_s'
    '    raw_imu_ok = false;'
    'end'
    '% Optional NaN injection on odometry'
    'if scen.fault_odom_nan_en > 0.5 && t_now >= scen.fault_t_start_s && t_now <= scen.fault_t_end_s'
    '    ym = NaN;'
    'end'
    ''
    'odom_bus = struct(''x'', xm, ''y'', ym, ''yaw'', yawm, ''vx'', vm, ''wz'', wm, ...'
    '    ''vx_cov'', vxc, ''wz_cov'', wzc, ''stamp_s'', t_now, ...'
    '    ''raw_odom_ok'', raw_odom_ok, ''raw_imu_ok'', raw_imu_ok);'
    'last_bus = odom_bus;'
    'end'
}, newline);

set_mlfn_script(fn, code, ...
    {'sensor', 'Bus: SensorParamsBus', true; 'scen', 'Bus: ScenParamsBus', true}, ...
    {'odom_bus', 'Bus: Odometry2DBus'}, ...
    '1/50');

add_block('simulink/Sinks/Out1', [sub '/odom_bus'], ...
    'Position', [470 215 500 229], 'Port', '1', ...
    'OutDataTypeStr', 'Bus: Odometry2DBus');

for i = 1:numel(names)
    add_line(sub, [names{i} '/1'], ['Pack_Odometry2DBus/' num2str(i)], 'autorouting', 'smart');
end
add_line(sub, 'Noise_Odom/1', 'Pack_Odometry2DBus/8', 'autorouting', 'smart');
h = add_line(sub, 'Pack_Odometry2DBus/1', 'odom_bus/1', 'autorouting', 'smart');
set_param(h, 'Name', 'Odometry2DBus');
end
