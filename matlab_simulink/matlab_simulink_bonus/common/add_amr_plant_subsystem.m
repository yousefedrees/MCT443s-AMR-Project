function add_amr_plant_subsystem(parent_path, sub_name, pos)
%ADD_AMR_PLANT_SUBSYSTEM Build reusable 4WD skid-steer kinematic + lag plant.
%   Creates a visually readable Simulink subsystem using standard Simulink
%   blocks (Rate Limiter, first-order lag via Integrator, planar kinematics
%   Integrators) plus a compact 4WD skid-steer IK/FK MATLAB Function block.
%
%   Minimal Role-5 scope: Role 4 owns full dynamic derivation & EKF.
%
%   Inports:  1: v_cmd [m/s], 2: w_cmd [rad/s]
%   Outports: 1: x [m], 2: y [m], 3: yaw [rad], 4: v_act [m/s],
%             5: w_act [rad/s], 6: vL_act [m/s], 7: vR_act [m/s]

sub = [parent_path '/' sub_name];
add_block('simulink/Ports & Subsystems/Subsystem', sub, ...
    'Position', pos, ...
    'BackgroundColor', '[1.0 0.93 0.84]');
Simulink.SubSystem.deleteContents(sub);

% Annotation
ann = Simulink.Annotation([sub '/Title']);
ann.Text = sprintf(['4WD Skid-Steer Kinematic + Actuator-Lag Plant (Minimal Role-5 Scope)\n' ...
    'ROS REP-103: +X fwd, +Y left, +Z up | b_eff = plant.b_true_m | Optional FOPDT delay L_v, L_w + 1st-order tau_v, tau_w']);
ann.Position = [60, 20];
ann.FontSize = 10;
ann.HorizontalAlignment = 'left';

% Inports
add_block('simulink/Sources/In1', [sub '/v_cmd'], 'Position', [40 130 70 144], 'Port', '1');
add_block('simulink/Sources/In1', [sub '/w_cmd'], 'Position', [40 200 70 214], 'Port', '2');

% 4WD Skid-Steer IK + Steering-Priority Clamp + Scrub Scaling
ik_blk = [sub '/SkidSteer_IK_Clamp'];
add_block('simulink/User-Defined Functions/MATLAB Function', ik_blk, ...
    'Position', [130 105 290 235], ...
    'BackgroundColor', '[1.0 0.97 0.88]');
ik_code = strjoin({
    'function [v_ref, w_ref] = SkidSteer_IK_Clamp(v_cmd, w_cmd, plant)'
    '% 4WD skid-steer inverse kinematics with ESP32 steering-priority clamping'
    '% and effective track-width scrub ratio (b_cmd / b_true).'
    'if ~isfinite(v_cmd), v_cmd = 0.0; end'
    'if ~isfinite(w_cmd), w_cmd = 0.0; end'
    'w_c = max(-plant.w_max_radps, min(plant.w_max_radps, w_cmd));'
    'dv_turn = max(-plant.dv_turn_max_mps, min(plant.dv_turn_max_mps, 0.5 * w_c * plant.b_cmd_m));'
    'if plant.use_steer_priority > 0.5'
    '    v_headroom = max(0.0, plant.v_wheel_max_mps - abs(dv_turn));'
    '    v_lim = min(plant.v_lin_max_mps, v_headroom);'
    'else'
    '    v_lim = plant.v_lin_max_mps;'
    'end'
    'v_c = max(-v_lim, min(v_lim, v_cmd));'
    'vL = max(-plant.v_wheel_max_mps, min(plant.v_wheel_max_mps, v_c - dv_turn));'
    'vR = max(-plant.v_wheel_max_mps, min(plant.v_wheel_max_mps, v_c + dv_turn));'
    'v_ref = 0.5 * (vL + vR);'
    'w_ref = (vR - vL) / max(plant.b_true_m, 0.05);'
    'end'
}, newline);
set_mlfn_script(ik_blk, ik_code, {'plant', 'Bus: PlantParamsBus', true});

% Linear channel: Rate Limiter + optional Transport Delay L_v (bypassed if 0 -> zero warning) + 1st-order lag tau_v
add_block('simulink/Discontinuities/Rate Limiter', [sub '/Plant_Accel_Limit_v'], ...
    'Position', [320 120 350 150], ...
    'RisingSlewLimit', 'plant.a_lin_max_mps2', ...
    'FallingSlewLimit', 'plant.a_lin_min_mps2');
add_block('simulink/Continuous/Transport Delay', [sub '/Delay_v'], ...
    'Position', [370 98 398 122], ...
    'DelayTime', 'max(plant.delay_v_s, 0.01)', 'InitialOutput', '0');
add_block('simulink/Sources/Constant', [sub '/En_Delay_v'], ...
    'Position', [365 127 403 143], 'Value', 'plant.delay_v_s', 'OutDataTypeStr', 'double');
add_block('simulink/Signal Routing/Switch', [sub '/Sw_Delay_v'], ...
    'Position', [420 112 440 158], 'Criteria', 'u2 > Threshold', 'Threshold', '0.005');
add_block('simulink/Math Operations/Sum', [sub '/Sum_v'], ...
    'Position', [460 125 480 145], 'IconShape', 'round', 'Inputs', '|+-');
add_block('simulink/Math Operations/Gain', [sub '/Inv_Tau_v'], ...
    'Position', [500 117 565 153], 'Gain', '1/max(plant.tau_v_s, 0.005)');
add_block('simulink/Continuous/Integrator', [sub '/Int_v'], ...
    'Position', [590 120 620 150], 'InitialCondition', '0', ...
    'LimitOutput', 'on', 'UpperSaturationLimit', 'plant.v_lin_max_mps', ...
    'LowerSaturationLimit', '-plant.v_lin_max_mps');

% Angular channel: Rate Limiter + optional Transport Delay L_w (bypassed if 0 -> zero warning) + 1st-order lag tau_w
add_block('simulink/Discontinuities/Rate Limiter', [sub '/Plant_Accel_Limit_w'], ...
    'Position', [320 190 350 220], ...
    'RisingSlewLimit', 'plant.a_ang_max_radps2', ...
    'FallingSlewLimit', '-plant.a_ang_max_radps2');
add_block('simulink/Continuous/Transport Delay', [sub '/Delay_w'], ...
    'Position', [370 168 398 192], ...
    'DelayTime', 'max(plant.delay_w_s, 0.01)', 'InitialOutput', '0');
add_block('simulink/Sources/Constant', [sub '/En_Delay_w'], ...
    'Position', [365 197 403 213], 'Value', 'plant.delay_w_s', 'OutDataTypeStr', 'double');
add_block('simulink/Signal Routing/Switch', [sub '/Sw_Delay_w'], ...
    'Position', [420 182 440 228], 'Criteria', 'u2 > Threshold', 'Threshold', '0.005');
add_block('simulink/Math Operations/Sum', [sub '/Sum_w'], ...
    'Position', [460 195 480 215], 'IconShape', 'round', 'Inputs', '|+-');
add_block('simulink/Math Operations/Gain', [sub '/Inv_Tau_w'], ...
    'Position', [500 187 565 223], 'Gain', '1/max(plant.tau_w_s, 0.005)');
add_block('simulink/Continuous/Integrator', [sub '/Int_w'], ...
    'Position', [590 190 620 220], 'InitialCondition', '0', ...
    'LimitOutput', 'on', 'UpperSaturationLimit', 'plant.w_max_radps', ...
    'LowerSaturationLimit', '-plant.w_max_radps');

% Planar 3-DOF Kinematics: x_dot = v*cos(yaw), y_dot = v*sin(yaw), yaw_dot = w
add_block('simulink/Continuous/Integrator', [sub '/Int_yaw'], ...
    'Position', [700 265 730 295], 'InitialCondition', 'scen.psi0');
add_block('simulink/Math Operations/Trigonometric Function', [sub '/Cos_yaw'], ...
    'Position', [780 140 810 170], 'Operator', 'cos');
add_block('simulink/Math Operations/Trigonometric Function', [sub '/Sin_yaw'], ...
    'Position', [780 215 810 245], 'Operator', 'sin');
add_block('simulink/Math Operations/Product', [sub '/Prod_xdot'], ...
    'Position', [855 127 885 158]);
add_block('simulink/Math Operations/Product', [sub '/Prod_ydot'], ...
    'Position', [855 202 885 233]);
add_block('simulink/Continuous/Integrator', [sub '/Int_x'], ...
    'Position', [930 128 960 158], 'InitialCondition', 'scen.x0');
add_block('simulink/Continuous/Integrator', [sub '/Int_y'], ...
    'Position', [930 203 960 233], 'InitialCondition', 'scen.y0');

% Wheel linear speeds FK readout: vL = v - 0.5*b_true*w, vR = v + 0.5*b_true*w
add_block('simulink/Math Operations/Gain', [sub '/Half_b_true'], ...
    'Position', [690 365 765 395], 'Gain', '0.5*plant.b_true_m');
add_block('simulink/Math Operations/Sum', [sub '/Sum_vL'], ...
    'Position', [830 345 855 375], 'Inputs', '+-');
add_block('simulink/Math Operations/Sum', [sub '/Sum_vR'], ...
    'Position', [830 400 855 430], 'Inputs', '++');

% Outports
add_block('simulink/Sinks/Out1', [sub '/x'],      'Position', [1030 136 1060 150], 'Port', '1');
add_block('simulink/Sinks/Out1', [sub '/y'],      'Position', [1030 211 1060 225], 'Port', '2');
add_block('simulink/Sinks/Out1', [sub '/yaw'],    'Position', [1030 273 1060 287], 'Port', '3');
add_block('simulink/Sinks/Out1', [sub '/v_act'],  'Position', [1030 88  1060 102], 'Port', '4');
add_block('simulink/Sinks/Out1', [sub '/w_act'],  'Position', [1030 315 1060 329], 'Port', '5');
add_block('simulink/Sinks/Out1', [sub '/vL_act'], 'Position', [1030 353 1060 367], 'Port', '6');
add_block('simulink/Sinks/Out1', [sub '/vR_act'], 'Position', [1030 408 1060 422], 'Port', '7');

% Wiring
add_line(sub, 'v_cmd/1', 'SkidSteer_IK_Clamp/1', 'autorouting', 'smart');
add_line(sub, 'w_cmd/1', 'SkidSteer_IK_Clamp/2', 'autorouting', 'smart');

h = add_line(sub, 'SkidSteer_IK_Clamp/1', 'Plant_Accel_Limit_v/1', 'autorouting', 'smart'); set_param(h, 'Name', 'v_ref');
add_line(sub, 'Plant_Accel_Limit_v/1', 'Delay_v/1', 'autorouting', 'smart');
add_line(sub, 'Delay_v/1', 'Sw_Delay_v/1', 'autorouting', 'smart');
add_line(sub, 'En_Delay_v/1', 'Sw_Delay_v/2', 'autorouting', 'smart');
add_line(sub, 'Plant_Accel_Limit_v/1', 'Sw_Delay_v/3', 'autorouting', 'smart');
add_line(sub, 'Sw_Delay_v/1', 'Sum_v/1', 'autorouting', 'smart');
add_line(sub, 'Sum_v/1', 'Inv_Tau_v/1', 'autorouting', 'smart');
add_line(sub, 'Inv_Tau_v/1', 'Int_v/1', 'autorouting', 'smart');
add_line(sub, 'Int_v/1', 'Sum_v/2', 'autorouting', 'smart');

h = add_line(sub, 'SkidSteer_IK_Clamp/2', 'Plant_Accel_Limit_w/1', 'autorouting', 'smart'); set_param(h, 'Name', 'w_ref');
add_line(sub, 'Plant_Accel_Limit_w/1', 'Delay_w/1', 'autorouting', 'smart');
add_line(sub, 'Delay_w/1', 'Sw_Delay_w/1', 'autorouting', 'smart');
add_line(sub, 'En_Delay_w/1', 'Sw_Delay_w/2', 'autorouting', 'smart');
add_line(sub, 'Plant_Accel_Limit_w/1', 'Sw_Delay_w/3', 'autorouting', 'smart');
add_line(sub, 'Sw_Delay_w/1', 'Sum_w/1', 'autorouting', 'smart');
add_line(sub, 'Sum_w/1', 'Inv_Tau_w/1', 'autorouting', 'smart');
add_line(sub, 'Inv_Tau_w/1', 'Int_w/1', 'autorouting', 'smart');
add_line(sub, 'Int_w/1', 'Sum_w/2', 'autorouting', 'smart');

hv = add_line(sub, 'Int_v/1', 'Prod_xdot/1', 'autorouting', 'smart'); set_param(hv, 'Name', 'v_act');
add_line(sub, 'Int_v/1', 'Prod_ydot/1', 'autorouting', 'smart');
add_line(sub, 'Int_v/1', 'v_act/1', 'autorouting', 'smart');
add_line(sub, 'Int_v/1', 'Sum_vL/1', 'autorouting', 'smart');
add_line(sub, 'Int_v/1', 'Sum_vR/1', 'autorouting', 'smart');

hw = add_line(sub, 'Int_w/1', 'Int_yaw/1', 'autorouting', 'smart'); set_param(hw, 'Name', 'w_act');
add_line(sub, 'Int_w/1', 'w_act/1', 'autorouting', 'smart');
add_line(sub, 'Int_w/1', 'Half_b_true/1', 'autorouting', 'smart');

hy = add_line(sub, 'Int_yaw/1', 'Cos_yaw/1', 'autorouting', 'smart'); set_param(hy, 'Name', 'yaw');
add_line(sub, 'Int_yaw/1', 'Sin_yaw/1', 'autorouting', 'smart');
add_line(sub, 'Int_yaw/1', 'yaw/1', 'autorouting', 'smart');

add_line(sub, 'Cos_yaw/1', 'Prod_xdot/2', 'autorouting', 'smart');
add_line(sub, 'Sin_yaw/1', 'Prod_ydot/2', 'autorouting', 'smart');
add_line(sub, 'Prod_xdot/1', 'Int_x/1', 'autorouting', 'smart');
add_line(sub, 'Prod_ydot/1', 'Int_y/1', 'autorouting', 'smart');
add_line(sub, 'Int_x/1', 'x/1', 'autorouting', 'smart');
add_line(sub, 'Int_y/1', 'y/1', 'autorouting', 'smart');

add_line(sub, 'Half_b_true/1', 'Sum_vL/2', 'autorouting', 'smart');
add_line(sub, 'Half_b_true/1', 'Sum_vR/2', 'autorouting', 'smart');
add_line(sub, 'Sum_vL/1', 'vL_act/1', 'autorouting', 'smart');
add_line(sub, 'Sum_vR/1', 'vR_act/1', 'autorouting', 'smart');
end
