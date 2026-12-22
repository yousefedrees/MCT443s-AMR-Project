function m = evaluate_task1_metrics(out, robot, track, ctrl)
%EVALUATE_TASK1_METRICS Compute Task 1 lane-following performance metrics.
%   Metrics:
%     - Completion status & time (at x >= 10.0 m or FINISHED state)
%     - Final pose (x, y, yaw)
%     - True lateral tracking RMSE & max |y - y_ref| (during active motion)
%     - Steady-state lateral RMSE (for x in [3.0, 10.0] m)
%     - True heading RMSE & max |yaw| [deg]
%     - Overshoot [mm] & [%] (for nonzero initial lateral offset |y0| >= 5 mm)
%     - Settling time [s] (stays within +/- 2 mm or 5% of |y0|, whichever larger)
%     - Control effort: max |v_cmd|, max |w_cmd|, RMS w_cmd
%     - Swept 4-wheel outer-sidewall tape-touch count & min inner-tape margin [mm]

t     = out.log_x.Time(:);
x     = squeeze(out.log_x.Data(:));
y     = squeeze(out.log_y.Data(:));
yaw   = squeeze(out.log_yaw.Data(:));
v_act = squeeze(out.log_v_act.Data(:));
w_act = squeeze(out.log_w_act.Data(:));
v_cmd = squeeze(out.log_v_cmd.Data(:));
w_cmd = squeeze(out.log_w_cmd.Data(:));
fsm   = squeeze(out.log_fsm_state.Data(:));
y_ref = squeeze(out.log_y_ref.Data(:));
s_tr  = squeeze(out.log_s_traveled.Data(:));

% Active driving mask (exclude post-finish zero-speed tail)
idx_fin = find(fsm == 6, 1, 'first');
if isempty(idx_fin)
    act = (1:numel(t))';
    finished = false;
    t_finish = NaN;
else
    act = (1:idx_fin)';
    finished = true;
    t_finish = t(idx_fin);
end

% Time crossing x = track.length_m (10.0 m)
idx_10 = find(x >= track.length_m, 1, 'first');
t_cross_10m = NaN;
if ~isempty(idx_10), t_cross_10m = t(idx_10); end

ey_true = y_ref(act) - y(act);  % True perpendicular lateral error (+ = lane left of robot)
yaw_act = atan2(sin(yaw(act)), cos(yaw(act)));

lat_rmse_m = sqrt(mean(ey_true.^2));
lat_max_m  = max(abs(ey_true));
yaw_rmse_deg = rad2deg(sqrt(mean(yaw_act.^2)));
yaw_max_deg  = rad2deg(max(abs(yaw_act)));

% Steady-state RMSE (x >= 3.0 m until finish)
ss_mask = act(x(act) >= 3.0 & x(act) <= track.length_m);
if numel(ss_mask) >= 5
    lat_rmse_ss_m = sqrt(mean((y_ref(ss_mask) - y(ss_mask)).^2));
else
    lat_rmse_ss_m = NaN;
end

% Overshoot & settling time (relative to initial lateral offset ey0)
ey0 = ey_true(1);
overshoot_m = NaN;
overshoot_pct = NaN;
settling_time_s = NaN;
if abs(ey0) >= 0.005
    sgn0 = sign(ey0);
    % Opposite-sign peak is overshoot across lane center
    opp = -sgn0 * ey_true;
    os = max(0.0, max(opp));
    overshoot_m = os;
    overshoot_pct = 100.0 * os / abs(ey0);
    band = max(0.002, 0.05 * abs(ey0));
    out_of_band = find(abs(ey_true) > band, 1, 'last');
    if isempty(out_of_band)
        settling_time_s = 0.0;
    elseif out_of_band < numel(ey_true)
        settling_time_s = t(act(out_of_band + 1));
    end
end

% Exact 4-wheel swept-tire check vs. outer tape inner edges
geom = compute_obb_clearance(x(act), y(act), yaw(act), robot, zeros(0, 4), ...
    track.t1_y_right_inner_m, track.t1_y_left_inner_m);

% Check final obstacle gap if stopped by E-stop
final_state_code = fsm(end);
final_state = fsm_state_name(final_state_code);
if isprop(out, 'log_obs_dist')
    obs_dist = squeeze(out.log_obs_dist.Data(:));
    obs_dist_end = obs_dist(end);
else
    obs_dist_end = NaN;
end

m = struct();
m.finished              = finished;
m.final_state           = final_state;
m.final_state_code      = final_state_code;
m.t_finish_s            = t_finish;
m.t_cross_10m_s         = t_cross_10m;
m.final_x_m             = x(end);
m.final_y_m             = y(end);
m.final_yaw_deg         = rad2deg(atan2(sin(yaw(end)), cos(yaw(end))));
m.final_s_traveled_m    = s_tr(end);
m.lat_rmse_mm           = 1000.0 * lat_rmse_m;
m.lat_rmse_ss_mm        = 1000.0 * lat_rmse_ss_m;
m.lat_max_mm            = 1000.0 * lat_max_m;
m.yaw_rmse_deg          = yaw_rmse_deg;
m.yaw_max_deg           = yaw_max_deg;
m.overshoot_mm          = 1000.0 * overshoot_m;
m.overshoot_pct         = overshoot_pct;
m.settling_time_s       = settling_time_s;
m.w_cmd_rms_radps       = sqrt(mean(w_cmd(act).^2));
m.w_cmd_max_radps       = max(abs(w_cmd(act)));
m.v_act_max_mps         = max(v_act(act));
m.v_cmd_max_mps         = max(v_cmd(act));
m.wheel_y_min_m         = geom.wheel_y_min_m;
m.wheel_y_max_m         = geom.wheel_y_max_m;
m.tape_touch_events     = geom.tape_touch_events;
m.min_tape_margin_mm    = 1000.0 * geom.min_tape_margin_m;
m.obs_dist_end_m        = obs_dist_end;
m.ever_safe_stop        = any(fsm == 7);
m.ever_estop            = any(fsm == 8);
m.ctrl_type             = ctrl.ctrl_type;
end
