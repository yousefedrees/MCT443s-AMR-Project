function m = evaluate_task2_metrics(out, robot, track, ctrl, scen)
%EVALUATE_TASK2_METRICS Compute Task 2 obstacle-avoidance & lane-switch metrics.
%   Includes exact 2D OBB obstacle clearance, swept 4-wheel outer-tape touches,
%   per-switch timing/overshoot/trigger position, LANE_FOLLOW lateral RMSE,
%   and completion time.

t       = out.log_x.Time(:);
x       = squeeze(out.log_x.Data(:));
y       = squeeze(out.log_y.Data(:));
yaw     = squeeze(out.log_yaw.Data(:));
v_act   = squeeze(out.log_v_act.Data(:));
w_cmd   = squeeze(out.log_w_cmd.Data(:));
fsm     = squeeze(out.log_fsm_state.Data(:));
lane    = squeeze(out.log_active_lane.Data(:));
y_ref   = squeeze(out.log_y_ref.Data(:));
y_sc    = squeeze(out.log_y_scurve_ref.Data(:));
obs_d   = squeeze(out.log_obs_dist.Data(:));
obs_det = squeeze(out.log_obs_det.Data(:)) > 0.5;
sw_cnt  = squeeze(out.log_switch_count.Data(:));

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

% Extract active obstacle rows
obs_rows = scen.obstacles;
valid_obs = (obs_rows(:, 3) > 0) & (obs_rows(:, 4) > 0);
obs_active = obs_rows(valid_obs, :);

% Exact 2D OBB clearance & swept-tire outer-tape check
geom = compute_obb_clearance(x, y, yaw, robot, obs_active, ...
    track.t2_y_right_inner_m, track.t2_y_left_inner_m);

% LANE_FOLLOW lateral RMSE (and S-curve tracking RMSE during SWITCH_TRANSITION)
lf_mask = act(fsm(act) == 1);
if numel(lf_mask) >= 3
    lf_ey = y_ref(lf_mask) - y(lf_mask);
    lf_rmse_mm = 1000.0 * sqrt(mean(lf_ey.^2));
    lf_max_mm  = 1000.0 * max(abs(lf_ey));
else
    lf_rmse_mm = NaN;
    lf_max_mm  = NaN;
end

sw_mask = act(fsm(act) == 3);
if numel(sw_mask) >= 3
    sw_rmse_mm = 1000.0 * sqrt(mean((y_sc(sw_mask) - y(sw_mask)).^2));
else
    sw_rmse_mm = NaN;
end

% Post-switch (LANE_FOLLOW & LANE_SETTLE after first switch) RMSE
ps_mask = act((fsm(act) == 1 | fsm(act) == 4) & sw_cnt(act) >= 1);
if numel(ps_mask) >= 3
    ps_rmse_mm = 1000.0 * sqrt(mean((y_ref(ps_mask) - y(ps_mask)).^2));
else
    ps_rmse_mm = NaN;
end

% Per-switch analysis (detect rising edges of switch_count)
n_sw = round(max(sw_cnt));
sw_info = struct('x_trig_m', num2cell(nan(1, 2)), ...
                 't_trig_s', num2cell(nan(1, 2)), ...
                 'tof_trig_m', num2cell(nan(1, 2)), ...
                 'dur_s', num2cell(nan(1, 2)), ...
                 'settle_dur_s', num2cell(nan(1, 2)), ...
                 'dist_m', num2cell(nan(1, 2)), ...
                 'overshoot_mm', num2cell(nan(1, 2)), ...
                 'dir', num2cell(nan(1, 2)));

for k = 1:min(n_sw, 2)
    i0 = find(sw_cnt >= k, 1, 'first');
    if isempty(i0), continue; end
    tgt_lane = lane(i0);
    if tgt_lane < 0
        y_tgt = track.y_left_lane_m;  dir_k = +1; % R -> L (+Y)
    else
        y_tgt = track.y_right_lane_m; dir_k = -1; % L -> R (-Y)
    end
    sw_info(k).x_trig_m = x(i0);
    sw_info(k).t_trig_s = t(i0);
    sw_info(k).tof_trig_m = obs_d(i0);
    sw_info(k).dir = dir_k;

    % End of switch transition (entry into LANE_SETTLE = 4)
    i_set = find((1:numel(t))' >= i0 & fsm == 4, 1, 'first');
    if ~isempty(i_set)
        sw_info(k).dur_s = t(i_set) - t(i0);
        sw_info(k).dist_m = x(i_set) - x(i0);
        % End of settle (return to LANE_FOLLOW = 1 or FINISHED = 6)
        i_lf = find((1:numel(t))' > i_set & (fsm == 1 | fsm == 6 | fsm == 5 | fsm == 2), 1, 'first');
        if ~isempty(i_lf)
            sw_info(k).settle_dur_s = t(i_lf) - t(i_set);
            seg = i0:min(numel(t), i_lf + 10);
        else
            seg = i0:numel(t);
        end
        sw_info(k).overshoot_mm = 1000.0 * max(0.0, max(dir_k * (y(seg) - y_tgt)));
    end
end

m = struct();
m.finished              = finished;
m.final_state           = fsm_state_name(fsm(end));
m.final_state_code      = fsm(end);
m.t_finish_s            = t_finish;
m.final_x_m             = x(end);
m.final_y_m             = y(end);
m.final_yaw_deg         = rad2deg(atan2(sin(yaw(end)), cos(yaw(end))));
m.final_lane            = lane(end);
m.switch_count          = n_sw;
m.collision             = geom.collision;
m.obs_min_clearance_cm  = 100.0 * geom.obs_min_clearance_m;
if numel(geom.obs_min_clearance_each_m) >= 2
    m.obs1_clearance_cm = 100.0 * geom.obs_min_clearance_each_m(1);
    m.obs2_clearance_cm = 100.0 * geom.obs_min_clearance_each_m(2);
elseif numel(geom.obs_min_clearance_each_m) == 1
    m.obs1_clearance_cm = 100.0 * geom.obs_min_clearance_each_m(1);
    m.obs2_clearance_cm = NaN;
else
    m.obs1_clearance_cm = NaN;
    m.obs2_clearance_cm = NaN;
end
m.wheel_y_min_m         = geom.wheel_y_min_m;
m.wheel_y_max_m         = geom.wheel_y_max_m;
m.tape_touch_events     = geom.tape_touch_events;
m.min_tape_margin_mm    = 1000.0 * geom.min_tape_margin_m;
m.lf_lat_rmse_mm        = lf_rmse_mm;
m.lf_lat_max_mm         = lf_max_mm;
m.sw_track_rmse_mm      = sw_rmse_mm;
m.post_sw_rmse_mm       = ps_rmse_mm;
m.w_cmd_max_radps       = max(abs(w_cmd(act)));
m.w_cmd_rms_radps       = sqrt(mean(w_cmd(act).^2));
m.v_act_max_mps         = max(v_act(act));
m.sw1_x_trig_m          = sw_info(1).x_trig_m;
m.sw1_dur_s             = sw_info(1).dur_s;
m.sw1_overshoot_mm      = sw_info(1).overshoot_mm;
m.sw2_x_trig_m          = sw_info(2).x_trig_m;
m.sw2_dur_s             = sw_info(2).dur_s;
m.sw2_overshoot_mm      = sw_info(2).overshoot_mm;
m.sw_info               = sw_info;
m.geom                  = geom;
m.ever_safe_stop        = any(fsm == 7);
m.ever_estop            = any(fsm == 8);
m.tof_min_m             = min(obs_d);
m.n_obs_det_samples     = sum(obs_det);
m.target_dist_m         = ctrl.target_distance_m;
end
