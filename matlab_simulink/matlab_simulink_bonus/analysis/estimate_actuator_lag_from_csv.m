function lag_info = estimate_actuator_lag_from_csv(save_fig)
%ESTIMATE_ACTUATOR_LAG_FROM_CSV Fit first-order linear/yaw lag from repo CSV logs.
%   Reads the repository's existing physical hardware bench step tests
%   (bench_step_015/035/050.csv, wheels lifted) and Task 1/2 track logs via
%   relative paths (read-only) to ground the minimal actuator-lag constants
%   (tau_v, tau_w) used in the Role 5 Simulink plant.
%
%   Usage:
%       lag_info = estimate_actuator_lag_from_csv()
%       lag_info = estimate_actuator_lag_from_csv(true)

if nargin < 1
    save_fig = false;
end

this_dir = fileparts(mfilename('fullpath'));
bonus_dir = fileparts(this_dir);
repo_root = fileparts(bonus_dir);
csv_dir = fullfile(repo_root, 'docs', 'hardware_validation', 'csv');

lag_info = struct();
lag_info.csv_dir = csv_dir;
lag_info.available = isfolder(csv_dir);
lag_info.steps = struct([]);
lag_info.tau_v_bench_s = NaN;
lag_info.delay_v_bench_s = NaN;
lag_info.tau_v_track_s = NaN;
lag_info.tau_w_track_s = NaN;
lag_info.v_ceiling_track_mps = NaN;

if ~lag_info.available
    warning('Hardware validation CSV folder not found at: %s', csv_dir);
    return;
end

% --- 1. Lifted-wheel bench step tests (linear velocity) ---
step_files = {
    'bench_step_015.csv', 0.15;
    'bench_step_035.csv', 0.35;
    'bench_step_050.csv', 0.50;
};

tau_list = [];
delay_list = [];
for i = 1:size(step_files, 1)
    fp = fullfile(csv_dir, step_files{i, 1});
    if ~isfile(fp), continue; end
    T = readtable(fp);
    t = T.t_rel_s(:);
    u = T.cmd_v(:);
    y = 0.5 * (T.vL(:) + T.vR(:));

    % Find start of positive step command
    idx_on = find(u >= 0.5 * step_files{i, 2}, 1, 'first');
    idx_off = find(u(idx_on:end) < 0.2 * step_files{i, 2}, 1, 'first');
    if isempty(idx_on), continue; end
    if isempty(idx_off)
        idx_end = numel(t);
    else
        idx_end = idx_on + idx_off - 2;
    end
    t_seg = t(idx_on:idx_end) - t(idx_on);
    u_seg = u(idx_on:idx_end);
    y_seg = y(idx_on:idx_end);
    if numel(t_seg) < 10, continue; end

    % Steady-state value (last 25% of step)
    n_ss = max(5, round(0.25 * numel(y_seg)));
    y_ss = median(y_seg(end-n_ss+1:end));
    u_ss = median(u_seg(end-n_ss+1:end));

    % Grid fit FOPDT: y(t) = K * u_ss * (1 - exp(-max(0, t - L) / tau))
    best_sse = inf; best_tau = 0.15; best_L = 0.0; best_K = 1.0;
    K_est = y_ss / max(1e-6, u_ss);
    for L_try = 0.0:0.02:0.20
        for tau_try = 0.02:0.01:0.60
            yh = y_ss * (1 - exp(-max(0, t_seg - L_try) / tau_try));
            sse = sum((y_seg - yh).^2);
            if sse < best_sse
                best_sse = sse;
                best_tau = tau_try;
                best_L = L_try;
                best_K = K_est;
            end
        end
    end
    rmse = sqrt(best_sse / numel(y_seg));
    tau_list(end+1) = best_tau; %#ok<AGROW>
    delay_list(end+1) = best_L; %#ok<AGROW>

    s = struct('file', step_files{i, 1}, 'u_cmd', u_ss, 'y_ss', y_ss, ...
        'K', best_K, 'delay_s', best_L, 'tau_s', best_tau, ...
        'rmse_mps', rmse, 't_seg', t_seg, 'u_seg', u_seg, 'y_seg', y_seg);
    lag_info.steps = [lag_info.steps; s]; %#ok<AGROW>
end

if ~isempty(tau_list)
    lag_info.tau_v_bench_s = median(tau_list);
    lag_info.delay_v_bench_s = median(delay_list);
end

% --- 2. Check loaded floor velocity ceiling from Trial 7 (0.95 m/s probe) ---
fp7 = fullfile(csv_dir, 'trial7_full_8m_095mps_fast.csv');
if isfile(fp7)
    T7 = readtable(fp7);
    active = T7.cmd_v > 0.70;
    if any(active)
        lag_info.v_ceiling_track_mps = prctile(T7.ekf_vx(active), 95);
    end
end

% --- 3. Fit loaded linear & yaw FOPDT (tau_v, tau_w) from Task 2 Run #19 & #17 ---
% Uses cmd_v -> ekf_vx and cmd_w -> ekf_wz (includes ESP32 gyro-lead inner loop)
t2_files = {'t2_fresh_run19_left_repeat_fixed_8m.csv', 't2_fresh_run17_right_lane_8m.csv'};
tau_v_t2 = []; tau_w_t2 = [];
for i = 1:numel(t2_files)
    fp = fullfile(csv_dir, t2_files{i});
    if ~isfile(fp), continue; end
    Tt = readtable(fp);
    t = Tt.t_rel_s(:);
    mask = isfinite(t) & isfinite(Tt.cmd_v) & isfinite(Tt.ekf_vx) & ...
           isfinite(Tt.cmd_w) & isfinite(Tt.ekf_wz);
    t = t(mask);
    dt = diff(t);
    keep = [true; dt > 1e-4 & dt < 0.2];
    t = t(keep);
    cv = Tt.cmd_v(mask); cv = cv(keep);
    ev = Tt.ekf_vx(mask); ev = ev(keep);
    cw = Tt.cmd_w(mask); cw = cw(keep);
    ew = Tt.ekf_wz(mask); ew = ew(keep);
    if numel(t) < 50, continue; end

    % Uniform 50 Hz resampling for clean discrete 1st-order fit
    tu = (t(1):0.02:t(end))';
    cvu = interp1(t, cv, tu, 'previous', 'extrap');
    evu = interp1(t, ev, tu, 'linear', 'extrap');
    cwu = interp1(t, cw, tu, 'previous', 'extrap');
    ewu = interp1(t, ew, tu, 'linear', 'extrap');

    % Exclude post-finish braking / zero-command idle for cleaner dynamics
    act = (cvu > 0.05) | (evu > 0.05);
    if sum(act) < 30, continue; end

    % Fit tau_v (first-order without delay)
    best_sse = inf; bt = 0.20;
    for tau_try = 0.04:0.02:0.80
        a = exp(-0.02 / tau_try);
        yh = zeros(size(evu));
        for k = 2:numel(tu)
            yh(k) = a * yh(k-1) + (1 - a) * cvu(k-1);
        end
        sse = sum((evu(act) - yh(act)).^2);
        if sse < best_sse, best_sse = sse; bt = tau_try; end
    end
    tau_v_t2(end+1) = bt; %#ok<AGROW>

    % Fit tau_w (only during significant turning |cmd_w| > 0.15 or |ekf_wz| > 0.15)
    act_w = abs(cwu) > 0.15 | abs(ewu) > 0.15;
    if sum(act_w) >= 20
        best_sse = inf; bt = 0.20;
        for tau_try = 0.04:0.02:0.80
            a = exp(-0.02 / tau_try);
            yh = zeros(size(ewu));
            for k = 2:numel(tu)
                yh(k) = a * yh(k-1) + (1 - a) * cwu(k-1);
            end
            sse = sum((ewu(act_w) - yh(act_w)).^2);
            if sse < best_sse, best_sse = sse; bt = tau_try; end
        end
        tau_w_t2(end+1) = bt; %#ok<AGROW>
    end
end
if ~isempty(tau_v_t2), lag_info.tau_v_track_s = mean(tau_v_t2); end
if ~isempty(tau_w_t2), lag_info.tau_w_track_s = mean(tau_w_t2); end

% --- Print summary ---
fprintf('=== Empirical Actuator Lag Estimation (Read-Only Hardware CSVs) ===\n');
for i = 1:numel(lag_info.steps)
    s = lag_info.steps(i);
    fprintf('  %-20s | u=%.2f -> y_ss=%.3f (K=%.2f) | L=%.2fs, tau=%.2fs | RMSE=%.4f m/s\n', ...
        s.file, s.u_cmd, s.y_ss, s.K, s.delay_s, s.tau_s, s.rmse_mps);
end
fprintf('  Bench median linear: delay=%.3f s, tau_v=%.3f s (effective lag L+tau=%.3f s)\n', ...
    lag_info.delay_v_bench_s, lag_info.tau_v_bench_s, lag_info.delay_v_bench_s + lag_info.tau_v_bench_s);
fprintf('  Track 1st-order fit (T2 Run 17/19, w/ ESP32 gyro-lead): tau_v=%.3f s, tau_w=%.3f s\n', ...
    lag_info.tau_v_track_s, lag_info.tau_w_track_s);
fprintf('  Trial 7 loaded floor ceiling (95th pct ekf_vx @ cmd_v=0.95): %.3f m/s\n', ...
    lag_info.v_ceiling_track_mps);

if save_fig && ~isempty(lag_info.steps)
    fig = figure('Visible', 'off', 'Position', [100 100 1000 380], 'Color', 'w');
    n = numel(lag_info.steps);
    for i = 1:n
        s = lag_info.steps(i);
        subplot(1, n, i);
        plot(s.t_seg, s.u_seg, 'k--', 'LineWidth', 1.2); hold on;
        plot(s.t_seg, s.y_seg, 'b-', 'LineWidth', 1.4);
        yh = s.y_ss * (1 - exp(-max(0, s.t_seg - s.delay_s) / s.tau_s));
        plot(s.t_seg, yh, 'r-', 'LineWidth', 1.5);
        grid on;
        xlabel('Time [s]'); ylabel('Linear speed [m/s]');
        title(sprintf('%s\nL=%.2fs, \\tau=%.2fs, RMSE=%.3f', ...
            strrep(s.file, '_', '\_'), s.delay_s, s.tau_s, s.rmse_mps), 'FontSize', 9);
        if i == 1
            legend('cmd\_v', 'Measured', 'FOPDT fit', 'Location', 'southeast');
        end
    end
    sgtitle('Lifted-Wheel Bench Step Response Identification (4x GA25-370 + Hiwonder 0x33)');
    fig_dir = fullfile(bonus_dir, 'figures');
    if ~isfolder(fig_dir), mkdir(fig_dir); end
    exportgraphics(fig, fullfile(fig_dir, 'fig0_actuator_step_identification.png'), 'Resolution', 200);
    close(fig);
end
end
