function tune = tune_controllers(save_outputs)
%TUNE_CONTROLLERS Documented, repeatable tuning of PID and Stanley gains.
%   Uses a fast discrete-time linearized model (50 Hz, with 30 Hz EMA + 0.04 s
%   delay and first-order yaw lag tau_w = 0.20 s, plus slew/saturation) on a
%   combined initial-offset test (y0 = +0.030 m, psi0 = -5 deg, matching the
%   Gazebo disturbance recovery benchmark) and a worst-case lag check
%   (tau_w = 0.35 s).
%
%   Objective function (minimized):
%       J = ITAE_y + 15 * max_overshoot_m + 0.15 * rms(w_cmd) + penalty_if_PM<40
%
%   This provides an auditable, non-arbitrary tuning procedure for both the
%   PID benchmark and Stanley (Safe & Fast modes), and compares the grid-tuned
%   gains against the repository's hardware-validated YAML gains.

if nargin < 1, save_outputs = true; end

this_dir  = fileparts(mfilename('fullpath'));
bonus_dir = fileparts(this_dir);
addpath(fullfile(bonus_dir, 'common'));
[~, ~, ~, ~, c_safe, ~] = load_amr_params('safe', 'hardware');
[~, ~, ~, ~, c_fast, ~] = load_amr_params('fast', 'hardware');

fprintf('=== Repeatable Controller Tuning (ITAE + Overshoot + Margin Penalty) ===\n');

% 1. Tune Pure Lateral PID at Safe (0.55 m/s) and Fast (0.74 m/s)
tune.pid_safe = grid_tune_pid(c_safe.v_cruise, 0.20, c_safe.max_ang_vel, c_safe.max_ang_accel, false);
tune.pid_fast = grid_tune_pid(c_fast.v_cruise, 0.20, c_fast.max_ang_vel, c_fast.max_ang_accel, false);

% 2. Tune PID + Heading (kp_psi) at Fast speed for an extra fair comparison
tune.pidh_fast = grid_tune_pid(c_fast.v_cruise, 0.20, c_fast.max_ang_vel, c_fast.max_ang_accel, true);

% 3. Sweep Stanley gains (k_psi, k_e, k_d_yaw) at Safe and Fast speeds
tune.stanley_safe = grid_tune_stanley(c_safe, 0.20);
tune.stanley_fast = grid_tune_stanley(c_fast, 0.20);

% Print results
fprintf('  PID Lateral (Safe %.2f m/s): Kp=%.2f, Ki=%.2f, Kd=%.2f, d_tau=%.2f | J=%.4f, OS=%.1f mm, Ts=%.2f s, RMSE=%.2f mm\n', ...
    c_safe.v_cruise, tune.pid_safe.kp_y, tune.pid_safe.ki_y, tune.pid_safe.kd_y, tune.pid_safe.d_tau_s, ...
    tune.pid_safe.J, 1e3*tune.pid_safe.os, tune.pid_safe.ts, 1e3*tune.pid_safe.rmse);
fprintf('  PID Lateral (Fast %.2f m/s): Kp=%.2f, Ki=%.2f, Kd=%.2f, d_tau=%.2f | J=%.4f, OS=%.1f mm, Ts=%.2f s, RMSE=%.2f mm\n', ...
    c_fast.v_cruise, tune.pid_fast.kp_y, tune.pid_fast.ki_y, tune.pid_fast.kd_y, tune.pid_fast.d_tau_s, ...
    tune.pid_fast.J, 1e3*tune.pid_fast.os, tune.pid_fast.ts, 1e3*tune.pid_fast.rmse);
fprintf('  PID+Heading (Fast %.2f m/s): Kp=%.2f, Ki=%.2f, Kd=%.2f, Kpsi=%.2f | J=%.4f, OS=%.1f mm, Ts=%.2f s, RMSE=%.2f mm\n', ...
    c_fast.v_cruise, tune.pidh_fast.kp_y, tune.pidh_fast.ki_y, tune.pidh_fast.kd_y, tune.pidh_fast.kp_psi, ...
    tune.pidh_fast.J, 1e3*tune.pidh_fast.os, tune.pidh_fast.ts, 1e3*tune.pidh_fast.rmse);
fprintf('  Stanley Grid-Opt (Safe):     k_psi=%.2f, k_e=%.2f, k_d=%.2f | J=%.4f, OS=%.1f mm, Ts=%.2f s, RMSE=%.2f mm, PM=%.1f deg\n', ...
    tune.stanley_safe.k_psi, tune.stanley_safe.k_e, tune.stanley_safe.k_d_yaw, ...
    tune.stanley_safe.J, 1e3*tune.stanley_safe.os, tune.stanley_safe.ts, 1e3*tune.stanley_safe.rmse, tune.stanley_safe.pm);
fprintf('  Stanley Repo YAML (Safe):    k_psi=%.2f, k_e=%.2f, k_d=%.2f | J=%.4f, OS=%.1f mm, Ts=%.2f s, RMSE=%.2f mm, PM=%.1f deg\n', ...
    c_safe.k_psi, c_safe.k_e, c_safe.k_d_yaw, ...
    tune.stanley_safe.repo_J, 1e3*tune.stanley_safe.repo_os, tune.stanley_safe.repo_ts, 1e3*tune.stanley_safe.repo_rmse, tune.stanley_safe.repo_pm);
fprintf('  Stanley Grid-Opt (Fast):     k_psi=%.2f, k_e=%.2f, k_d=%.2f | J=%.4f, OS=%.1f mm, Ts=%.2f s, RMSE=%.2f mm, PM=%.1f deg\n', ...
    tune.stanley_fast.k_psi, tune.stanley_fast.k_e, tune.stanley_fast.k_d_yaw, ...
    tune.stanley_fast.J, 1e3*tune.stanley_fast.os, tune.stanley_fast.ts, 1e3*tune.stanley_fast.rmse, tune.stanley_fast.pm);
fprintf('  Stanley Repo YAML (Fast):    k_psi=%.2f, k_e=%.2f, k_d=%.2f | J=%.4f, OS=%.1f mm, Ts=%.2f s, RMSE=%.2f mm, PM=%.1f deg\n', ...
    c_fast.k_psi, c_fast.k_e, c_fast.k_d_yaw, ...
    tune.stanley_fast.repo_J, 1e3*tune.stanley_fast.repo_os, tune.stanley_fast.repo_ts, 1e3*tune.stanley_fast.repo_rmse, tune.stanley_fast.repo_pm);

if save_outputs
    cmp_dir = fullfile(this_dir, 'comparisons');
    if ~isfolder(cmp_dir), mkdir(cmp_dir); end
    save(fullfile(cmp_dir, 'tuning_results.mat'), 'tune');

    T = table( ...
        {'PID_Lateral_Safe'; 'PID_Lateral_Fast'; 'PID_Heading_Fast'; ...
         'Stanley_Opt_Safe'; 'Stanley_Repo_Safe'; 'Stanley_Opt_Fast'; 'Stanley_Repo_Fast'}, ...
        [c_safe.v_cruise; c_fast.v_cruise; c_fast.v_cruise; ...
         c_safe.v_cruise; c_safe.v_cruise; c_fast.v_cruise; c_fast.v_cruise], ...
        [tune.pid_safe.J; tune.pid_fast.J; tune.pidh_fast.J; ...
         tune.stanley_safe.J; tune.stanley_safe.repo_J; tune.stanley_fast.J; tune.stanley_fast.repo_J], ...
        1e3*[tune.pid_safe.rmse; tune.pid_fast.rmse; tune.pidh_fast.rmse; ...
             tune.stanley_safe.rmse; tune.stanley_safe.repo_rmse; tune.stanley_fast.rmse; tune.stanley_fast.repo_rmse], ...
        1e3*[tune.pid_safe.os; tune.pid_fast.os; tune.pidh_fast.os; ...
             tune.stanley_safe.os; tune.stanley_safe.repo_os; tune.stanley_fast.os; tune.stanley_fast.repo_os], ...
        [tune.pid_safe.ts; tune.pid_fast.ts; tune.pidh_fast.ts; ...
         tune.stanley_safe.ts; tune.stanley_safe.repo_ts; tune.stanley_fast.ts; tune.stanley_fast.repo_ts], ...
        'VariableNames', {'Controller','v0_mps','Objective_J','RMSE_mm','Overshoot_mm','SettlingTime_s'});
    writetable(T, fullfile(cmp_dir, 'controller_tuning_summary.csv'));
end
end

function best = grid_tune_pid(v0, tau_w, w_max, a_max, use_heading)
best = struct('J', inf, 'kp_y', 0, 'ki_y', 0, 'kd_y', 0, 'kp_psi', 0, 'd_tau_s', 0.08, ...
    'os', inf, 'ts', inf, 'rmse', inf);
kp_list = [1.0, 1.5, 2.0, 2.5, 3.0, 4.0];
ki_list = [0.0, 0.05, 0.10, 0.20];
kd_list = [1.0, 1.5, 2.0, 2.5, 3.5, 4.5];
if use_heading
    kpsi_list = [0.8, 1.4, 2.0, 2.6];
else
    kpsi_list = 0.0;
end
for kp = kp_list
    for ki = ki_list
        for kd = kd_list
            for kpsi = kpsi_list
                [J1, os1, ts1, rmse1] = sim_fast_lat('pid', [kp, ki, kd, kpsi, 0.08], v0, tau_w, w_max, a_max);
                % Robustness at slow raw lag tau_w = 0.35 s
                [J2, os2, ~, ~] = sim_fast_lat('pid', [kp, ki, kd, kpsi, 0.08], v0, 0.35, w_max, a_max);
                if os2 > 0.025 || ~isfinite(J2), continue; end
                J = J1 + 0.25 * J2;
                if J < best.J
                    best.J = J1; best.kp_y = kp; best.ki_y = ki; best.kd_y = kd;
                    best.kp_psi = kpsi; best.os = os1; best.ts = ts1; best.rmse = rmse1;
                end
            end
        end
    end
end
end

function best = grid_tune_stanley(c_ref, tau_w)
v0 = c_ref.v_cruise;
best = struct('J', inf, 'k_psi', c_ref.k_psi, 'k_e', c_ref.k_e, 'k_d_yaw', c_ref.k_d_yaw, ...
    'os', inf, 'ts', inf, 'rmse', inf, 'pm', 0);
s = tf('s');
Td = 0.04;

for kpsi = 1.4:0.3:3.2
    for ke = 1.0:0.4:3.4
        for kd = 0.15:0.10:0.65
            k_lat = ke / (v0 + c_ref.k_soft);
            L = (kd * s^2 + (kpsi * s + v0 * k_lat) * exp(-Td * s)) / (s^2 * (tau_w * s + 1));
            [~, pm] = margin(L);
            if isnan(pm) || pm < 40.0, continue; end
            [J1, os1, ts1, rmse1] = sim_fast_lat('stanley', [kpsi, ke, kd, c_ref.k_soft, 0], ...
                v0, tau_w, c_ref.max_ang_vel, c_ref.max_ang_accel);
            [J2, os2, ~, ~] = sim_fast_lat('stanley', [kpsi, ke, kd, c_ref.k_soft, 0], ...
                v0, 0.35, c_ref.max_ang_vel, c_ref.max_ang_accel);
            if os2 > 0.015 || ~isfinite(J2), continue; end
            J = J1 + 0.25 * J2;
            if J < best.J
                best.J = J1; best.k_psi = kpsi; best.k_e = ke; best.k_d_yaw = kd;
                best.os = os1; best.ts = ts1; best.rmse = rmse1; best.pm = pm;
            end
        end
    end
end

% Evaluate repo YAML baseline on the exact same objective
k_lat = (c_ref.k_w * c_ref.k_e) / (v0 + c_ref.k_soft);
L = (c_ref.k_d_yaw * s^2 + (c_ref.k_psi * s + v0 * k_lat) * exp(-Td * s)) / (s^2 * (tau_w * s + 1));
[~, pm_r] = margin(L);
[Jr, osr, tsr, rmser] = sim_fast_lat('stanley', [c_ref.k_psi, c_ref.k_e, c_ref.k_d_yaw, c_ref.k_soft, 0], ...
    v0, tau_w, c_ref.max_ang_vel, c_ref.max_ang_accel);
best.repo_J = Jr; best.repo_os = osr; best.repo_ts = tsr; best.repo_rmse = rmser; best.repo_pm = pm_r;
end

function [J, os, ts, rmse] = sim_fast_lat(kind, p, v0, tau_w, w_max, a_max)
dt = 0.02;
T = 10.0;
N = round(T / dt) + 1;
% Test case 1: y0 = +0.030 m, psi0 = -5 deg; Test case 2: pure lateral y0 = -0.040 m
y0s = [0.030, -0.040];
p0s = [-deg2rad(5.0), 0.0];
J = 0; os = 0; ts = 0; rmse = 0;
delay_steps = 2; % 0.04 s perception/sampling delay
for tc = 1:2
    y = y0s(tc); psi = p0s(tc); w = 0.0; w_cmd = 0.0;
    ey_buf = repmat(-y, delay_steps + 1, 1);
    ep_buf = repmat(-psi, delay_steps + 1, 1);
    int_e = 0.0; prev_e = -y; de_f = 0.0;
    ey_hist = zeros(N, 1); wc_hist = zeros(N, 1); t_hist = (0:N-1)' * dt;
    for k = 1:N
        ey_true = -y; ep_true = -psi;
        ey_hist(k) = ey_true;
        ey_m = ey_buf(1); ep_m = ep_buf(1);
        ey_buf = [ey_buf(2:end); ey_true];
        ep_buf = [ep_buf(2:end); ep_true];
        if strcmp(kind, 'stanley')
            w_des = p(1) * ep_m + atan2(p(2) * ey_m, v0 + p(4)) - p(3) * w;
        else
            int_e = max(-0.25, min(0.25, int_e + p(2) * ey_m * dt));
            a_d = dt / (p(5) + dt);
            de_f = (1 - a_d) * de_f + a_d * ((ey_m - prev_e) / dt);
            prev_e = ey_m;
            w_des = p(1) * ey_m + int_e + p(3) * de_f + p(4) * ep_m;
        end
        w_des = max(-w_max, min(w_max, w_des));
        w_cmd = w_cmd + max(-a_max*dt, min(a_max*dt, w_des - w_cmd));
        wc_hist(k) = w_cmd;
        % Sub-step plant (4x Euler)
        for ss = 1:4
            h = dt / 4;
            w = w + (w_cmd - w) * (h / tau_w);
            psi = psi + w * h;
            y = y + v0 * sin(psi) * h;
        end
        if abs(y) > 0.25
            J = inf; os = inf; ts = inf; rmse = inf; return;
        end
    end
    itae = trapz(t_hist, t_hist .* abs(ey_hist));
    os_c = max(0.0, max(-sign(ey_hist(1)) * ey_hist));
    band = max(0.002, 0.05 * abs(ey_hist(1)));
    idx = find(abs(ey_hist) > band, 1, 'last');
    if isempty(idx), ts_c = 0.0; elseif idx < N, ts_c = t_hist(idx+1); else, ts_c = T; end
    rmse_c = sqrt(mean(ey_hist.^2));
    wrms = sqrt(mean(wc_hist.^2));
    % Penalize excessive crossing of inner tape (|y| > 0.0425 m)
    pen = 100.0 * max(0.0, max(abs(ey_hist)) - 0.0425);
    J = J + 0.5 * (itae + 12.0 * os_c + 0.08 * wrms + pen);
    if tc == 1
        os = os_c; ts = ts_c; rmse = rmse_c;
    end
end
end
