function stab = stability_analysis(save_outputs)
%STABILITY_ANALYSIS Linearized stability & robustness analysis (Role 5).
%   Analyzes the linearized closed-loop lateral-heading dynamics of the AMR
%   with first-order actuator yaw lag tau_w and effective perception/sampling
%   delay T_d (30 Hz camera + EMA + 50 Hz controller):
%
%       e_y_dot   =  v0 * e_psi
%       e_psi_dot = -w
%       w_dot     = (1/tau_w) * (w_cmd - w)
%
%   Stanley + yaw-rate damping (linearized around e_y = 0, e_psi = 0):
%       w_cmd = k_lat * e_y + k_psi * e_psi - k_d_yaw * w
%       k_lat = (k_w * k_e) / (v0 + k_soft)
%
%   Produces:
%     - Closed-loop poles, damping ratios, Routh-Hurwitz tau_w_max
%     - Open-loop Bode plots, Gain Margin (dB), Phase Margin (deg), delay margin
%     - Sensitivity heatmaps/curves over (tau_w, v0, k_d_yaw)
%     - Comparison of Safe, Fast, Safe (Gazebo), Fast (Gazebo), Pre-tune Trial 2,
%       and Classical PID (pure lateral vs. PID + heading)
%
%   Requires: Control System Toolbox (tf, ss, margin, damp, pade).

if nargin < 1, save_outputs = true; end

this_dir  = fileparts(mfilename('fullpath'));
bonus_dir = fileparts(this_dir);
addpath(fullfile(bonus_dir, 'common'));
addpath(fullfile(bonus_dir, 'task1_lane_follow', 'parameters'));
addpath(fullfile(bonus_dir, 'task1_lane_follow', 'supporting_scripts'));

[~, ~, plant_hw, ~, c_safe, pid_safe] = load_amr_params('safe', 'hardware');
[~, ~, ~, ~, c_fast, pid_fast]        = load_amr_params('fast', 'hardware');
[~, ~, ~, ~, c_stuned, ~]             = load_amr_params('safe_tuned', 'hardware');
[~, ~, ~, ~, c_ftuned, ~]             = load_amr_params('fast_tuned', 'hardware');
[~, ~, plant_gz, ~, c_fgz, ~]         = load_amr_params('fast_gazebo', 'gazebo');

% Pre-tune Trial 2 Safe Mode (TASK1_HARDWARE_VALIDATION_REPORT.md Sec. 3)
c_pretune = c_safe;
c_pretune.v_cruise = 0.22;
c_pretune.k_psi = 1.6; c_pretune.k_e = 2.0; c_pretune.k_w = 1.0; c_pretune.k_d_yaw = 0.15;

% Effective perception + ZOH sampling + EMA lag delay (~0.040 s camera, ~0.020 s 50 Hz IMU/ZOH)
%   Camera: 1/(2*30) + 1/(2*50) + (1-0.75)/0.75 * (1/30) = 0.038 s -> 0.040 s
%   IMU/yaw loop: 1 tick @ 50 Hz (0.020 s) for finite realistic Gain Margin
T_d = 0.040;
T_w = 0.020;
s = tf('s');
ws = warning('off', 'Control:analysis:MarginUnstable');
cleanup_w = onCleanup(@() warning(ws));

cases = {
    'Safe (HW YAML)',        c_safe,    c_safe.v_cruise,    plant_hw.tau_w_s, T_d;
    'Safe-Tuned (ks=0.40)',  c_stuned,  c_stuned.v_cruise,  plant_hw.tau_w_s, T_d;
    'Fast (HW YAML)',        c_fast,    c_fast.v_cruise,    plant_hw.tau_w_s, T_d;
    'Fast-Tuned (ks=0.40)',  c_ftuned,  c_ftuned.v_cruise,  plant_hw.tau_w_s, T_d;
    'Fast (HW, tau_w=0.29)', c_fast,    c_fast.v_cruise,    0.29,             T_d;
    'Fast (HW, tau_w=0.35)', c_fast,    c_fast.v_cruise,    0.35,             T_d;
    'Fast (Gazebo profile)', c_fgz,     c_fgz.v_cruise,     plant_gz.tau_w_s, T_d;
    'Fast (Gz @ HW lag)',    c_fgz,     c_fgz.v_cruise,     0.35,             T_d;
    'Trial 2 Pre-tune',      c_pretune, 0.35,               0.35,             T_d;
};

rows = cell(size(cases, 1) + 4, 11);
fprintf('=== Linearized Closed-Loop Stability Analysis (T_delay = %.3f s) ===\n', T_d);
fprintf('%-22s | v0   | tau_w | k_lat | tau_max | GM(dB) | PM(deg) | DM(s) | zeta_min | wn(r/s) | Stable\n', 'Profile');
fprintf('%s\n', repmat('-', 1, 108));

L_store = cell(size(cases, 1) + 4, 1);
lbl_store = cell(size(cases, 1) + 4, 1);

for i = 1:size(cases, 1)
    lbl = cases{i, 1}; c = cases{i, 2}; v0 = cases{i, 3}; tw = cases{i, 4}; td = cases{i, 5};
    k_lat = (c.k_w * c.k_e) / (v0 + c.k_soft);
    tau_max_nodelay = (1.0 + c.k_d_yaw) * c.k_psi / max(1e-9, v0 * k_lat);

    % Delay-free state-space for exact poles & damping
    Acl = [0, v0, 0;
           0, 0, -1;
           k_lat/tw, c.k_psi/tw, -(1 + c.k_d_yaw)/tw];
    p_cl = eig(Acl);
    wn = abs(p_cl);
    zeta = -real(p_cl) ./ max(wn, 1e-12);
    % Dominant (lowest damping ratio) mode
    [zeta_min, idx_d] = min(zeta);
    wn_dom = wn(idx_d);

    % Open-loop transfer function broken at actuator input w_cmd (exact delays)
    L_act = (c.k_d_yaw * s^2 * exp(-T_w * s) + (c.k_psi * s + v0 * k_lat) * exp(-td * s)) / (s^2 * (tw * s + 1));
    [Gm, Pm, ~, Wcp] = margin(L_act);
    Gm_dB = 20 * log10(Gm);
    if isfinite(Wcp) && Wcp > 0 && Pm > 0
        dm = deg2rad(Pm) / Wcp;
    else
        dm = 0.0;
    end
    is_stab = all(real(p_cl) < 0) && (Pm > 0) && (Gm > 1 || isinf(Gm));

    L_store{i} = L_act;
    lbl_store{i} = lbl;
    rows(i, :) = {lbl, v0, tw, k_lat, tau_max_nodelay, Gm_dB, Pm, dm, zeta_min, wn_dom, double(is_stab)};
    fprintf('%-22s | %.2f | %.3f | %.3f | %7.2f | %6.1f | %7.1f | %.3f | %8.3f | %7.2f | %d\n', ...
        lbl, v0, tw, k_lat, tau_max_nodelay, Gm_dB, Pm, dm, zeta_min, wn_dom, is_stab);
end

% Add PID comparison cases (tuned PD/PID lateral, Ki=0.15 variant, PID+heading)
pid_ki = pid_fast; pid_ki.ki_y = 0.15;
pid_hd = pid_fast; pid_hd.use_heading = 1.0; pid_hd.kp_y = 3.0; pid_hd.kd_y = 1.5; pid_hd.kp_psi = 2.0;
pid_cases = {
    'PD Lateral (Safe v)',   pid_safe, c_safe.v_cruise, plant_hw.tau_w_s, T_d;
    'PD Lateral (Fast v)',   pid_fast, c_fast.v_cruise, plant_hw.tau_w_s, T_d;
    'PID Ki=0.15 (Fast v)',  pid_ki,   c_fast.v_cruise, plant_hw.tau_w_s, T_d;
    'PD+Heading (Fast v)',   pid_hd,   c_fast.v_cruise, plant_hw.tau_w_s, T_d;
};
for j = 1:size(pid_cases, 1)
    idx = size(cases, 1) + j;
    lbl = pid_cases{j, 1}; pp = pid_cases{j, 2}; v0 = pid_cases{j, 3}; tw = pid_cases{j, 4}; td = pid_cases{j, 5};
    C_pid = pp.kp_y + pp.ki_y / s + (pp.kd_y * s) / (pp.d_tau_s * s + 1);
    if pp.use_heading > 0.5
        L_pid = ((v0 * C_pid + pp.kp_psi * s) * exp(-td * s)) / (s^2 * (tw * s + 1));
        L_nd = minreal((v0 * C_pid + pp.kp_psi * s) / (s^2 * (tw * s + 1)), 1e-6);
    else
        L_pid = (v0 * C_pid * exp(-td * s)) / (s^2 * (tw * s + 1));
        L_nd = minreal((v0 * C_pid) / (s^2 * (tw * s + 1)), 1e-6);
    end
    [Gm, Pm, ~, Wcp] = margin(L_pid);
    Gm_dB = 20 * log10(Gm);
    dm = 0.0; if isfinite(Wcp) && Wcp > 0 && Pm > 0, dm = deg2rad(Pm) / Wcp; end
    T_nd = feedback(L_nd, 1);
    p_cl = pole(T_nd);
    wn = abs(p_cl); zeta = -real(p_cl) ./ max(wn, 1e-12);
    [zeta_min, idx_d] = min(zeta); wn_dom = wn(idx_d);
    is_stab = all(real(p_cl) < 0) && (Pm > 0) && (Gm > 1 || isinf(Gm));
    L_store{idx} = L_pid;
    lbl_store{idx} = lbl;
    rows(idx, :) = {lbl, v0, tw, pp.kp_y, NaN, Gm_dB, Pm, dm, zeta_min, wn_dom, double(is_stab)};
    fprintf('%-22s | %.2f | %.3f | %.3f |     N/A | %6.1f | %7.1f | %.3f | %8.3f | %7.2f | %d\n', ...
        lbl, v0, tw, pp.kp_y, Gm_dB, Pm, dm, zeta_min, wn_dom, is_stab);
end

T_stab = cell2table(rows, 'VariableNames', { ...
    'Profile','v0_mps','tau_w_s','k_lat','tau_w_max_nodelay_s', ...
    'GM_dB','PM_deg','DelayMargin_s','zeta_min','wn_dom_radps','Stable'});

% --- Sensitivity sweeps: Phase Margin & min damping vs tau_w, v0, k_d_yaw ---
tau_grid = 0.04:0.02:0.54;
kd_grid  = [0.0, 0.15, 0.30, 0.42, 0.60];
v_grid   = 0.20:0.05:1.00;

pm_vs_tau_safe = zeros(size(tau_grid));
pm_vs_tau_fast = zeros(size(tau_grid));
pm_vs_tau_fgz  = zeros(size(tau_grid));
pm_vs_tau_pid  = zeros(size(tau_grid));
for k = 1:numel(tau_grid)
    tw = tau_grid(k);
    pm_vs_tau_safe(k) = stanley_pm(c_safe, c_safe.v_cruise, tw, T_d);
    pm_vs_tau_fast(k) = stanley_pm(c_fast, c_fast.v_cruise, tw, T_d);
    pm_vs_tau_fgz(k)  = stanley_pm(c_fgz,  c_fgz.v_cruise,  tw, T_d);
    C_p = pid_fast.kp_y + pid_fast.ki_y / s + (pid_fast.kd_y * s) / (pid_fast.d_tau_s * s + 1);
    [~, pm_p] = margin((c_fast.v_cruise * C_p * exp(-T_d * s)) / (s^2 * (tw * s + 1)));
    pm_vs_tau_pid(k) = pm_p;
end

zeta_kd = zeros(numel(kd_grid), numel(tau_grid));
for i = 1:numel(kd_grid)
    ct = c_fast; ct.k_d_yaw = kd_grid(i);
    k_lat = (ct.k_w * ct.k_e) / (ct.v_cruise + ct.k_soft);
    for k = 1:numel(tau_grid)
        tw = tau_grid(k);
        Acl = [0, ct.v_cruise, 0; 0, 0, -1; k_lat/tw, ct.k_psi/tw, -(1+ct.k_d_yaw)/tw];
        p = eig(Acl);
        zeta_kd(i, k) = min(-real(p) ./ max(abs(p), 1e-12));
    end
end

pm_vs_v_safe = arrayfun(@(v) stanley_pm(c_safe, v, plant_hw.tau_w_s, T_d), v_grid);
pm_vs_v_fast = arrayfun(@(v) stanley_pm(c_fast, v, plant_hw.tau_w_s, T_d), v_grid);

stab = struct('table', T_stab, 'tau_grid', tau_grid, 'v_grid', v_grid, ...
    'pm_vs_tau_safe', pm_vs_tau_safe, 'pm_vs_tau_fast', pm_vs_tau_fast);

if save_outputs
    out_dir = fullfile(this_dir, 'performance_metrics');
    fig_dir = fullfile(bonus_dir, 'figures');
    if ~isfolder(out_dir), mkdir(out_dir); end
    if ~isfolder(fig_dir), mkdir(fig_dir); end
    writetable(T_stab, fullfile(out_dir, 'stability_margins_summary.csv'));

    % Figure A: 4-panel Stability & Robustness
    fig = figure('Visible', 'off', 'Position', [80 80 1180 780], 'Color', 'w');

    % (1) Bode magnitude & phase (combined via margin curves for key loops)
    w_vec = logspace(-1, 2, 400);
    sel_idx = [1, 3, 7, 11];
    cols = {[0.0 0.45 0.74], [0.85 0.33 0.10], [0.47 0.67 0.19], [0.49 0.18 0.56]};
    subplot(2, 2, 1); hold on; grid on;
    for ii = 1:numel(sel_idx)
        [mag, ~] = bode(L_store{sel_idx(ii)}, w_vec);
        semilogx(w_vec, 20*log10(squeeze(mag)), 'Color', cols{ii}, 'LineWidth', 1.6);
    end
    yline(0, 'k--', '0 dB', 'HandleVisibility', 'off');
    set(gca, 'XScale', 'log');
    xlabel('Frequency \omega [rad/s]'); ylabel('Magnitude [dB]');
    title('Open-Loop Bode Magnitude (T_d = 0.04 s, T_w = 0.02 s)');
    legend(lbl_store(sel_idx), 'Location', 'southwest', 'FontSize', 8);

    subplot(2, 2, 2); hold on; grid on;
    for ii = 1:numel(sel_idx)
        [~, ph] = bode(L_store{sel_idx(ii)}, w_vec);
        ph_deg = squeeze(ph);
        % Unwrap into [-360, 0] neighborhood for readable phase plot
        while mean(ph_deg) > 90, ph_deg = ph_deg - 360; end
        semilogx(w_vec, ph_deg, 'Color', cols{ii}, 'LineWidth', 1.6);
    end
    yline(-180, 'r--', '-180^\circ', 'HandleVisibility', 'off');
    set(gca, 'XScale', 'log');
    ylim([-260, -60]);
    xlabel('Frequency \omega [rad/s]'); ylabel('Phase [deg]');
    title('Open-Loop Bode Phase (T_d = 0.04 s, T_w = 0.02 s)');

    % (3) Phase Margin vs Actuator Lag tau_w
    subplot(2, 2, 3); hold on; grid on;
    plot(tau_grid, pm_vs_tau_safe, 'Color', cols{1}, 'LineWidth', 1.8);
    plot(tau_grid, pm_vs_tau_fast, 'Color', cols{2}, 'LineWidth', 1.8);
    plot(tau_grid, pm_vs_tau_fgz,  'Color', cols{3}, 'LineWidth', 1.5, 'LineStyle', '-.');
    plot(tau_grid, pm_vs_tau_pid,  'Color', cols{4}, 'LineWidth', 1.6, 'LineStyle', '--');
    yline(30, 'k:', '30^\circ min target', 'LabelHorizontalAlignment', 'left', 'HandleVisibility', 'off');
    yline(0,  'r-', 'Instability', 'HandleVisibility', 'off');
    xline(0.20, 'b:', '\tau_w=0.20s', 'LabelVerticalAlignment', 'top', 'LabelHorizontalAlignment', 'left', 'LabelOrientation', 'horizontal', 'HandleVisibility', 'off');
    xline(0.35, 'm:', {'\tau_w=0.35s', '(raw)'}, 'LabelVerticalAlignment', 'top', 'LabelHorizontalAlignment', 'left', 'LabelOrientation', 'horizontal', 'HandleVisibility', 'off');
    ylim([0 105]);
    xlabel('Yaw Actuator Lag \tau_w [s]'); ylabel('Phase Margin [deg]');
    title('Phase Margin Sensitivity to Yaw Actuator Lag');
    legend('Safe (HW)', 'Fast (HW)', 'Fast (Gazebo)', 'PD Lateral (Fast v)', 'Location', 'northeast', 'FontSize', 8);

    % (4) Effect of EKF Yaw-Rate Damping k_d_yaw on Min Damping Ratio
    subplot(2, 2, 4); hold on; grid on;
    cmap = lines(numel(kd_grid));
    for i = 1:numel(kd_grid)
        plot(tau_grid, zeta_kd(i, :), 'Color', cmap(i, :), 'LineWidth', 1.6, ...
            'DisplayName', sprintf('k_{d,yaw} = %.2f', kd_grid(i)));
    end
    yline(0.707, 'k:', '\zeta = 0.707', 'LabelHorizontalAlignment', 'left', 'HandleVisibility', 'off');
    xline(0.20, 'b:', 'HandleVisibility', 'off'); xline(0.35, 'm:', 'HandleVisibility', 'off');
    xlabel('Yaw Actuator Lag \tau_w [s]'); ylabel('Min Closed-Loop Damping Ratio \zeta_{min}');
    title('Fast Mode Damping Ratio vs. Yaw-Rate Damping k_{d,yaw}');
    legend('Location', 'northeast', 'FontSize', 8);

    sgtitle('MCT443s AMR — Linearized Lateral-Heading Stability & Robustness Analysis', 'FontWeight', 'bold');
    exportgraphics(fig, fullfile(fig_dir, 'fig_stability_analysis.png'), 'Resolution', 200);
    close(fig);

    % Figure B: Pole-zero map & PM vs cruise speed
    fig2 = figure('Visible', 'off', 'Position', [100 100 1000 400], 'Color', 'w');
    subplot(1, 2, 1); hold on; grid on;
    for ii = [1, 3, 6, 7, 9]
        c = cases{ii, 2}; v0 = cases{ii, 3}; tw = cases{ii, 4};
        kl = (c.k_w * c.k_e) / (v0 + c.k_soft);
        Acl = [0, v0, 0; 0, 0, -1; kl/tw, c.k_psi/tw, -(1+c.k_d_yaw)/tw];
        p = eig(Acl);
        plot(real(p), imag(p), 'x', 'MarkerSize', 9, 'LineWidth', 2.0, 'DisplayName', cases{ii, 1});
    end
    xline(0, 'r--', 'Imaginary Axis', 'HandleVisibility', 'off');
    xlabel('Real Axis [s^{-1}]'); ylabel('Imaginary Axis [s^{-1}]');
    title('Closed-Loop Poles (Delay-Free Linearized Model)');
    legend('Location', 'southwest', 'FontSize', 8);

    subplot(1, 2, 2); hold on; grid on;
    plot(v_grid, pm_vs_v_safe, 'b-', 'LineWidth', 1.8, 'DisplayName', 'Safe (HW YAML)');
    plot(v_grid, pm_vs_v_fast, 'r-', 'LineWidth', 1.8, 'DisplayName', 'Fast (HW YAML)');
    yline(30, 'k:', '30^\circ target', 'LabelHorizontalAlignment', 'left', 'HandleVisibility', 'off');
    xline(0.55, 'b:', 'HandleVisibility', 'off'); xline(0.74, 'r:', 'HandleVisibility', 'off');
    xlabel('Forward Cruise Speed v_0 [m/s]'); ylabel('Phase Margin [deg]');
    title('Phase Margin vs. Speed (\tau_w = 0.20 s, T_d = 0.04 s)');
    legend('Location', 'northeast');
    sgtitle('Closed-Loop Pole Locations & Speed Robustness');
    exportgraphics(fig2, fullfile(fig_dir, 'fig_poles_and_speed_margin.png'), 'Resolution', 200);
    close(fig2);
    fprintf('Saved stability CSV and plots.\n');
end
end

function pm = stanley_pm(c, v0, tw, td)
s = tf('s');
k_lat = (c.k_w * c.k_e) / (v0 + c.k_soft);
L = (c.k_d_yaw * s^2 * exp(-0.02 * s) + (c.k_psi * s + v0 * k_lat) * exp(-td * s)) / (s^2 * (tw * s + 1));
[~, pm] = margin(L);
if isnan(pm), pm = -999; end
end
