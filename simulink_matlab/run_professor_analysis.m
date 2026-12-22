function run_professor_analysis()
%RUN_PROFESSOR_ANALYSIS Generates all classical control plots, tables, and
%   Simulink verification figures requested by the professor:
%     1. Open-Loop Analysis of Uncompensated Plant G(s):
%          Pole-Zero Map, Open-Loop Step (divergent), Root Locus, Open-Loop Bode
%     2. Combined Step Response Comparison (Lead vs Lead-Lag vs PD vs PID)
%     3. External Disturbance Rejection Comparison (+40 mN impulse tap)
%     4. Open-Loop Bode & Gain/Phase Margins Comparison
%     5. Nonlinear Behavioral Simulink (Maglev_Behavioral_PID.slx) vs Linear Model
%     6. Exported CSV Metrics Table (Tr, Ts, %OS, ess, GM, PM, f_gc)

scriptDir = fileparts(mfilename('fullpath'));
figDir    = fullfile(scriptDir, 'report_figures');
if ~exist(figDir, 'dir'), mkdir(figDir); end

p    = maglev_params('best_3');
ctrl = design_controllers(p);
assignin('base', 'p', p);
assignin('base', 'ctrl', ctrl);

%% ==================== PRINT TRANSFER FUNCTION & POLES ===================
fprintf('\n====================================================================\n');
fprintf('  LINEARIZED MAGLEV PLANT TRANSFER FUNCTION G(s) = dP(s) / dU(s)\n');
fprintf('====================================================================\n');
fprintf('  G(s) = %.4e / (s^3 + %.3f s^2 + %.3f s + %.3f)\n', ...
    ctrl.plant.num, ctrl.plant.den(2), ctrl.plant.den(3), ctrl.plant.den(4));
fprintf('  Open-Loop Poles:\n');
for k = 1:numel(ctrl.plant.poles)
    r = ctrl.plant.poles(k);
    tag = '';
    if real(r) > 0, tag = '  <-- UNSTABLE RHP POLE!'; end
    fprintf('    p%d = %+.3f rad/s (%.2f Hz)%s\n', k, real(r), abs(r)/(2*pi), tag);
end
fprintf('  Static Stability Boundary: Kp_min = %.2f V/V\n\n', ctrl.plant.Kp_min);

%% ==================== FIGURE 1: OPEN-LOOP ANALYSIS ======================
fig1 = newLightFig([80 80 1120 760]);

% (a) Pole-Zero Map
subplot(2,2,1); hold on; grid on;
xline(0, 'k--', 'LineWidth', 1.1, 'HandleVisibility', 'off');
yline(0, 'k--', 'LineWidth', 1.1, 'HandleVisibility', 'off');
ps = ctrl.plant.poles;
plot(real(ps(real(ps)<0)), imag(ps(real(ps)<0)), 'bx', 'MarkerSize', 12, 'LineWidth', 2.2, 'DisplayName', 'Stable LHP Poles');
plot(real(ps(real(ps)>0)), imag(ps(real(ps)>0)), 'rx', 'MarkerSize', 13, 'LineWidth', 2.5, 'DisplayName', 'Unstable RHP Pole (+14.4 rad/s)');
xlim([-95 30]); ylim([-25 25]);
xlabel('Real Axis (\sigma, rad/s)'); ylabel('Imaginary Axis (j\omega, rad/s)');
title('(a) Open-Loop Pole-Zero Map of G(s)');
legend('Location', 'northwest');

% (b) Open-Loop Step Response (Divergence)
subplot(2,2,2); hold on; grid on;
t_ol = linspace(0, 0.35, 500);
y_ol = lsim_tf(ctrl.plant.num, ctrl.plant.den, ones(size(t_ol)), t_ol);
plot(t_ol, y_ol, 'r-', 'LineWidth', 2.0);
xlabel('Time (s)'); ylabel('\DeltaP (counts per +1 V step)');
title('(b) Uncompensated Open-Loop Step Response (Unstable!)');
text(0.05, 0.65*max(y_ol), 'Exponential divergence\rightarrow Magnet hits coil or drops!', ...
    'Color', [0.75 0 0], 'FontWeight', 'bold', 'FontSize', 9);

% (c) Root Locus of Uncompensated Plant G(s)
subplot(2,2,3); hold on; grid on;
xline(0, 'k--', 'LineWidth', 1.1); yline(0, 'k--', 'LineWidth', 1.1);
K_vec = [0, logspace(-2, 3.2, 1200)];
rl_pts = zeros(numel(K_vec), 3);
for k = 1:numel(K_vec)
    ch_poly = poly_add(ctrl.plant.den, K_vec(k) * ctrl.plant.num);
    rl_pts(k, :) = sort_roots_prev(roots(ch_poly), k, rl_pts);
end
plot(real(rl_pts), imag(rl_pts), 'LineWidth', 1.6);
plot(real(ps), imag(ps), 'kx', 'MarkerSize', 10, 'LineWidth', 2);
xlim([-110 40]); ylim([-70 70]);
xlabel('Real Axis (\sigma, rad/s)'); ylabel('Imaginary Axis (j\omega, rad/s)');
title('(c) Root Locus of Uncompensated G(s) (P-Only Always Unstable)');

% (d) Open-Loop Bode of Uncompensated Plant G(s)
subplot(2,2,4); hold on; grid on;
f_hz = logspace(-0.5, 2.3, 800);
w    = 2*pi*f_hz;
G_jw = eval_tf(ctrl.plant.num, ctrl.plant.den, 1j*w);
yyaxis left
semilogx(f_hz, 20*log10(abs(G_jw)), 'b-', 'LineWidth', 1.8);
ylabel('Magnitude (dB)');
yyaxis right
ph_ol = unwrap_from_m180(angle(G_jw)*180/pi);
semilogx(f_hz, ph_ol, 'r--', 'LineWidth', 1.6);
yline(-180, 'k:');
ylabel('Phase (deg)');
xlabel('Frequency (Hz)');
title('(d) Open-Loop Bode of G(s) (Phase < -180^\circ Everywhere)');
set(gca, 'XScale', 'log');

sgtitle('Uncompensated Maglev Plant Analysis — Why Feedback + Phase Lead Is Mandatory', 'FontSize', 13, 'FontWeight', 'bold');
exportgraphics(fig1, fullfile(figDir, 'fig1_open_loop_analysis.png'), 'Resolution', 200);
close(fig1);

%% ==================== FIGURE 2 & TABLE: CONTROLLER COMPARISON ===========
list = {ctrl.lead, ctrl.leadlag, ctrl.pd, ctrl.pid};
cols = {[0.0 0.45 0.78], [0.85 0.40 0.0], [0.10 0.58 0.20], [0.78 0.10 0.18]};
t_step = linspace(0, 3.0, 6001);
u_step = ones(size(t_step));

metrics = struct([]);
Y_all = zeros(numel(list), numel(t_step));
U_all = zeros(numel(list), numel(t_step));
L_all = zeros(numel(list), numel(w));

fprintf('=================================================================================================\n');
fprintf('  CONTROLLER PERFORMANCE COMPARISON (Unit Step + Frequency-Domain Margins)\n');
fprintf('=================================================================================================\n');
fprintf('%-22s | %7s | %7s | %7s | %7s | %8s | %8s | %7s\n', ...
    'Controller', 'Tr (ms)', 'Ts (ms)', 'OS (%)', 'ess (%)', 'PM (deg)', 'GM (dB)', 'fgc(Hz)');
fprintf('%s\n', repmat('-', 1, 97));

for k = 1:numel(list)
    C = list{k};
    % Open-loop L(s) = C(s) * G(s)
    numL = conv(C.num, ctrl.plant.num);
    denL = conv(C.den, ctrl.plant.den);
    % Closed-loop T(s) = L(s) / (1 + L(s)) = numL / (denL + numL)
    denCL = poly_add(denL, numL);
    % Control effort S_u(s) = C(s) / (1 + L(s)) = (C.num * G.den) / denCL
    numU  = conv(C.num, ctrl.plant.den);

    y = lsim_tf(numL, denCL, u_step, t_step);
    u = lsim_tf(numU, denCL, u_step, t_step);
    Y_all(k, :) = y;
    U_all(k, :) = u;

    % Time-domain metrics
    y_ss = y(end);
    ess_pct = abs(1.0 - y_ss) * 100.0;
    os_pct  = max(0, (max(y) - y_ss) / max(abs(y_ss), 1e-6) * 100.0);
    i10 = find(y >= 0.10*y_ss, 1, 'first');
    i90 = find(y >= 0.90*y_ss, 1, 'first');
    Tr_ms = (t_step(i90) - t_step(i10)) * 1000.0;
    out_band = find(abs(y - y_ss) > 0.02 * abs(y_ss), 1, 'last');
    Ts_ms = t_step(min(numel(t_step), out_band + 1)) * 1000.0;

    % Frequency-domain margins
    L_jw = eval_tf(numL, denL, 1j*w);
    L_all(k, :) = L_jw;
    mag_db = 20*log10(abs(L_jw));
    ph_deg = unwrap_from_m180(angle(L_jw)*180/pi);

    % Gain crossover (0 dB, descending)
    gc_idx = find(mag_db(1:end-1) >= 0 & mag_db(2:end) < 0, 1, 'last');
    if isempty(gc_idx), [~, gc_idx] = min(abs(mag_db)); end
    f_gc = f_hz(gc_idx);
    pm   = ph_deg(gc_idx) + 180.0;

    % Phase crossover (-180 deg after the stabilizing hump, i.e., high-freq GM)
    pc_idx = find(ph_deg(1:end-1) >= -180 & ph_deg(2:end) < -180, 1, 'last');
    if ~isempty(pc_idx)
        gm_db = -mag_db(pc_idx);
    else
        gm_db = Inf;
    end

    metrics(k).Controller = C.name;
    metrics(k).Tr_ms      = Tr_ms;
    metrics(k).Ts_ms      = Ts_ms;
    metrics(k).OS_pct     = os_pct;
    metrics(k).ess_pct    = ess_pct;
    metrics(k).PM_deg     = pm;
    metrics(k).GM_dB      = gm_db;
    metrics(k).fgc_Hz     = f_gc;

    fprintf('%-22s | %7.1f | %7.1f | %7.1f | %7.2f | %+8.1f | %8.1f | %7.2f\n', ...
        C.name, Tr_ms, Ts_ms, os_pct, ess_pct, pm, gm_db, f_gc);
end

% Export metrics table to CSV for easy insertion into report
T_metrics = struct2table(metrics);
writetable(T_metrics, fullfile(figDir, 'controller_metrics_table.csv'));

% Plot Figure 2: Combined Step Response + Control Voltage
fig2 = newLightFig([80 80 1050 640]);
subplot(2,1,1); hold on; grid on;
yline(1.0,  'k--', 'LineWidth', 1.2, 'DisplayName', 'Reference (1.0)');
yline(1.02, 'k:',  'HandleVisibility', 'off');
yline(0.98, 'k:',  'HandleVisibility', 'off');
for k = 1:numel(list)
    plot(t_step*1000, Y_all(k,:), 'Color', cols{k}, 'LineWidth', 2.0, ...
        'DisplayName', sprintf('%s (Ts=%.0fms, OS=%.1f%%, ess=%.1f%%)', ...
        list{k}.name, metrics(k).Ts_ms, metrics(k).OS_pct, metrics(k).ess_pct));
end
xlim([0 2000]); ylim([0 2.3]);
ylabel('Normalized Position Response');
title('Closed-Loop Step Response Comparison (All Controllers on One Output Plot)');
legend('Location', 'northeast');

subplot(2,1,2); hold on; grid on;
for k = 1:numel(list)
    plot(t_step*1000, U_all(k,:), 'Color', cols{k}, 'LineWidth', 1.8, 'DisplayName', list{k}.name);
end
xlim([0 2000]);
xlabel('Time (ms)'); ylabel('Control Effort \DeltaU (V per count)');
title('Control Effort \DeltaU(t)');
legend('Location', 'northeast');
exportgraphics(fig2, fullfile(figDir, 'fig2_controller_comparison_step.png'), 'Resolution', 200);
close(fig2);

%% ==================== FIGURE 3: DISTURBANCE REJECTION ===================
% Disturbance transfer function: dP(s) / F_dist(s) = G_d(s) / (1 + C(s)G(s))
% where G_d(s) = -ks / (m*s^2 + b*s - kx)  (downward +F_dist increases x -> decreases P)
t_dist = linspace(0, 1.2, 2401);
F_pulse = zeros(size(t_dist));
F_pulse(t_dist >= 0.10 & t_dist <= 0.125) = 0.04; % +40 mN downward tap for 25 ms

fig3 = newLightFig([80 80 1050 480]);
hold on; grid on;
yline(0, 'k--', 'LineWidth', 1.1, 'DisplayName', 'Equilibrium (\DeltaP = 0)');
den_mech = [p.m_mag, p.b_air, -ctrl.plant.kx];
den_coil = [p.tau_coil_rise, 1.0];
for k = 1:numel(list)
    C = list{k};
    numL  = conv(C.num, ctrl.plant.num);
    denL  = conv(C.den, ctrl.plant.den);
    denCL = poly_add(denL, numL);
    % Numerator of dP/F_dist: (-ks / den_mech) / (1 + C*G)
    %   = (-ks * den_coil * C.den) / (den_coil*den_mech*C.den + C.num*numG_unnorm)
    scale_G = (p.tau_coil_rise * p.m_mag);
    numD = (-ctrl.plant.ks / scale_G) * conv(den_coil, C.den);
    y_d  = lsim_tf(numD, denCL, F_pulse, t_dist);
    plot(t_dist*1000, y_d, 'Color', cols{k}, 'LineWidth', 2.0, 'DisplayName', list{k}.name);
end
xlabel('Time (ms)'); ylabel('Position Deviation \DeltaP (counts)');
title('External Disturbance Rejection (+40 mN Downward Impulse Tap at t = 100 ms)');
legend('Location', 'southeast');
exportgraphics(fig3, fullfile(figDir, 'fig3_disturbance_rejection.png'), 'Resolution', 200);
close(fig3);

%% ==================== FIGURE 4: BODE & MARGINS COMPARISON ===============
fig4 = newLightFig([80 80 1050 640]);
subplot(2,1,1); hold on; grid on;
for k = 1:numel(list)
    semilogx(f_hz, 20*log10(abs(L_all(k,:))), 'Color', cols{k}, 'LineWidth', 1.8, ...
        'DisplayName', sprintf('%s (PM=%+.1f^\\circ, GM=%.1fdB)', list{k}.name, metrics(k).PM_deg, metrics(k).GM_dB));
end
yline(0, 'k--', 'HandleVisibility', 'off');
set(gca, 'XScale', 'log'); ylim([-40 40]);
ylabel('Magnitude (dB)'); title('Open-Loop Bode Comparison L(j\omega) = C(j\omega)G(j\omega)');
legend('Location', 'southwest');

subplot(2,1,2); hold on; grid on;
for k = 1:numel(list)
    ph_k = unwrap_from_m180(angle(L_all(k,:))*180/pi);
    semilogx(f_hz, ph_k, 'Color', cols{k}, 'LineWidth', 1.8, 'DisplayName', list{k}.name);
end
yline(-180, 'k--', 'LineWidth', 1.2, 'DisplayName', '-180^\circ Stability Line');
set(gca, 'XScale', 'log'); ylim([-320 -110]);
xlabel('Frequency (Hz)'); ylabel('Phase (deg)');
exportgraphics(fig4, fullfile(figDir, 'fig4_bode_margins_comparison.png'), 'Resolution', 200);
close(fig4);

%% ==================== FIGURE 5: NONLINEAR SIMULINK VALIDATION ===========
modelName = 'Maglev_Behavioral_PID';
load_system(fullfile(scriptDir, [modelName '.slx']));

% Run 1: Hardware PD (best_3: Kp=70, Ki=0, Kd=4.0) with +6 count step & +40 mN tap
p_pd = maglev_params('best_3');
p_pd.T_sim = 2.4; p_pd.x_init = p_pd.x0; p_pd.i_init = p_pd.I0_eq;
p_pd.sp_step_time = 0.6; p_pd.sp_step_delta = 6.0;
p_pd.dist_time = 1.5; p_pd.dist_dur = 0.025; p_pd.dist_force = 0.04;
assignin('base', 'p', p_pd);
log_pd = sim(modelName, 'ReturnWorkspaceOutputs', 'on').get('beh_log');

% Run 2: Tuned PID (Kp=70, Ki=40, Kd=4.5) on same nonlinear Simulink model
p_pid = p_pd;
p_pid.Kp = ctrl.pid.Kp; p_pid.Ki = ctrl.pid.Ki; p_pid.Kd = ctrl.pid.Kd;
assignin('base', 'p', p_pid);
log_pid = sim(modelName, 'ReturnWorkspaceOutputs', 'on').get('beh_log');
close_system(modelName, 0);

fig5 = newLightFig([80 80 1050 660]);
subplot(3,1,1); hold on; grid on;
plot(log_pd(:,1),  log_pd(:,2),  'k--', 'LineWidth', 1.2, 'DisplayName', 'Setpoint SP');
plot(log_pd(:,1),  log_pd(:,3),  'Color', cols{3}, 'LineWidth', 1.8, 'DisplayName', 'Nonlinear Simulink: PD (Hardware best\_3)');
plot(log_pid(:,1), log_pid(:,3), 'Color', cols{4}, 'LineWidth', 1.8, 'DisplayName', 'Nonlinear Simulink: PID (Tuned, Ki=120)');
ylabel('Position P (counts)');
title('Maglev\_Behavioral\_PID.slx — Setpoint Step (+6 cnt @ 0.6s) & External Tap (+40 mN @ 1.5s)');
legend('Location', 'southeast');

subplot(3,1,2); hold on; grid on;
plot(log_pd(:,1),  log_pd(:,5), 'Color', cols{3}, 'LineWidth', 1.8, 'DisplayName', 'PD Air Gap');
plot(log_pid(:,1), log_pid(:,5), 'Color', cols{4}, 'LineWidth', 1.8, 'DisplayName', 'PID Air Gap');
ylabel('Air Gap x (mm)'); legend('Location', 'northeast');

subplot(3,1,3); hold on; grid on;
plot(log_pd(:,1),  log_pd(:,4), 'Color', cols{3}, 'LineWidth', 1.6, 'DisplayName', 'U (PD)');
plot(log_pid(:,1), log_pid(:,4), 'Color', cols{4}, 'LineWidth', 1.6, 'DisplayName', 'U (PID)');
xlabel('Time (s)'); ylabel('Coil Voltage U (V)'); legend('Location', 'northeast');
exportgraphics(fig5, fullfile(figDir, 'fig5_nonlinear_simulink_pid.png'), 'Resolution', 200);
close(fig5);

% Restore default workspace
p = maglev_params('best_3');
assignin('base', 'p', p);
fprintf('\nAll 5 professor-deliverable figures & metrics CSV saved to:\n  %s\n', figDir);
end

%% ==================== PURE BASE-MATLAB HELPER FUNCTIONS =================
function f = newLightFig(pos)
f = figure('Visible', 'off', 'Position', pos);
try
    f.Theme = 'light';
catch
    set(f, 'Color', 'w');
end
end

function val = eval_tf(num, den, s)
val = polyval(num, s) ./ polyval(den, s);
end

function c = poly_add(a, b)
na = numel(a); nb = numel(b);
n = max(na, nb);
c = [zeros(1, n-na), a] + [zeros(1, n-nb), b];
end

function ph = unwrap_from_m180(ph_raw)
ph = unwrap(ph_raw * pi / 180) * 180 / pi;
while ph(1) > -90,  ph = ph - 360; end
while ph(1) < -270, ph = ph + 360; end
end

function r_sorted = sort_roots_prev(r_cur, k, rl_pts)
if k == 1
    r_sorted = sort(r_cur, 'ComparisonMethod', 'real').';
else
    prev = rl_pts(k-1, :);
    r_sorted = zeros(1, numel(r_cur));
    used = false(1, numel(r_cur));
    for i = 1:numel(prev)
        d = abs(r_cur - prev(i));
        d(used) = inf;
        [~, idx] = min(d);
        r_sorted(i) = r_cur(idx);
        used(idx) = true;
    end
end
end

function y = lsim_tf(num, den, u, t)
% Controllable canonical state-space integration via RK4 (pure base MATLAB)
d0  = den(1);
den = den / d0;
num = num / d0;
n = numel(den) - 1;
m = numel(num) - 1;
num_pad = [zeros(1, n - m), num];
D = num_pad(1);
C = fliplr(num_pad(2:end) - D * den(2:end));

A = [zeros(n-1, 1), eye(n-1); -fliplr(den(2:end))];
B = [zeros(n-1, 1); 1.0];

x = zeros(n, 1);
y = zeros(size(t));
for k = 1:numel(t)-1
    dt = t(k+1) - t(k);
    uk = u(k); um = 0.5*(u(k)+u(k+1)); un = u(k+1);
    y(k) = C * x + D * uk;
    k1 = A*x + B*uk;
    k2 = A*(x + 0.5*dt*k1) + B*um;
    k3 = A*(x + 0.5*dt*k2) + B*um;
    k4 = A*(x + dt*k3) + B*un;
    x  = x + (dt/6)*(k1 + 2*k2 + 2*k3 + k4);
end
y(end) = C * x + D * u(end);
end
