function validate_maglev_model()
%VALIDATE_MAGLEV_MODEL Runs a 4-part verification suite on Maglev_PID_Simulink.slx
%   1. Steady-state equilibrium match against all 4 real hardware screenshots
%   2. Setpoint step & external force disturbance rejection (PD vs PID)
%   3. Coil-scale mismatch (CS=0.43 vs CS=0.72) positive-feedback instability
%   4. Analytical linearized Bode & stability margins (pure MATLAB, no toolboxes needed)

scriptDir = fileparts(mfilename('fullpath'));
modelName = 'Maglev_PID_Simulink';
plotDir   = fullfile(scriptDir, 'validation_plots');
if ~exist(plotDir, 'dir'), mkdir(plotDir); end

if ~bdIsLoaded(modelName)
    load_system(fullfile(scriptDir, [modelName '.slx']));
end

%% ==================== TEST 1: HARDWARE EQUILIBRIUM MATCH ================
fprintf('\n================ TEST 1: HARDWARE EQUILIBRIUM MATCH ================\n');
cases = {
    'best_1',      'best.png',        92.5, -12.5, 6.91, 13.7;
    'stable_ball', 'stable ball.png', 87.5,  -7.5, 7.33, 15.6;
    'best_2',      'Best_2.png',      81.0,  -1.0, 8.46, 17.1;
    'best_3',      'best_3.png',      81.3,  -1.3, 8.36, 16.9;
};

fprintf('%-12s | %-15s | %7s %7s | %7s %7s | %6s %6s | %6s\n', ...
    'Preset', 'Screenshot', 'P_hw', 'P_sim', 'U_hw(V)', 'U_sim', 'C_hw', 'C_sim', 'x(mm)');
fprintf('%s\n', repmat('-', 1, 90));

best3_log = [];
for k = 1:size(cases, 1)
    preset = cases{k, 1};
    p = maglev_params(preset);
    p.T_sim = 2.0;
    p.enable_noise = 1.0;
    assignin('base', 'p', p);
    out = sim(modelName, 'ReturnWorkspaceOutputs', 'on');
    logData = out.get('sim_log');

    % Average over last 0.8 s (steady-state hover)
    idx = logData(:, 1) >= 1.2;
    P_sim = mean(logData(idx, 2));
    SP_s  = mean(logData(idx, 3));
    C_sim = mean(logData(idx, 5));
    U_sim = mean(logData(idx, 6));
    x_sim = mean(logData(idx, 10));
    st_ok = all(logData(idx, 9) == 0);

    fprintf('%-12s | %-15s | %7.2f %7.2f | %7.2f %7.2f | %6.1f %6.1f | %6.2f  [%s]\n', ...
        preset, cases{k,2}, cases{k,3}, P_sim, cases{k,5}, U_sim, cases{k,6}, C_sim, x_sim, ...
        ternary(st_ok, 'STABLE ON', 'TRIPPED'));

    if strcmp(preset, 'best_3')
        best3_log = logData;
    end
end

% Plot Figure 1: GUI-style scope of best_3
fig1 = figure('Visible', 'off', 'Color', [0.08 0.095 0.12], 'Position', [100 100 1050 620]);
t = best3_log(:,1);
P = best3_log(:,2); SP = best3_log(:,3); R = best3_log(:,4); C = best3_log(:,5);
U = best3_log(:,6); D  = best3_log(:,7);

ax1 = subplot(2,1,1);
set(ax1, 'Color', [0.08 0.095 0.12], 'XColor', [0.7 0.75 0.8], 'YColor', [0.7 0.75 0.8], 'GridColor', [0.22 0.26 0.32]);
hold on; grid on;
plot(t, R,  'Color', [0.79 0.52 0.29], 'LineWidth', 1.1, 'DisplayName', 'R (rawDelta)');
plot(t, C,  'Color', [0.62 0.49 0.85], 'LineWidth', 1.1, 'DisplayName', 'C (coilEst)');
plot(t, SP, '--', 'Color', [0.90 0.75 0.48], 'LineWidth', 1.3, 'DisplayName', 'SP (80.0)');
plot(t, P,  'Color', [0.31 0.76 0.97], 'LineWidth', 1.8, 'DisplayName', 'P (pos)');
ylim([0 140]); ylabel('ADC Counts');
title('Simulink Scope — Preset: best\_3 (Kp=70, Ki=0, Kd=4.0, FF=8.8V, CS=0.43, SP=80)', 'Color', 'w', 'FontSize', 11);
lg1 = legend('Location', 'northeast', 'Orientation', 'horizontal');
set(lg1, 'Color', [0.12 0.14 0.18], 'TextColor', 'w', 'EdgeColor', [0.3 0.35 0.4]);

ax2 = subplot(2,1,2);
set(ax2, 'Color', [0.08 0.095 0.12], 'XColor', [0.7 0.75 0.8], 'YColor', [0.7 0.75 0.8], 'GridColor', [0.22 0.26 0.32]);
hold on; grid on;
plot(t, U, 'Color', [0.40 0.73 0.42], 'LineWidth', 1.6, 'DisplayName', 'U (0..24V)');
plot(t, D + 12.0, 'Color', [0.94 0.33 0.31], 'LineWidth', 1.2, 'DisplayName', 'D (offset +12V, GUI scale)');
ylim([0 24]); yticks(0:6:24);
xlabel('Time (s)'); ylabel('Voltage (V)');
lg2 = legend('Location', 'northeast', 'Orientation', 'horizontal');
set(lg2, 'Color', [0.12 0.14 0.18], 'TextColor', 'w', 'EdgeColor', [0.3 0.35 0.4]);
exportgraphics(fig1, fullfile(plotDir, 'fig1_hardware_match.png'), 'Resolution', 150);
close(fig1);

%% ==================== TEST 2: STEP & DISTURBANCE (PD vs PID) ============
fprintf('\n================ TEST 2: STEP & DISTURBANCE REJECTION ================\n');
p_pd = maglev_params('best_3');
p_pd.T_sim = 2.6; p_pd.enable_noise = 0.0;
p_pd.sp_step_time = 0.8; p_pd.sp_step_delta = 6.0;
p_pd.dist_time = 1.6; p_pd.dist_dur = 0.025; p_pd.dist_force = 0.04; % 40 mN downward tap (~20% mg)
assignin('base', 'p', p_pd);
log_pd = sim(modelName, 'ReturnWorkspaceOutputs', 'on').get('sim_log');

p_pid = p_pd;
p_pid.Ki = 4.0;
assignin('base', 'p', p_pid);
log_pid = sim(modelName, 'ReturnWorkspaceOutputs', 'on').get('sim_log');

idx_ss = log_pd(:,1) > 1.3 & log_pd(:,1) < 1.55;
fprintf('After +6 count SP step (SP=86): PD P_ss=%.2f (err=%.2f) | PID (Ki=4) P_ss=%.2f (err=%.2f)\n', ...
    mean(log_pd(idx_ss,2)), 86 - mean(log_pd(idx_ss,2)), ...
    mean(log_pid(idx_ss,2)), 86 - mean(log_pid(idx_ss,2)));

fig2 = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 1050 680]);
subplot(3,1,1); hold on; grid on;
plot(log_pd(:,1),  log_pd(:,3),  'k--', 'LineWidth', 1.2, 'DisplayName', 'Setpoint SP');
plot(log_pd(:,1),  log_pd(:,2),  'b-',  'LineWidth', 1.5, 'DisplayName', 'PD (Ki=0)');
plot(log_pid(:,1), log_pid(:,2), 'r-',  'LineWidth', 1.5, 'DisplayName', 'PID (Ki=4.0)');
ylabel('Position P (counts)'); title('Setpoint Step (+6 cnt @ 0.8s) & Downward Impulse (+40 mN @ 1.6s)');
legend('Location', 'best');

subplot(3,1,2); hold on; grid on;
plot(log_pd(:,1),  log_pd(:,10), 'b-', 'LineWidth', 1.5, 'DisplayName', 'PD Air Gap');
plot(log_pid(:,1), log_pid(:,10), 'r-', 'LineWidth', 1.5, 'DisplayName', 'PID Air Gap');
ylabel('Air Gap x (mm)'); legend('Location', 'best');

subplot(3,1,3); hold on; grid on;
plot(log_pd(:,1),  log_pd(:,6), 'b-',  'LineWidth', 1.4, 'DisplayName', 'U (PD)');
plot(log_pid(:,1), log_pid(:,6), 'r-', 'LineWidth', 1.4, 'DisplayName', 'U (PID)');
plot(log_pid(:,1), log_pid(:,8), 'g-', 'LineWidth', 1.2, 'DisplayName', 'I-term (PID)');
xlabel('Time (s)'); ylabel('Voltage (V)'); legend('Location', 'best');
exportgraphics(fig2, fullfile(plotDir, 'fig2_step_and_disturbance.png'), 'Resolution', 150);
close(fig2);

%% ==================== TEST 3: COIL-SCALE MISMATCH INSTABILITY ===========
fprintf('\n================ TEST 3: COIL-SCALE MISMATCH TEST ================\n');
p_ok = maglev_params('best_3');
p_ok.T_sim = 1.5; p_ok.enable_noise = 1.0; p_ok.coilScale = 0.43;
assignin('base', 'p', p_ok);
log_ok = sim(modelName, 'ReturnWorkspaceOutputs', 'on').get('sim_log');

p_bad = p_ok;
p_bad.coilScale = 0.72; % Over-subtracting coil -> positive feedback loop!
assignin('base', 'p', p_bad);
log_bad = sim(modelName, 'ReturnWorkspaceOutputs', 'on').get('sim_log');

fprintf('CS=0.43 (matched):       std(P)=%.2f cnt, max|D|=%.2f V, tripped=%d\n', ...
    std(log_ok(500:end,2)), max(abs(log_ok(500:end,7))), any(log_ok(200:end,9) ~= 0));
fprintf('CS=0.72 (over-subtract): std(P)=%.2f cnt, max|D|=%.2f V, tripped=%d\n', ...
    std(log_bad(500:end,2)), max(abs(log_bad(500:end,7))), any(log_bad(200:end,9) ~= 0));

fig3 = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 1050 540]);
subplot(2,1,1); hold on; grid on;
plot(log_ok(:,1),  log_ok(:,2),  'b-', 'LineWidth', 1.4, 'DisplayName', 'CS = 0.43 (Matched)');
plot(log_bad(:,1), log_bad(:,2), 'r-', 'LineWidth', 1.2, 'DisplayName', 'CS = 0.72 (Over-subtracted)');
ylabel('Position P (counts)'); title('Effect of coilScale Mismatch (True Coupling = 0.43)');
legend('Location', 'best');

subplot(2,1,2); hold on; grid on;
plot(log_ok(:,1),  log_ok(:,7),  'b-', 'LineWidth', 1.3, 'DisplayName', 'D-term (CS = 0.43)');
plot(log_bad(:,1), log_bad(:,7), 'r-', 'LineWidth', 1.1, 'DisplayName', 'D-term (CS = 0.72)');
xlabel('Time (s)'); ylabel('Derivative Output D (V)'); legend('Location', 'best');
exportgraphics(fig3, fullfile(plotDir, 'fig3_coilscale_mismatch.png'), 'Resolution', 150);
close(fig3);

%% ==================== TEST 4: LINEARIZED BODE & STABILITY MARGINS =======
fprintf('\n================ TEST 4: LINEARIZED ANALYSIS (best_3) ================\n');
p = maglev_params('best_3');
rc0 = p.x0 + p.d_coil;
rh0 = p.x0 + p.d_hall;
kx  = p.p_force * p.m_mag * p.g / rc0;        % Negative stiffness magnitude (N/m)
ki_f = p.K_f / (rc0^p.p_force);               % Force-per-amp gain (N/A)
ks  = p.n_hall * p.P0_cal / rh0;              % Hall sensitivity |dP/dx| (counts/m)
wu  = sqrt(kx / p.m_mag);                     % Open-loop unstable pole (rad/s)

fprintf('Linearized @ x0 = %.1f mm (P0 = %.1f counts, U0 = %.2f V):\n', p.x0*1e3, p.P0_cal, p.U0_eq);
fprintf('  Open-loop unstable pole : +%.2f rad/s (%.2f Hz)\n', wu, wu/(2*pi));
fprintf('  Hall sensitivity |dP/dx|: %.2f counts/mm (%.2f mV/mm)\n', ks/1e3, ks*p.ADC_TO_VOLTS);
fprintf('  Coil pole               : %.2f rad/s (%.2f Hz, tau=%.1f ms)\n', 1/p.tau_coil_rise, 1/(2*pi*p.tau_coil_rise), p.tau_coil_rise*1e3);
fprintf('  Static stability Kp_min : %.1f V/V (actual Kp = %.1f V/V)\n', (kx * p.R_coil) / (ks * p.ADC_TO_VOLTS * ki_f), p.Kp);

f_hz = logspace(-0.5, 2.3, 1200);
w    = 2*pi*f_hz;
s    = 1j * w;

% Open-loop L(s) = C(s) * G_coil(s) * G_mech_hall(s) * exp(-s * 1.5*TS)
C_s   = (p.Kp + p.Kd * s ./ (p.TAU_F * s + 1)) * p.ADC_TO_VOLTS;
Gc_s  = (1 / p.R_coil) ./ (p.tau_coil_rise * s + 1);
Gm_s  = (ks * ki_f) ./ (p.m_mag * s.^2 + p.b_air * s - kx);
Td_s  = exp(-s * 1.5 * p.TS); % ZOH (0.5 ms) + Median-3 (~1 ms) effective transport lag
L_s   = C_s .* Gc_s .* Gm_s .* Td_s;

mag_db = 20*log10(abs(L_s));
ph_deg = unwrap(angle(L_s)) * 180 / pi;
% Shift phase so DC starts near -180 deg (standard Nyquist convention for 1 RHP pole)
while ph_deg(1) > -90, ph_deg = ph_deg - 360; end
while ph_deg(1) < -270, ph_deg = ph_deg + 360; end

% Find gain crossover (0 dB)
[~, idx_gc] = min(abs(mag_db));
f_gc = f_hz(idx_gc);
pm   = ph_deg(idx_gc) + 180;
fprintf('  Gain crossover f_gc     : %.2f Hz | Phase Margin = %+.1f deg\n', f_gc, pm);

fig4 = figure('Visible', 'off', 'Color', 'w', 'Position', [100 100 950 560]);
subplot(2,1,1); semilogx(f_hz, mag_db, 'b-', 'LineWidth', 1.6); hold on; grid on;
yline(0, 'k--'); xline(f_gc, 'r:', sprintf('f_{gc}=%.1f Hz', f_gc));
ylabel('Magnitude (dB)'); title('Open-Loop Bode Plot L(j\omega) — Preset: best\_3 (Includes ZOH + Median-3 Delay)');
ylim([-40 30]);

subplot(2,1,2); semilogx(f_hz, ph_deg, 'b-', 'LineWidth', 1.6); hold on; grid on;
yline(-180, 'k--'); xline(f_gc, 'r:', sprintf('PM=%+.1f deg', pm));
xlabel('Frequency (Hz)'); ylabel('Phase (deg)');
exportgraphics(fig4, fullfile(plotDir, 'fig4_bode_margins.png'), 'Resolution', 150);
close(fig4);

% Restore default best_3 parameters and close cleanly
p = maglev_params('best_3');
assignin('base', 'p', p);
close_system(modelName, 0);
fprintf('\nAll 4 validation tests complete! Plots saved in:\n  %s\n', plotDir);
end

function out = ternary(cond, a, b)
if cond, out = a; else, out = b; end
end
