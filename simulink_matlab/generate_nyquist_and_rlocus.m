function generate_nyquist_and_rlocus()
%GENERATE_NYQUIST_AND_RLOCUS Generates publication-ready Nyquist stability plot
%   (full + zoomed around -1+0j showing CCW encirclement for P=1 RHP pole)
%   and Compensated Root Locus (showing how PD/Lead zero pulls RHP pole into LHP).

scriptDir = fileparts(mfilename('fullpath'));
figDir    = fullfile(scriptDir, 'report_figures');
p         = maglev_params('best_3');
ctrl      = design_controllers(p);

%% ==================== FIGURE 8: NYQUIST STABILITY PLOT ==================
w = logspace(-1.2, 3.0, 4000);
s = 1j * w;

% Uncompensated (scaled by 1/Kp_min * 2 so comparable), Lead, PD, PID
G_jw   = polyval(ctrl.plant.num, s) ./ polyval(ctrl.plant.den, s);
L_un   = (p.Kp * p.ADC_TO_VOLTS) .* G_jw; % Pure P-only (Kp=70, no lead -> unstable!)
L_lead = (polyval(ctrl.lead.num, s) ./ polyval(ctrl.lead.den, s)) .* G_jw;
L_pd   = (polyval(ctrl.pd.num,   s) ./ polyval(ctrl.pd.den,   s)) .* G_jw;
L_pid  = (polyval(ctrl.pid.num,  s) ./ polyval(ctrl.pid.den,  s)) .* G_jw;

f8 = figure('Visible', 'off', 'Position', [80 80 1120 520]);
try f8.Theme = 'light'; catch, set(f8, 'Color', 'w'); end

% Left panel: Full Nyquist contour (positive & negative frequencies)
subplot(1,2,1); hold on; grid on; axis equal;
xline(0, 'k:', 'HandleVisibility', 'off'); yline(0, 'k:', 'HandleVisibility', 'off');
plot(-1, 0, 'rx', 'MarkerSize', 12, 'LineWidth', 2.5, 'DisplayName', 'Critical Point (-1, 0)');
plot(real(L_un),   imag(L_un),   '--', 'Color', [0.55 0.55 0.55], 'LineWidth', 1.5, 'DisplayName', 'P-Only (Kp=70, Unstable: N=0)');
plot(real(L_un),  -imag(L_un),   '--', 'Color', [0.55 0.55 0.55], 'LineWidth', 1.0, 'HandleVisibility', 'off');
plot(real(L_lead), imag(L_lead), 'Color', [0.00 0.45 0.78], 'LineWidth', 1.8, 'DisplayName', 'Lead Compensator (N=-1, Stable)');
plot(real(L_lead),-imag(L_lead), 'Color', [0.00 0.45 0.78], 'LineWidth', 1.0, 'HandleVisibility', 'off');
plot(real(L_pd),   imag(L_pd),   'Color', [0.10 0.58 0.20], 'LineWidth', 1.9, 'DisplayName', 'PD Hardware best\_3 (N=-1, Stable)');
plot(real(L_pd),  -imag(L_pd),   'Color', [0.10 0.58 0.20], 'LineWidth', 1.0, 'HandleVisibility', 'off');
xlim([-3.5 1.0]); ylim([-2.2 2.2]);
xlabel('Real Axis Re\{L(j\omega)\}'); ylabel('Imaginary Axis Im\{L(j\omega)\}');
title('(a) Nyquist Diagram (Full Contour, \omega > 0 solid, \omega < 0 thin)');
legend('Location', 'southwest', 'FontSize', 8);

% Right panel: Zoomed around (-1, 0) + Unit Circle
subplot(1,2,2); hold on; grid on; axis equal;
th = linspace(0, 2*pi, 300);
plot(cos(th), sin(th), 'k:', 'LineWidth', 1.0, 'DisplayName', 'Unit Circle |L|=1');
plot(-1, 0, 'rx', 'MarkerSize', 13, 'LineWidth', 2.5, 'DisplayName', 'Critical Point (-1, 0)');
plot(real(L_un),   imag(L_un),   '--', 'Color', [0.55 0.55 0.55], 'LineWidth', 1.6, 'DisplayName', 'P-Only (No encirclement)');
plot(real(L_lead), imag(L_lead), 'Color', [0.00 0.45 0.78], 'LineWidth', 2.0, 'DisplayName', 'Lead (PM = +28.8^\circ)');
plot(real(L_pd),   imag(L_pd),   'Color', [0.10 0.58 0.20], 'LineWidth', 2.0, 'DisplayName', 'PD best\_3 (PM = +23.6^\circ)');
plot(real(L_pid),  imag(L_pid),  'Color', [0.78 0.10 0.18], 'LineWidth', 1.8, 'DisplayName', 'PID Tuned (PM = +21.9^\circ)');
xlim([-2.2 0.3]); ylim([-1.2 1.2]);
xlabel('Real Axis Re\{L(j\omega)\}'); ylabel('Imaginary Axis Im\{L(j\omega)\}');
title('(b) Zoom Near (-1, 0): 1 CCW Encirclement (N = -1 \Rightarrow Z = P + N = 0)');
legend('Location', 'southwest', 'FontSize', 8);

sgtitle('Nyquist Stability Analysis (Open-Loop Plant Has P = 1 Unstable RHP Pole)', 'FontSize', 12, 'FontWeight', 'bold');
exportgraphics(f8, fullfile(figDir, 'fig8_nyquist_stability.png'), 'Resolution', 200);
close(f8);

%% ==================== FIGURE 9: COMPENSATED ROOT LOCUS ==================
% Root locus of K * [(TAU_F*Kp + Kd)*s + Kp]/(TAU_F*s + 1) * G(s) as gain K varies
f9 = figure('Visible', 'off', 'Position', [80 80 1040 500]);
try f9.Theme = 'light'; catch, set(f9, 'Color', 'w'); end

% Left: Uncompensated Root Locus (zoomed)
subplot(1,2,1); hold on; grid on;
xline(0, 'k--', 'LineWidth', 1.2, 'HandleVisibility', 'off');
yline(0, 'k--', 'LineWidth', 1.2, 'HandleVisibility', 'off');
K_un = [0, logspace(-2, 3.0, 1000)];
rl_un = traceRL(ctrl.plant.num, ctrl.plant.den, K_un);
plot(real(rl_un), imag(rl_un), 'LineWidth', 1.8, 'HandleVisibility', 'off');
ps_un = roots(ctrl.plant.den);
plot(real(ps_un), imag(ps_un), 'kx', 'MarkerSize', 11, 'LineWidth', 2.2, 'DisplayName', 'Open-Loop Poles');
xlim([-95 30]); ylim([-50 50]);
xlabel('Real Axis (\sigma, rad/s)'); ylabel('Imaginary Axis (j\omega, rad/s)');
title('(a) Uncompensated Root Locus (Always Unstable)');
legend('Location', 'northwest');

% Right: Compensated Root Locus with Hardware PD Zero at z = -Kp/(Kp*TAU_F + Kd) = -13.67 rad/s
subplot(1,2,2); hold on; grid on;
xline(0, 'k--', 'LineWidth', 1.2, 'HandleVisibility', 'off');
yline(0, 'k--', 'LineWidth', 1.2, 'HandleVisibility', 'off');
num_pd = conv(ctrl.pd.num, ctrl.plant.num);
den_pd = conv(ctrl.pd.den, ctrl.plant.den);
K_c = [0, logspace(-2, 1.5, 1200)];
rl_c = traceRL(num_pd, den_pd, K_c);
plot(real(rl_c), imag(rl_c), 'LineWidth', 1.8, 'HandleVisibility', 'off');
ps_c = roots(den_pd);
zs_c = roots(num_pd);
cl_nom = roots(poly_add(den_pd, num_pd)); % K = 1 (nominal best_3)
plot(real(ps_c),   imag(ps_c),   'kx', 'MarkerSize', 11, 'LineWidth', 2.2, 'DisplayName', 'Open-Loop Poles');
plot(real(zs_c),   imag(zs_c),   'bo', 'MarkerSize', 10, 'LineWidth', 2.2, 'DisplayName', 'PD Lead Zero (-13.7 rad/s)');
plot(real(cl_nom), imag(cl_nom), 'r*', 'MarkerSize', 12, 'LineWidth', 2.0, 'DisplayName', 'Closed-Loop Poles (best\_3, K=1)');
xlim([-95 25]); ylim([-50 50]);
xlabel('Real Axis (\sigma, rad/s)'); ylabel('Imaginary Axis (j\omega, rad/s)');
title('(b) Compensated Root Locus (PD Zero Pulls RHP Pole into LHP)');
legend('Location', 'northwest', 'FontSize', 8);

sgtitle('Root Locus Comparison: Uncompensated vs. Filtered-PD Compensated System', 'FontSize', 12, 'FontWeight', 'bold');
exportgraphics(f9, fullfile(figDir, 'fig9_compensated_root_locus.png'), 'Resolution', 200);
close(f9);

fprintf('Generated fig8_nyquist_stability.png and fig9_compensated_root_locus.png!\n');
end

function rl = traceRL(num, den, K_vec)
n = numel(den) - 1;
rl = zeros(numel(K_vec), n);
for k = 1:numel(K_vec)
    r = roots(poly_add(den, K_vec(k)*num));
    if k == 1
        rl(k,:) = sort(r, 'ComparisonMethod', 'real').';
    else
        prev = rl(k-1,:);
        used = false(1, n);
        for i = 1:n
            d = abs(r - prev(i)); d(used) = inf;
            [~, idx] = min(d);
            rl(k,i) = r(idx); used(idx) = true;
        end
    end
end
end

function c = poly_add(a, b)
na = numel(a); nb = numel(b);
n = max(na, nb);
c = [zeros(1, n-na), a] + [zeros(1, n-nb), b];
end
