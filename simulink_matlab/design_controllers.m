function ctrl = design_controllers(p)
%DESIGN_CONTROLLERS Computes the linearized Maglev transfer function G(s)
%   and designs Lead, Lead-Lag, Hardware PD, and Tuned PID controllers.
%   Pure base MATLAB (requires no Control System Toolbox).

if nargin < 1
    p = maglev_params('best_3');
end

%% 1. Linearized Plant Transfer Function G(s) = dP_counts(s) / dU_volts(s)
rc0  = p.x0 + p.d_coil;
rh0  = p.x0 + p.d_hall;
kx   = p.p_force * p.m_mag * p.g / rc0;       % Negative stiffness magnitude (N/m)
ki_f = p.K_f / (rc0^p.p_force);               % Force-per-amp gain (N/A)
ks   = p.n_hall * p.P0_cal / rh0;             % Hall sensitivity |dP/dx| (counts/m)
tauc = p.tau_coil_rise;                       % Coil electrical time constant (s)

% G_mech(s) = (ks * ki_f) / (m*s^2 + b*s - kx)
% G_coil(s) = (1/R) / (tau_c*s + 1)
% G(s) = G_coil(s) * G_mech(s) = num / den  (counts / Volt)
K_dc_num = (ks * ki_f) / p.R_coil;
den_mech = [p.m_mag, p.b_air, -kx];
den_coil = [tauc, 1.0];
den_G    = conv(den_coil, den_mech);

% Normalize leading coefficient to 1 for clean display
ctrl.plant.num   = K_dc_num / den_G(1);
ctrl.plant.den   = den_G / den_G(1);
ctrl.plant.poles = roots(ctrl.plant.den);
ctrl.plant.zeros = [];
ctrl.plant.kx    = kx;
ctrl.plant.ki_f  = ki_f;
ctrl.plant.ks    = ks;
ctrl.plant.wu    = sqrt(kx / p.m_mag);
ctrl.plant.Kp_min = (kx * p.R_coil) / (ks * p.ADC_TO_VOLTS * ki_f);

%% 2. Controller Transfer Functions C(s) = dU_volts(s) / dE_counts(s)
s_adc = p.ADC_TO_VOLTS; % 5/1023 V/count

% (A) Lead Compensator: C_lead(s) = Kc * (s + z) / (s + p_pole)
%     Zero at z = 14 rad/s (cancels/leads near unstable pole), pole at p = 75 rad/s
z_lead = 14.0;
p_lead = 75.0;
Kc_lead = 320.0 * s_adc; % Equivalent DC gain Kp_dc = 320 * (14/75) = 59.7 V/V
ctrl.lead.num  = Kc_lead * [1.0, z_lead];
ctrl.lead.den  = [1.0, p_lead];
ctrl.lead.name = 'Lead Compensator';

% (B) Lead-Lag Compensator: C_ll(s) = C_lead(s) * (s + z_lag) / (s + p_lag)
%     Adds low-frequency gain (z_lag/p_lag = 10x) to slash steady-state error without hurting PM
z_lag = 2.0;
p_lag = 0.2;
ctrl.leadlag.num  = conv(ctrl.lead.num, [1.0, z_lag]);
ctrl.leadlag.den  = conv(ctrl.lead.den, [1.0, p_lag]);
ctrl.leadlag.name = 'Lead-Lag Compensator';

% (C) Hardware PD (Filtered Derivative, best_3.png: Kp=70, Kd=4.0, TAU_F=16ms)
%     C_pd(s) = s_adc * (Kp + Kd*s / (TAU_F*s + 1)) = s_adc * ((Kp*TAU_F + Kd)*s + Kp) / (TAU_F*s + 1)
ctrl.pd.num  = s_adc * [p.Kp * p.TAU_F + p.Kd, p.Kp];
ctrl.pd.den  = [p.TAU_F, 1.0];
ctrl.pd.name = 'PD (Hardware best_3)';

% (D) Tuned PID (Zero steady-state error: Kp=75, Ki=120, Kd=4.8, TAU_F=16ms)
%     C_pid(s) = s_adc * (Kp + Ki/s + Kd*s/(TAU_F*s + 1))
%              = s_adc * [ (Kp*TAU_F + Kd)*s^2 + (Kp + Ki*TAU_F)*s + Ki ] / [ TAU_F*s^2 + s ]
Kp_pid = 75.0; Ki_pid = 120.0; Kd_pid = 4.8; tf_pid = p.TAU_F;
ctrl.pid.num  = s_adc * [Kp_pid*tf_pid + Kd_pid, Kp_pid + Ki_pid*tf_pid, Ki_pid];
ctrl.pid.den  = [tf_pid, 1.0, 0.0];
ctrl.pid.Kp   = Kp_pid; ctrl.pid.Ki = Ki_pid; ctrl.pid.Kd = Kd_pid;
ctrl.pid.name = 'PID (Tuned, Ki=120)';
end
