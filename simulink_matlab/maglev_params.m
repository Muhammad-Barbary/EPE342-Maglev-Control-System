function p = maglev_params(preset)
%MAGLEV_PARAMS Calibrated physical plant & Arduino firmware parameters
%   p = maglev_params(preset)
%   Presets:
%     'best_3'      - Best stable hover from best_3.png (Kp=70, Ki=0, Kd=4.0, FF=8.8, CS=0.43, SP=80)
%     'best_2'      - From Best_2.png (Kp=70, Ki=0, Kd=3.5, FF=8.8, CS=0.43, SP=80)
%     'stable_ball' - From stable ball.png (Kp=40, Ki=0, Kd=3.0, FF=8.8, CS=0.45, SP=80)
%     'best_1'      - From best.png (Kp=31, Ki=0, Kd=3.5, FF=8.8, CS=0.43, SP=80)
%     'best_3_pid'  - best_3 + gentle integral action (Ki=2.0) for zero steady-state error
%     'ino_default' - Hardcoded defaults in Maglev_Original_Stable_Diagnostic.ino
%
%   Also pushes all variables to the base workspace if called with no output.

if nargin < 1 || isempty(preset)
    preset = 'best_3';
end

p = struct();
p.preset = preset;

%% ==================== 1. Hardware & Timing Constants ====================
p.V_SUPPLY     = 24.0;            % Coil power supply (V)
p.R_coil       = 50.0;            % Coil DC resistance (Ohm) from .ino header
p.I_max        = p.V_SUPPLY / p.R_coil; % 0.48 A max coil current
p.ADC_TO_VOLTS = 5.0 / 1023.0;    % 10-bit Arduino Uno ADC (V/count)
p.PWM_TOP      = 511.0;           % Timer1 Mode 14 Fast PWM (31.25 kHz)
p.TS           = 0.001;           % 1 kHz discrete control loop (s)
p.MAGNET_DIR   = 1.0;             % MAGNET_INCREASES_ADC = true (+1)

% Hall sensor calibration (5-point LUT from .ino)
p.adcNoMagnet  = 509.0;           % Quiescent SS49E reading (counts)
p.coilLutFrac  = [0.0, 0.25, 0.50, 0.75, 1.0];
p.coilLut      = [0.0, 27.7, 57.6, 87.9, 112.1]; % Counts at 0/25/50/75/100% duty

%% ==================== 2. Calibrated Physical Plant ======================
% Equilibrium air gap x0 = 2.0 cm (0.020 m), positive x = downward (away from coil)
p.g            = 9.81;            % Gravity (m/s^2)
p.m_mag        = 0.020;           % Levitated permanent magnet mass (kg) [adjustable]
p.b_air        = 0.045;           % Eddy-current + viscous air damping (N*s/m) [fitted to a86->81.5 step]
p.x0           = 0.020;           % Target equilibrium air gap (m) = 2.0 cm
p.p_force      = 2.0;             % Near-field solenoid force exponent: F ~ 1/(x + d_coil)^p
p.n_hall       = 2.0;             % Near-field magnet Hall exponent: P ~ 1/(x + d_hall)^n
p.d_coil       = 0.068;           % Effective coil pole offset (m) -> r_c = 88 mm (w_u = 2.38 Hz)
p.d_hall       = 0.090;           % Effective Hall dipole offset (m) -> r_h = 110 mm (Kp_min = 30.1 V/V)
p.x_min        = 0.002;           % Upper mechanical stop (magnet touches sensor) (m)
p.x_max        = 0.080;           % Lower mechanical stop (dropped onto table) (m)

% Hall sensor law: P_mag(x) = P0_cal * ((x0 + d_hall) / (x + d_hall))^n_hall
p.P0_cal       = 80.0;            % Magnet-only Hall delta at x = x0 (counts)

% Force law fitted directly to hardware step (a86->81.5) & push recovery logs:
%   F_em(x,i)   = K_f    * i / (x + d_coil)^p_force
%   F_core(x)   = K_core /     (x + d_coil)^p_force
p.U0_eq        = 8.95;            % Equilibrium coil voltage at P = 80.0 (V)
p.I0_eq        = p.U0_eq / p.R_coil;
p.f_core_frac  = 0.05;            % Passive iron-core attraction fraction at x0
p.K_core       = p.f_core_frac * (p.m_mag * p.g) * (p.x0 + p.d_coil)^p.p_force;
p.K_f          = (1.0 - p.f_core_frac) * (p.m_mag * p.g) * (p.x0 + p.d_coil)^p.p_force / p.I0_eq;

% True physical coil dynamics (asymmetric rise/fall from measured tauRise/tauFall)
% From screenshots: coilAlphaRise = 0.070..0.075, coilAlphaFall = 0.075
p.tau_coil_rise = -p.TS / log(1.0 - 0.075); % ~12.8 ms (L_eff ~ 0.64 H)
p.tau_coil_fall = -p.TS / log(1.0 - 0.075); % ~12.8 ms

% True physical coil-to-Hall coupling in presence of magnet at ~2 cm
p.coilScale_true = 0.43;

% Sensor noise & quantization (readHallMid2Sum * 0.5 -> 0.5 count resolution)
p.adc_quant_step = 0.5;
p.noise_std_cnt  = 0.30;          % Realistic SS49E + 31.25 kHz synced ADC RMS noise (counts)
p.noise_seed     = 42;
p.enable_noise   = 1.0;           % Set 0.0 for noiseless deterministic runs

% Initial mechanical & electrical state (magnet released gently near x0)
p.x_init         = 0.0205;        % Slight initial offset (20.5 mm)
p.v_init         = 0.0;           % Initial vertical velocity (m/s)
p.i_init         = p.I0_eq;       % Coil pre-energized at hover current (released from hand)
p.I_term_init    = 0.0;           % Initial PID integrator output (V)

%% ==================== 3. Disturbance & Test Inputs ======================
p.sp_step_time   = 1.0;           % Time of setpoint step (s)
p.sp_step_delta  = 0.0;           % Delta SP in counts (0 = no step)
p.dist_time      = 1.5;           % External force disturbance start time (s)
p.dist_dur       = 0.020;         % Pulse duration (s)
p.dist_force     = 0.0;           % Disturbance force (N, +downward, 0 = none)
p.manualOff      = 0.0;           % 0 = Armed/Run, 1 = Manual OFF ('o')

%% ==================== 4. Arduino CFG2 Controller Parameters =============
% Default base: best_3.png
p.Kp                  = 70.0;
p.Ki                  = 0.0;
p.Kd                  = 4.00;
p.vFeedforward        = 8.8;
p.coilScale           = 0.43;
p.setpointCounts      = 80.0;

p.TAU_F_ms            = 16.0;
p.D_OUT_LIMIT         = 9.0;
p.INTEGRAL_LIMIT      = 4.0;

p.coilAlphaRise       = 0.075;
p.coilAlphaFall       = 0.075;

p.POS_OFF_LOW         = 8.0;
p.POS_ON_LOW          = 55.0;
p.POS_OFF_HIGH_MARGIN = 35.0;
p.POS_ON_HIGH_MARGIN  = 25.0;
p.TRIP_TICKS          = 2;
p.TRIP_TICKS_LOW_SAFE = 150;
p.SPIKE_THRESH        = 15.0;

switch lower(preset)
    case 'best_3'
        % Already set above
    case 'best_3_ki1'
        p.Kp = 70.0; p.Ki = 1.0; p.Kd = 4.00; p.vFeedforward = 8.8;
        p.coilScale = 0.43; p.setpointCounts = 81.5;
        p.coilAlphaRise = 0.075; p.coilAlphaFall = 0.075;
    case 'best_2'
        p.Kp = 70.0; p.Ki = 0.0; p.Kd = 3.50; p.vFeedforward = 8.8;
        p.coilScale = 0.43; p.coilAlphaRise = 0.070; p.coilAlphaFall = 0.075;
    case 'stable_ball'
        p.Kp = 40.0; p.Ki = 0.0; p.Kd = 3.00; p.vFeedforward = 8.8;
        p.coilScale = 0.45; p.coilAlphaRise = 0.070; p.coilAlphaFall = 0.075;
    case 'best_1'
        p.Kp = 31.0; p.Ki = 0.0; p.Kd = 3.50; p.vFeedforward = 8.8;
        p.coilScale = 0.43; p.coilAlphaRise = 0.070; p.coilAlphaFall = 0.075;
    case 'best_3_pid'
        p.Kp = 70.0; p.Ki = 2.0; p.Kd = 4.00; p.vFeedforward = 8.8;
        p.coilScale = 0.43; p.coilAlphaRise = 0.075; p.coilAlphaFall = 0.075;
    case 'ino_default'
        p.Kp = 35.0; p.Ki = 0.0; p.Kd = 3.00; p.vFeedforward = 7.5;
        p.coilScale = 0.72; p.setpointCounts = 71.0;
        p.TAU_F_ms = 1000.0 / 60.0;
        p.coilAlphaRise = 0.06; p.coilAlphaFall = 0.08;
        p.POS_ON_LOW = 45.0; p.POS_OFF_HIGH_MARGIN = 45.0;
    otherwise
        error('Unknown preset: %s', preset);
end

p.TAU_F       = p.TAU_F_ms * 1e-3;
p.DERIV_ALPHA = p.TS / (p.TAU_F + p.TS);
p.D_filt_init = -p.Kd * p.P0_cal * p.ADC_TO_VOLTS; % Bumpless derivative filter IC

% Simulation stop time
p.T_sim = 2.5;

% Push struct 'p' and key scalars to base workspace if called as script/no output
if nargout == 0
    assignin('base', 'p', p);
end
end
