function build_behavioral_models()
%BUILD_BEHAVIORAL_MODELS Builds two clean, textbook Simulink models using standard blocks only:
%   1. Maglev_Behavioral_PID.slx        - Closed-loop behavioral plant with standard PID Controller block
%   2. Maglev_Controller_Comparison.slx - Side-by-side comparison of Lead, Lead-Lag, PD, and PID
%                                         feeding into one combined Scope (as requested by professor).

scriptDir = fileparts(mfilename('fullpath'));
p = maglev_params('best_3');
assignin('base', 'p', p);
ctrl = design_controllers(p);
assignin('base', 'ctrl', ctrl);

buildBehavioralPID(scriptDir);
buildComparisonModel(scriptDir);
end

%% ========================================================================
function buildBehavioralPID(scriptDir)
modelName = 'Maglev_Behavioral_PID';
modelPath = fullfile(scriptDir, [modelName '.slx']);

if bdIsLoaded(modelName), close_system(modelName, 0); end
if exist(modelPath, 'file'), delete(modelPath); end

new_system(modelName);
open_system(modelName);

set_param(modelName, ...
    'SolverType', 'Variable-step', ...
    'Solver', 'ode45', ...
    'MaxStep', '5e-4', ...
    'RelTol', '1e-6', ...
    'AbsTol', '1e-8', ...
    'StopTime', 'p.T_sim', ...
    'PreLoadFcn', 'if ~exist(''p'',''var''), p = maglev_params(''best_3''); end', ...
    'InitFcn',    'if ~exist(''p'',''var''), p = maglev_params(''best_3''); end');

% --- Reference Input (SP in counts) ---
add_block('simulink/Sources/Constant', [modelName '/SP_Nominal'], ...
    'Value', 'p.setpointCounts', 'Position', [30, 120, 90, 150]);
add_block('simulink/Sources/Step', [modelName '/SP_Step'], ...
    'Time', 'p.sp_step_time', 'Before', '0', 'After', 'p.sp_step_delta', ...
    'Position', [30, 180, 90, 210]);
add_block('simulink/Math Operations/Add', [modelName '/SP_Total'], ...
    'Inputs', '++', 'Position', [130, 130, 160, 180]);

% --- Error Scaling & Standard Simulink 2-DOF PID Controller (c=0: Derivative-on-Measurement) ---
add_block('simulink/Math Operations/Gain', [modelName '/SP_to_Volts'], ...
    'Gain', 'p.ADC_TO_VOLTS', 'Position', [200, 118, 265, 152]);
add_block('simulink/Math Operations/Gain', [modelName '/P_to_Volts'], ...
    'Gain', 'p.ADC_TO_VOLTS', 'Position', [200, 175, 265, 209]);

% Standard Simulink 2-DOF PID block with b=1, c=0 -> eliminates derivative kick on SP steps!
add_block('simulink/Continuous/PID Controller (2DOF)', [modelName '/PID_Controller'], ...
    'Controller', 'PID', ...
    'Form', 'Parallel', ...
    'P', 'p.Kp', ...
    'I', 'p.Ki', ...
    'D', 'p.Kd', ...
    'N', '1 / p.TAU_F', ...
    'b', '1', ...
    'c', '0', ...
    'InitialConditionForIntegrator', 'p.I_term_init', ...
    'InitialConditionForFilter', 'p.D_filt_init', ...
    'LimitOutput', 'on', ...
    'UpperSaturationLimit', 'p.V_SUPPLY - p.vFeedforward', ...
    'LowerSaturationLimit', '-p.vFeedforward', ...
    'AntiWindupMode', 'clamping', ...
    'BackgroundColor', 'lightBlue', ...
    'Position', [330, 125, 430, 195]);

% --- Feedforward Bias & 0..24V Supply Saturation ---
add_block('simulink/Sources/Constant', [modelName '/V_Feedforward'], ...
    'Value', 'p.vFeedforward', 'Position', [380, 60, 435, 90]);
add_block('simulink/Math Operations/Add', [modelName '/Add_FF'], ...
    'Inputs', '++', 'Position', [490, 125, 520, 170]);
add_block('simulink/Discontinuities/Saturation', [modelName '/Supply_0_24V'], ...
    'LowerLimit', '0', 'UpperLimit', 'p.V_SUPPLY', ...
    'Position', [555, 132, 595, 162]);

% --- Electromagnet Coil Dynamics: di/dt = (U/R - i) / tau_c (with i(0) = p.i_init) ---
coilSub = [modelName '/Electromagnet_Coil'];
add_block('simulink/Ports & Subsystems/Subsystem', coilSub, ...
    'BackgroundColor', 'orange', 'Position', [640, 120, 760, 175]);
clearSub(coilSub);
buildStandardCoil(coilSub);

% --- External Force Disturbance Pulse (N, +downward) ---
add_block('simulink/Sources/Step', [modelName '/Dist_Start'], ...
    'Time', 'p.dist_time', 'Before', '0', 'After', 'p.dist_force', ...
    'Position', [650, 35, 705, 65]);
add_block('simulink/Sources/Step', [modelName '/Dist_End'], ...
    'Time', 'p.dist_time + p.dist_dur', 'Before', '0', 'After', 'p.dist_force', ...
    'Position', [650, 80, 705, 110]);
add_block('simulink/Math Operations/Add', [modelName '/Force_Disturbance'], ...
    'Inputs', '+-', 'Position', [740, 45, 770, 95]);

% --- Nonlinear Behavioral Mechanical Plant (Standard Simulink Blocks Only) ---
plantSub = [modelName '/Maglev_Nonlinear_Plant'];
add_block('simulink/Ports & Subsystems/Subsystem', plantSub, ...
    'BackgroundColor', 'green', 'Position', [825, 115, 990, 200]);
clearSub(plantSub);
buildStandardNonlinearPlant(plantSub);

% --- SS49E Hall Sensor Subsystem (Standard Simulink Blocks Only) ---
hallSub = [modelName '/Hall_Sensor_SS49E'];
add_block('simulink/Ports & Subsystems/Subsystem', hallSub, ...
    'BackgroundColor', 'yellow', 'Position', [555, 255, 710, 320]);
clearSub(hallSub);
buildStandardHallSensor(hallSub);

% --- Scopes & Workspace Logging ---
add_block('simulink/Signal Routing/Mux', [modelName '/Mux_Pos'], ...
    'Inputs', '2', 'Position', [1060, 255, 1065, 315]);
add_block('simulink/Sinks/Scope', [modelName '/Scope_Position_vs_SP'], ...
    'Position', [1100, 270, 1135, 300]);

add_block('simulink/Math Operations/Gain', [modelName '/m_to_mm'], ...
    'Gain', '1000', 'Position', [1035, 142, 1075, 172]);
add_block('simulink/Sinks/Scope', [modelName '/Scope_AirGap_mm'], ...
    'Position', [1110, 142, 1145, 172]);

add_block('simulink/Sinks/Scope', [modelName '/Scope_Control_U'], ...
    'Position', [660, 195, 695, 225]);

add_block('simulink/Sources/Clock', [modelName '/Clock'], 'Position', [960, 355, 990, 385]);
add_block('simulink/Signal Routing/Mux', [modelName '/Mux_Log'], ...
    'Inputs', '6', 'Position', [1035, 350, 1040, 470]);
add_block('simulink/Sinks/To Workspace', [modelName '/Log_Behavioral'], ...
    'VariableName', 'beh_log', 'SaveFormat', 'Array', ...
    'SampleTime', '0.001', 'Position', [1080, 395, 1165, 425]);

% --- Wiring ---
add_line(modelName, 'SP_Nominal/1', 'SP_Total/1', 'autorouting', 'on');
add_line(modelName, 'SP_Step/1',    'SP_Total/2', 'autorouting', 'on');
add_line(modelName, 'SP_Total/1',   'SP_to_Volts/1', 'autorouting', 'on');
add_line(modelName, 'SP_to_Volts/1', 'PID_Controller/1', 'autorouting', 'on');
add_line(modelName, 'P_to_Volts/1',  'PID_Controller/2', 'autorouting', 'on');

add_line(modelName, 'V_Feedforward/1',  'Add_FF/1', 'autorouting', 'on');
add_line(modelName, 'PID_Controller/1', 'Add_FF/2', 'autorouting', 'on');
add_line(modelName, 'Add_FF/1',         'Supply_0_24V/1', 'autorouting', 'on');
add_line(modelName, 'Supply_0_24V/1',   'Electromagnet_Coil/1', 'autorouting', 'on');
add_line(modelName, 'Supply_0_24V/1',   'Scope_Control_U/1', 'autorouting', 'on');

add_line(modelName, 'Dist_Start/1', 'Force_Disturbance/1', 'autorouting', 'on');
add_line(modelName, 'Dist_End/1',   'Force_Disturbance/2', 'autorouting', 'on');

add_line(modelName, 'Electromagnet_Coil/1', 'Maglev_Nonlinear_Plant/1', 'autorouting', 'on');
add_line(modelName, 'Force_Disturbance/1',  'Maglev_Nonlinear_Plant/2', 'autorouting', 'on');

add_line(modelName, 'Maglev_Nonlinear_Plant/1', 'Hall_Sensor_SS49E/1', 'autorouting', 'on');
add_line(modelName, 'Hall_Sensor_SS49E/1',      'P_to_Volts/1', 'autorouting', 'on');

add_line(modelName, 'Maglev_Nonlinear_Plant/1', 'm_to_mm/1', 'autorouting', 'on');
add_line(modelName, 'm_to_mm/1', 'Scope_AirGap_mm/1', 'autorouting', 'on');

add_line(modelName, 'SP_Total/1',          'Mux_Pos/1', 'autorouting', 'on');
add_line(modelName, 'Hall_Sensor_SS49E/1', 'Mux_Pos/2', 'autorouting', 'on');
add_line(modelName, 'Mux_Pos/1',           'Scope_Position_vs_SP/1', 'autorouting', 'on');

% Log columns: [t, SP, P, U, x_mm, i_coil]
add_line(modelName, 'Clock/1',              'Mux_Log/1', 'autorouting', 'on');
add_line(modelName, 'SP_Total/1',           'Mux_Log/2', 'autorouting', 'on');
add_line(modelName, 'Hall_Sensor_SS49E/1',  'Mux_Log/3', 'autorouting', 'on');
add_line(modelName, 'Supply_0_24V/1',       'Mux_Log/4', 'autorouting', 'on');
add_line(modelName, 'm_to_mm/1',            'Mux_Log/5', 'autorouting', 'on');
add_line(modelName, 'Electromagnet_Coil/1', 'Mux_Log/6', 'autorouting', 'on');
add_line(modelName, 'Mux_Log/1',            'Log_Behavioral/1', 'autorouting', 'on');

Simulink.BlockDiagram.arrangeSystem(modelName);
save_system(modelName, modelPath);
close_system(modelName, 0);
fprintf('Built behavioral PID model: %s\n', modelPath);
end

%% ========================================================================
function buildStandardCoil(sub)
% Standard Simulink blocks implementing 1st-order RL coil with initial current p.i_init:
%   di/dt = (U/R_coil - i) / tau_coil_rise
add_block('simulink/Sources/In1', [sub '/U_volts'], 'Port', '1', 'Position', [30, 60, 60, 74]);
add_block('simulink/Sinks/Out1',  [sub '/i_coil'],  'Port', '1', 'Position', [420, 75, 450, 89]);

add_block('simulink/Math Operations/Gain', [sub '/Inv_R'], ...
    'Gain', '1 / p.R_coil', 'Position', [95, 52, 150, 82]);
add_block('simulink/Math Operations/Sum', [sub '/Sum_i'], ...
    'IconShape', 'round', 'Inputs', '|+-', 'Position', [185, 57, 205, 77]);
add_block('simulink/Math Operations/Gain', [sub '/Inv_Tau'], ...
    'Gain', '1 / p.tau_coil_rise', 'Position', [235, 52, 295, 82]);
add_block('simulink/Continuous/Integrator', [sub '/Coil_Int'], ...
    'InitialCondition', 'p.i_init', ...
    'LimitOutput', 'on', 'LowerSaturationLimit', '0', 'UpperSaturationLimit', 'p.I_max', ...
    'Position', [330, 52, 365, 82]);

add_line(sub, 'U_volts/1',  'Inv_R/1',    'autorouting', 'on');
add_line(sub, 'Inv_R/1',    'Sum_i/1',    'autorouting', 'on');
add_line(sub, 'Sum_i/1',    'Inv_Tau/1',  'autorouting', 'on');
add_line(sub, 'Inv_Tau/1',  'Coil_Int/1', 'autorouting', 'on');
add_line(sub, 'Coil_Int/1', 'Sum_i/2',    'autorouting', 'on');
add_line(sub, 'Coil_Int/1', 'i_coil/1',   'autorouting', 'on');
end

%% ========================================================================
function buildStandardNonlinearPlant(sub)
% Standard Simulink blocks implementing:
%   x_ddot = (m*g - (K_f*i + K_core)/(x + d_coil)^2 - b_air*v + F_dist) / m
add_block('simulink/Sources/In1',  [sub '/i_coil'], 'Port', '1', 'Position', [30, 80, 60, 94]);
add_block('simulink/Sources/In1',  [sub '/F_dist'], 'Port', '2', 'Position', [30, 200, 60, 214]);
add_block('simulink/Sinks/Out1',   [sub '/x_gap'],  'Port', '1', 'Position', [740, 125, 770, 139]);

% K_f * i + K_core
add_block('simulink/Math Operations/Gain', [sub '/Gain_Kf'], ...
    'Gain', 'p.K_f', 'Position', [100, 72, 150, 102]);
add_block('simulink/Sources/Constant', [sub '/Const_Kcore'], ...
    'Value', 'p.K_core', 'Position', [100, 125, 150, 155]);
add_block('simulink/Math Operations/Add', [sub '/Sum_K'], ...
    'Inputs', '++', 'Position', [185, 80, 215, 125]);

% (x + d_coil)^2
add_block('simulink/Sources/Constant', [sub '/Const_dcoil'], ...
    'Value', 'p.d_coil', 'Position', [100, 280, 150, 310]);
add_block('simulink/Math Operations/Add', [sub '/Sum_r'], ...
    'Inputs', '++', 'Position', [185, 255, 215, 295]);
add_block('simulink/Math Operations/Math Function', [sub '/Square_r'], ...
    'Operator', 'square', 'Position', [240, 260, 275, 290]);

% F_up = (K_f*i + K_core) / (x + d_coil)^2
add_block('simulink/Math Operations/Divide', [sub '/F_magnetic'], ...
    'Inputs', '*/', 'Position', [310, 95, 345, 140]);

% Gravity & Damping & Net Force Sum: F_net = m*g - F_up - b*v + F_dist
add_block('simulink/Sources/Constant', [sub '/Gravity_mg'], ...
    'Value', 'p.m_mag * p.g', 'Position', [310, 30, 365, 60]);
add_block('simulink/Math Operations/Gain', [sub '/Air_Damping'], ...
    'Gain', 'p.b_air', 'Position', [450, 210, 505, 240]);
add_block('simulink/Math Operations/Add', [sub '/Force_Balance'], ...
    'Inputs', '+--+', 'Position', [415, 85, 450, 175]);
add_block('simulink/Math Operations/Gain', [sub '/Inv_Mass'], ...
    'Gain', '1 / p.m_mag', 'Position', [485, 115, 535, 145]);

% Integrators for v and x (with physical stops x in [x_min, x_max])
add_block('simulink/Continuous/Integrator', [sub '/Vel_Integrator'], ...
    'InitialCondition', 'p.v_init', 'Position', [570, 115, 605, 145]);
add_block('simulink/Continuous/Integrator', [sub '/Pos_Integrator'], ...
    'InitialCondition', 'p.x_init', ...
    'LimitOutput', 'on', 'LowerSaturationLimit', 'p.x_min', 'UpperSaturationLimit', 'p.x_max', ...
    'Position', [650, 115, 685, 145]);

add_line(sub, 'i_coil/1',      'Gain_Kf/1',       'autorouting', 'on');
add_line(sub, 'Gain_Kf/1',     'Sum_K/1',         'autorouting', 'on');
add_line(sub, 'Const_Kcore/1', 'Sum_K/2',         'autorouting', 'on');
add_line(sub, 'Pos_Integrator/1', 'Sum_r/1',      'autorouting', 'on');
add_line(sub, 'Const_dcoil/1', 'Sum_r/2',         'autorouting', 'on');
add_line(sub, 'Sum_r/1',       'Square_r/1',      'autorouting', 'on');
add_line(sub, 'Sum_K/1',       'F_magnetic/1',    'autorouting', 'on');
add_line(sub, 'Square_r/1',    'F_magnetic/2',    'autorouting', 'on');

add_line(sub, 'Gravity_mg/1',  'Force_Balance/1', 'autorouting', 'on');
add_line(sub, 'F_magnetic/1',  'Force_Balance/2', 'autorouting', 'on');
add_line(sub, 'Air_Damping/1', 'Force_Balance/3', 'autorouting', 'on');
add_line(sub, 'F_dist/1',      'Force_Balance/4', 'autorouting', 'on');

add_line(sub, 'Force_Balance/1',  'Inv_Mass/1',       'autorouting', 'on');
add_line(sub, 'Inv_Mass/1',       'Vel_Integrator/1', 'autorouting', 'on');
add_line(sub, 'Vel_Integrator/1', 'Pos_Integrator/1', 'autorouting', 'on');
add_line(sub, 'Vel_Integrator/1', 'Air_Damping/1',    'autorouting', 'on');
add_line(sub, 'Pos_Integrator/1', 'x_gap/1',          'autorouting', 'on');
end

%% ========================================================================
function buildStandardHallSensor(sub)
% Standard Simulink blocks implementing:
%   P_counts = P0_cal * (x0 + d_hall)^2 / (x + d_hall)^2
add_block('simulink/Sources/In1',  [sub '/x_gap'],    'Port', '1', 'Position', [30, 60, 60, 74]);
add_block('simulink/Sinks/Out1',   [sub '/P_counts'], 'Port', '1', 'Position', [430, 75, 460, 89]);

add_block('simulink/Sources/Constant', [sub '/Const_dhall'], ...
    'Value', 'p.d_hall', 'Position', [30, 110, 85, 140]);
add_block('simulink/Math Operations/Add', [sub '/Add_dhall'], ...
    'Inputs', '++', 'Position', [120, 65, 150, 105]);
add_block('simulink/Math Operations/Math Function', [sub '/Square_rh'], ...
    'Operator', 'square', 'Position', [180, 70, 215, 100]);

add_block('simulink/Sources/Constant', [sub '/Const_Num'], ...
    'Value', 'p.P0_cal * (p.x0 + p.d_hall)^2', 'Position', [165, 15, 255, 45]);
add_block('simulink/Math Operations/Divide', [sub '/Div_Hall'], ...
    'Inputs', '*/', 'Position', [285, 55, 320, 100]);
add_block('simulink/Discontinuities/Saturation', [sub '/ADC_Range'], ...
    'LowerLimit', '0', 'UpperLimit', '514', 'Position', [355, 65, 395, 95]);

add_line(sub, 'x_gap/1',       'Add_dhall/1', 'autorouting', 'on');
add_line(sub, 'Const_dhall/1', 'Add_dhall/2', 'autorouting', 'on');
add_line(sub, 'Add_dhall/1',   'Square_rh/1', 'autorouting', 'on');
add_line(sub, 'Const_Num/1',   'Div_Hall/1',  'autorouting', 'on');
add_line(sub, 'Square_rh/1',   'Div_Hall/2',  'autorouting', 'on');
add_line(sub, 'Div_Hall/1',    'ADC_Range/1', 'autorouting', 'on');
add_line(sub, 'ADC_Range/1',   'P_counts/1',  'autorouting', 'on');
end

%% ========================================================================
function buildComparisonModel(scriptDir)
% Builds Maglev_Controller_Comparison.slx comparing:
%   1. Lead Compensator
%   2. Lead-Lag Compensator
%   3. PD Controller (Hardware best_3)
%   4. PID Controller (Tuned)
% all on the same linearized plant G(s) feeding ONE combined comparison Scope!

modelName = 'Maglev_Controller_Comparison';
modelPath = fullfile(scriptDir, [modelName '.slx']);

if bdIsLoaded(modelName), close_system(modelName, 0); end
if exist(modelPath, 'file'), delete(modelPath); end

new_system(modelName);
open_system(modelName);

set_param(modelName, ...
    'SolverType', 'Variable-step', ...
    'Solver', 'ode45', ...
    'MaxStep', '5e-4', ...
    'RelTol', '1e-6', ...
    'StopTime', '2.0', ...
    'PreLoadFcn', 'if ~exist(''p'',''var''), p = maglev_params(''best_3''); ctrl = design_controllers(p); end', ...
    'InitFcn',    'if ~exist(''p'',''var''), p = maglev_params(''best_3''); ctrl = design_controllers(p); end');

add_block('simulink/Sources/Step', [modelName '/Step_Ref'], ...
    'Time', '0.1', 'Before', '0', 'After', '1', ...
    'Position', [30, 210, 70, 240]);

names  = {'Lead', 'LeadLag', 'PD_Hardware', 'PID_Tuned'};
colors = {'cyan', 'yellow', 'lightBlue', 'green'};
nums   = {'ctrl.lead.num', 'ctrl.leadlag.num', 'ctrl.pd.num', 'ctrl.pid.num'};
dens   = {'ctrl.lead.den', 'ctrl.leadlag.den', 'ctrl.pd.den', 'ctrl.pid.den'};

add_block('simulink/Signal Routing/Mux', [modelName '/Mux_Compare'], ...
    'Inputs', '5', 'Position', [700, 140, 705, 340]);
add_block('simulink/Sinks/Scope', [modelName '/Combined_Comparison_Scope'], ...
    'Position', [760, 225, 800, 255]);

add_line(modelName, 'Step_Ref/1', 'Mux_Compare/1', 'autorouting', 'on');
add_line(modelName, 'Mux_Compare/1', 'Combined_Comparison_Scope/1', 'autorouting', 'on');

for k = 1:4
    y0 = 40 + (k-1)*125;
    nm = names{k};
    add_block('simulink/Math Operations/Sum', [modelName '/Sum_' nm], ...
        'IconShape', 'round', 'Inputs', '|+-', 'Position', [150, y0+15, 170, 35+y0]);
    add_block('simulink/Continuous/Transfer Fcn', [modelName '/Ctrl_' nm], ...
        'Numerator', nums{k}, 'Denominator', dens{k}, ...
        'BackgroundColor', colors{k}, ...
        'Position', [220, y0+5, 360, y0+45]);
    add_block('simulink/Continuous/Transfer Fcn', [modelName '/Plant_' nm], ...
        'Numerator', 'ctrl.plant.num', 'Denominator', 'ctrl.plant.den', ...
        'BackgroundColor', 'orange', ...
        'Position', [420, y0+5, 590, y0+45]);

    add_line(modelName, 'Step_Ref/1',           ['Sum_' nm '/1'],   'autorouting', 'on');
    add_line(modelName, ['Sum_' nm '/1'],       ['Ctrl_' nm '/1'],  'autorouting', 'on');
    add_line(modelName, ['Ctrl_' nm '/1'],      ['Plant_' nm '/1'], 'autorouting', 'on');
    add_line(modelName, ['Plant_' nm '/1'],     ['Sum_' nm '/2'],   'autorouting', 'on');
    add_line(modelName, ['Plant_' nm '/1'],     ['Mux_Compare/' num2str(k+1)], 'autorouting', 'on');
end

Simulink.BlockDiagram.arrangeSystem(modelName);
save_system(modelName, modelPath);
close_system(modelName, 0);
fprintf('Built controller comparison model: %s\n', modelPath);
end

function clearSub(sub)
lines = find_system(sub, 'SearchDepth', 1, 'FindAll', 'on', 'Type', 'line');
for k = 1:numel(lines), delete_line(lines(k)); end
blocks = find_system(sub, 'SearchDepth', 1, 'Type', 'block');
for k = 1:numel(blocks)
    if ~strcmp(blocks{k}, sub), delete_block(blocks{k}); end
end
end
