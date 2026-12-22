function run_all(mode)
%RUN_ALL Single-command launcher for the Maglev Control Project (MATLAB/Simulink).
%
%   Usage in MATLAB Command Window:
%     run_all              % Load params, build models if needed, generate all 5 report figures & CSV
%     run_all('open')      % Same as above + opens both Simulink models for interactive viewing
%     run_all('rebuild')   % Force-rebuilds both .slx models from scratch + regenerates all figures
%     run_all('all')       % Force-rebuilds, regenerates all figures, AND opens both Simulink models

if nargin < 1 || isempty(mode)
    mode = 'default';
end
mode = lower(strtrim(mode));

scriptDir = fileparts(mfilename('fullpath'));
addpath(scriptDir);

fprintf('====================================================================\n');
fprintf('  MAGLEV PID CONTROL PROJECT — ONE-COMMAND RUNNER\n');
fprintf('====================================================================\n');

% 1. Load calibrated parameters & controller designs into base workspace
p    = maglev_params('best_3');
ctrl = design_controllers(p);
assignin('base', 'p', p);
assignin('base', 'ctrl', ctrl);
fprintf('[1/3] Loaded parameters (preset: %s) and controller transfer functions.\n', p.preset);

% 2. Build behavioral Simulink models if missing or requested
m1 = fullfile(scriptDir, 'Maglev_Behavioral_PID.slx');
m2 = fullfile(scriptDir, 'Maglev_Controller_Comparison.slx');
needBuild = ~exist(m1, 'file') || ~exist(m2, 'file') || ismember(mode, {'rebuild', 'all'});

if needBuild
    fprintf('[2/3] Building behavioral Simulink models (.slx)...\n');
    build_behavioral_models();
else
    fprintf('[2/3] Using existing Simulink models (pass ''rebuild'' to regenerate).\n');
end

% 3. Run full classical control analysis (open-loop, Lead/Lead-Lag/PD/PID, Bode, disturbance, CSV)
fprintf('[3/3] Generating all 5 report figures & metrics table...\n');
run_professor_analysis();

% Optional: open Simulink diagrams interactively
if ismember(mode, {'open', 'all'})
    open_system(m1);
    open_system(m2);
    fprintf('Opened Maglev_Behavioral_PID.slx and Maglev_Controller_Comparison.slx.\n');
end

fprintf('\nDone! Workspace variables ready: ''p'' (plant/PID params), ''ctrl'' (transfer functions).\n');
fprintf('Report figures & CSV: %s\n', fullfile(scriptDir, 'report_figures'));
end
