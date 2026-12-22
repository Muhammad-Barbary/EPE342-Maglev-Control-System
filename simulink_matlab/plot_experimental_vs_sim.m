function plot_experimental_vs_sim(logFilePath, preset, savePngPath)
%PLOT_EXPERIMENTAL_VS_SIM Overlays real Arduino hardware telemetry against
%   Maglev_Behavioral_PID.slx for experimental validation in the Technical Report.
%
%   Supports:
%     1. CSV files exported by "Export CSV" in adjust_PID.py (comma-delimited)
%     2. Tab-delimited .txt exports (e.g., push_expiremnt.txt, including CR-only line endings)
%     3. Raw Arduino IDE Serial Monitor .txt logs ("ON P=... E=... U=...")
%
%   Usage:
%     plot_experimental_vs_sim('a86toa81.5_expirement.csv', 'best_3_ki1')
%     plot_experimental_vs_sim('push_expiremnt.txt', 'best_3_ki1')

if nargin < 2 || isempty(preset), preset = 'best_3_ki1'; end
if nargin < 3, savePngPath = ''; end
if nargin < 1 || isempty(logFilePath) || ~exist(logFilePath, 'file')
    error('Provide a valid .csv or .txt hardware log file path.');
end

[t_hw, P_hw, SP_hw, U_hw] = loadHardwareLog(logFilePath);

% Detect if this is a setpoint step run or a push-recovery run
stepIdx = [];
if ~isempty(SP_hw)
    stepIdx = find(abs(SP_hw - SP_hw(1)) >= 0.5, 1, 'first');
end

p = maglev_params(preset);
p.dist_force = 0.0;

if ~isempty(stepIdx)
    % Zoom into a clean 4-second window around the setpoint step [-1.0s .. +3.0s]
    t_evt = t_hw(stepIdx);
    mask  = (t_hw >= t_evt - 1.0) & (t_hw <= t_evt + 3.0);
    t_hw  = t_hw(mask) - t_hw(find(mask, 1, 'first'));
    P_hw  = P_hw(mask);
    SP_hw = SP_hw(mask);
    U_hw  = U_hw(mask);

    newStepIdx = find(abs(SP_hw - SP_hw(1)) >= 0.5, 1, 'first');
    p.setpointCounts = SP_hw(1);
    p.sp_step_time   = t_hw(newStepIdx);
    p.sp_step_delta  = SP_hw(end) - SP_hw(1);

    % Initialize plant & PID integrator to pre-step steady state
    P_pre = mean(P_hw(1:max(1, newStepIdx-2)));
    U_pre = mean(U_hw(1:max(1, newStepIdx-2)));
    p.x_init      = (p.x0 + p.d_hall) * sqrt(p.P0_cal / max(P_pre, 10)) - p.d_hall;
    p.i_init      = U_pre / p.R_coil;
    p.I_term_init = U_pre - p.vFeedforward - p.Kp * (SP_hw(1) - P_pre) * p.ADC_TO_VOLTS;
    p.D_filt_init = -p.Kd * P_pre * p.ADC_TO_VOLTS;
    runLabel = sprintf('Setpoint Step (SP: %.1f \\rightarrow %.1f)', SP_hw(1), SP_hw(end));
else
    % Check if there's a large downward push (min P < SP - 10) -> align to release recovery!
    [P_min, idxMin] = min(P_hw);
    if ~isempty(SP_hw) && P_min < (SP_hw(1) - 10.0)
        % Find release onset (first point after P_min where P rises steadily past P_min + 5)
        relOff = find(P_hw(idxMin:end) >= P_min + 5.0, 1, 'first');
        idxRel = idxMin + relOff - 1;
        t_rel  = t_hw(idxRel);
        mask   = (t_hw >= t_rel) & (t_hw <= t_rel + 2.5);
        t_hw   = t_hw(mask) - t_rel;
        P_hw   = P_hw(mask);
        SP_hw  = SP_hw(mask);
        U_hw   = U_hw(mask);

        p.setpointCounts = SP_hw(1);
        p.sp_step_delta  = 0.0;
        p.x_init         = (p.x0 + p.d_hall) * sqrt(p.P0_cal / max(P_hw(1), 10)) - p.d_hall;
        p.i_init         = U_hw(1) / p.R_coil;
        p.I_term_init    = 0.05;
        p.D_filt_init    = -p.Kd * P_hw(1) * p.ADC_TO_VOLTS;
        runLabel = sprintf('External Push Disturbance Recovery (SP = %.1f)', SP_hw(1));
    else
        p.setpointCounts = median(SP_hw);
        p.sp_step_delta  = 0.0;
        p.x_init         = (p.x0 + p.d_hall) * sqrt(p.P0_cal / max(P_hw(1), 10)) - p.d_hall;
        p.i_init         = U_hw(1) / p.R_coil;
        p.D_filt_init    = -p.Kd * P_hw(1) * p.ADC_TO_VOLTS;
        runLabel = sprintf('Steady Hover Validation (SP = %.1f)', p.setpointCounts);
    end
end

p.T_sim = max(0.5, t_hw(end));
assignin('base', 'p', p);

scriptDir = fileparts(mfilename('fullpath'));
load_system(fullfile(scriptDir, 'Maglev_Behavioral_PID.slx'));
sim_out = sim('Maglev_Behavioral_PID', 'ReturnWorkspaceOutputs', 'on').get('beh_log');
close_system('Maglev_Behavioral_PID', 0);

% Compute error metrics
P_sim_i = interp1(sim_out(:,1), sim_out(:,3), t_hw, 'linear', 'extrap');
U_sim_i = interp1(sim_out(:,1), sim_out(:,4), t_hw, 'linear', 'extrap');
mae_P   = mean(abs(P_hw - P_sim_i));
rmse_P  = sqrt(mean((P_hw - P_sim_i).^2));
mae_U   = mean(abs(U_hw - U_sim_i));
rmse_U  = sqrt(mean((U_hw - U_sim_i).^2));

fprintf('\n=== Experimental vs. Simulink: %s (%s) ===\n', runLabel, preset);
fprintf('  Position P : MAE = %.2f counts | RMSE = %.2f counts\n', mae_P, rmse_P);
fprintf('  Voltage  U : MAE = %.2f V      | RMSE = %.2f V\n', mae_U, rmse_U);

vis = 'on';
if ~isempty(savePngPath), vis = 'off'; end
f = figure('Visible', vis, 'Position', [100 100 1040 600]);
try f.Theme = 'light'; catch, set(f, 'Color', 'w'); end

subplot(2,1,1); hold on; grid on;
if ~isempty(SP_hw)
    plot(t_hw, SP_hw, 'k:', 'LineWidth', 1.3, 'DisplayName', 'Setpoint SP');
end
plot(t_hw, P_hw, 'Color', [0.05 0.40 0.80], 'LineWidth', 1.6, 'DisplayName', 'Experimental (Arduino Hardware)');
plot(sim_out(:,1), sim_out(:,3), 'r--', 'LineWidth', 2.0, 'DisplayName', 'Simulink (Maglev\_Behavioral\_PID)');
ylabel('Position P (counts)');
title(sprintf('%s  |  P RMSE = %.2f cnt (MAE %.2f),  U RMSE = %.2f V', runLabel, rmse_P, mae_P, rmse_U));
legend('Location', 'best');

subplot(2,1,2); hold on; grid on;
plot(t_hw, U_hw, 'Color', [0.05 0.40 0.80], 'LineWidth', 1.5, 'DisplayName', 'Experimental U (V)');
plot(sim_out(:,1), sim_out(:,4), 'r--', 'LineWidth', 2.0, 'DisplayName', 'Simulink U (V)');
xlabel('Time (s)'); ylabel('Coil Voltage U (V)');
legend('Location', 'best');

if ~isempty(savePngPath)
    exportgraphics(f, savePngPath, 'Resolution', 200);
    close(f);
    fprintf('Saved overlay figure: %s\n', savePngPath);
end
end

function [t_hw, P_hw, SP_hw, U_hw] = loadHardwareLog(logFilePath)
txt = fileread(logFilePath);
txt = strrep(txt, sprintf('\r\n'), sprintf('\n'));
txt = strrep(txt, sprintf('\r'), sprintf('\n'));
lines = splitlines(txt);
lines = lines(~cellfun(@(s) isempty(strtrim(s)), lines));

firstLine = strtrim(lines{1});
if startsWith(firstLine, 't_s')
    % Delimited table (comma or tab)
    if contains(firstLine, sprintf('\t')), delim = sprintf('\t'); else, delim = ','; end
    hdr = strsplit(firstLine, delim);
    iT  = find(strcmp(hdr, 't_s'), 1);
    iSt = find(strcmp(hdr, 'state'), 1);
    iP  = find(strcmp(hdr, 'P'), 1);
    iSP = find(strcmp(hdr, 'SP'), 1);
    iU  = find(strcmp(hdr, 'U'), 1);
    t_hw = []; P_hw = []; SP_hw = []; U_hw = [];
    for k = 2:numel(lines)
        parts = strsplit(strtrim(lines{k}), delim);
        if numel(parts) < max([iT, iP, iU]), continue; end
        if ~isempty(iSt) && ~strcmp(parts{iSt}, 'ON'), continue; end
        t_hw(end+1,1)  = str2double(parts{iT});  %#ok<AGROW>
        P_hw(end+1,1)  = str2double(parts{iP});  %#ok<AGROW>
        U_hw(end+1,1)  = str2double(parts{iU});  %#ok<AGROW>
        if ~isempty(iSP), SP_hw(end+1,1) = str2double(parts{iSP}); end %#ok<AGROW>
    end
    t_hw = t_hw - t_hw(1);
else
    % Raw Arduino Serial Monitor "ON P=... E=... U=..."
    P_hw = []; U_hw = []; SP_hw = [];
    for k = 1:numel(lines)
        ln = strtrim(lines{k});
        if startsWith(ln, 'ON ')
            p_m = regexp(ln, 'P=(-?\d+\.?\d*)', 'tokens', 'once');
            e_m = regexp(ln, 'E=(-?\d+\.?\d*)', 'tokens', 'once');
            u_m = regexp(ln, 'U=(-?\d+\.?\d*)', 'tokens', 'once');
            if ~isempty(p_m) && ~isempty(u_m)
                pv = str2double(p_m{1});
                P_hw(end+1,1) = pv; %#ok<AGROW>
                U_hw(end+1,1) = str2double(u_m{1}); %#ok<AGROW>
                if ~isempty(e_m), SP_hw(end+1,1) = pv + str2double(e_m{1}); end %#ok<AGROW>
            end
        end
    end
    t_hw = (0:numel(P_hw)-1)' * 0.020;
end
assert(~isempty(P_hw), 'No valid ON telemetry samples found in %s', logFilePath);
end
