%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Main Vehicle Simulation %
%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Defines parameters and inputs, runs the K_tv sweep, prints performance
% metrics, exports report plots, and saves Simcenter 3D Motion torque data.

clc;
close all;
clearvars;   % preferable to 'clear all' (preserves breakpoints & JIT cache)

projectRoot = fileparts(mfilename('fullpath'));
if isempty(projectRoot), projectRoot = pwd; end
addpath(genpath(projectRoot));

%% 1. Define parameters & simulation inputs
relax=false;
vehicle_param = set_vehicle_param(relax);
if ~isfield(vehicle_param, 'dT_max')
    vehicle_param.dT_max = 250; % [Nm] fallback if not yet in set_vehicle_param
end
inputs = set_inputs(vehicle_param);

%% 2. Configure & run K_tv sweep
K_tv_values = [0, 500, 2000, 3000, 4000]; % [Nm/(rad/s)]
target_K    = 3000;                       % selected gain for torque plot & Simcenter

vehicle_param.TV    = true;
vehicle_param.n_tyre_states = 8 * double(vehicle_param.relax);
vehicle_param.relax = false;              % toggle true for Section 2.2 check

n_cases  = numel(K_tv_values);
X_all    = cell(1, n_cases);
data_all = cell(1, n_cases);

for i = 1:n_cases
    vehicle_param.K_tv = K_tv_values(i);
    [X_all{i}, data_all{i}] = time_integration(vehicle_param, inputs);
end

%% 3. Post-process: plots, scorecard, and Simcenter export
compare_K_tv(X_all, data_all, K_tv_values, vehicle_param, inputs, target_K);
print_tv_scorecard(X_all, data_all, K_tv_values, vehicle_param.dT_max);
export_simcenter_torques(data_all, K_tv_values, target_K, inputs, vehicle_param, projectRoot);


%% ================= Local Helper Functions =================

function print_tv_scorecard(X_all, data_all, K_tv_values, dT_max)
    fprintf('\n%-8s | %-11s | %-12s | %-12s | %-10s | %-9s\n', ...
        'K_tv', 'RMS_r_err', 'Phi_end[deg]', 'Max_beta_r', 'Max_s_r', 'Sat[%]');
    fprintf('%s\n', repmat('-', 1, 75));

    for i = 1:numel(K_tv_values)
        X = X_all{i};
        d = data_all{i};

        rms_r_err  = rms(d(:, 34) - d(:, 25));                   % [rad/s]
        phi_end    = rad2deg(X(3, end));                         % [deg]
        max_beta_r = rad2deg(max(abs(d(:, 19:20)), [], 'all'));  % [deg]
        max_s_r    = max(abs(d(:, 15:16)), [], 'all');           % [-]
        dT_hist    = 0.5 * (d(:, 35) - d(:, 36));                % [Nm]
        sat_pct    = 100 * mean(abs(dT_hist) >= 0.99 * dT_max);  % [%]

        fprintf('%-8g | %-11.4f | %-12.2f | %-12.2f | %-10.4f | %-9.1f\n', ...
            K_tv_values(i), rms_r_err, phi_end, max_beta_r, max_s_r, sat_pct);
    end
end

function export_simcenter_torques(data_all, K_tv_values, target_K, inputs, vehicle_param, base_dir)
    idx_exp = find(K_tv_values == target_K, 1);
    if isempty(idx_exp)
        warning('target_K = %g not in K_tv_values; skipping Simcenter torque export.', target_K);
        return;
    end

    data_dir = fullfile(base_dir, 'data');
    if ~isfolder(data_dir)
        mkdir(data_dir);
    end

    if vehicle_param.relax
        relax_str = 'ON';
    else
        relax_str = 'OFF';
    end

    % Time vector [0 to 6 s] and rear wheel torques [Nm] padded at final sample
    d_exp = data_all{idx_exp};
    t_exp = inputs.time(:);                         % 6001x1 [sec]
    T_rr  = [d_exp(:, 35); d_exp(end, 35)];         % 6001x1 [N-m]
    T_rl  = [d_exp(:, 36); d_exp(end, 36)];         % 6001x1 [N-m]

    header = {'Time (sec)', 'Torque (N-m)'};

    file_rr = fullfile(data_dir, sprintf('Torque_RR_K%g_relax%s.xlsx', target_K, relax_str));
    file_rl = fullfile(data_dir, sprintf('Torque_RL_K%g_relax%s.xlsx', target_K, relax_str));

    % Remove old files first so 'Sheet1' is not left behind alongside 'Data'
    if isfile(file_rr), delete(file_rr); end
    if isfile(file_rl), delete(file_rl); end

    writecell([header; num2cell([t_exp, T_rr])], file_rr, 'Sheet', 'Data');
    writecell([header; num2cell([t_exp, T_rl])], file_rl, 'Sheet', 'Data');

    fprintf('Exported Simcenter Excel files:\n  %s\n  %s\n', file_rr, file_rl);

    r_ref = [d_exp(:, 34); d_exp(end, 34)];         % 6001x1 [rad/s]
    writetable(table(t_exp, r_ref, 'VariableNames', {'Time_s', 'r_ref_rad_s'}), ...
               fullfile(data_dir, sprintf('r_ref_%s.csv', sprintf('K%g_relax%s', target_K, relax_str))));
end