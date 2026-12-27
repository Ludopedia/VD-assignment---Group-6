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
vehicle_param = set_vehicle_param();
if ~isfield(vehicle_param, 'dT_max')
    vehicle_param.dT_max = 250; % [Nm] fallback if not yet in set_vehicle_param
end
inputs = set_inputs(vehicle_param);

%% 2. Configure & run K_tv sweep
K_tv_values = [0, 500, 2000, 3000, 4000]; % [Nm/(rad/s)]
target_K    = 3000;                       % selected gain for torque plot & Simcenter

vehicle_param.TV    = true;
vehicle_param.relax = true;              % toggle true for Section 2.2 check

n_cases  = numel(K_tv_values);
X_all    = cell(1, n_cases);
data_all = cell(1, n_cases);

% for i = 1:n_cases
%     vehicle_param.K_tv = K_tv_values(i);
%     [X_all{i}, data_all{i}] = time_integration(vehicle_param, inputs);
% end
%% 2. Run with K_tv = 3000: without and with relaxation length
vehicle_param.TV   = true;
vehicle_param.K_tv = 3000;                % [Nm/(rad/s)]

vehicle_param.relax = false;
[X0, data0] = time_integration(vehicle_param, inputs);

vehicle_param.relax = true;
[X1, data1] = time_integration(vehicle_param, inputs);

% Time constants
tc = compute_time_constants(vehicle_param, inputs.V_ini);

%% 3. Post-process
compare_relaxation_tabs({X0, X1}, {data0, data1}, ...
                        {'\sigma = 0', '\sigma = 0.5 m'}, vehicle_param, inputs);

fprintf('\nWithout relaxation length:');
print_tv_scorecard({X0}, {data0}, vehicle_param.K_tv, vehicle_param.dT_max);
fprintf('\nWith relaxation length (sigma = %.1f m):', vehicle_param.sigma_x);
print_tv_scorecard({X1}, {data1}, vehicle_param.K_tv, vehicle_param.dT_max);

vehicle_param.relax = false;   % Simcenter export uses the Sec. 2.1 torques
export_simcenter_torques({data0}, vehicle_param.K_tv, vehicle_param.K_tv, ...
                         inputs, vehicle_param, projectRoot);
%% 3. Post-process: plots, scorecard, and Simcenter export
% compare_K_tv(X_all, data_all, K_tv_values, vehicle_param, inputs, target_K);
% print_tv_scorecard(X_all, data_all, K_tv_values, vehicle_param.dT_max);
% export_simcenter_torques(data_all, K_tv_values, target_K, inputs, vehicle_param, projectRoot);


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
    if ~isfolder(data_dir), mkdir(data_dir); end

    if vehicle_param.relax, relax_str = 'ON'; else, relax_str = 'OFF'; end
    tag = sprintf('K%g_relax%s', target_K, relax_str);

    d_exp = data_all{idx_exp};
    t_exp = inputs.time(:);
    T_rr  = [d_exp(:, 35); d_exp(end, 35)];
    T_rl  = [d_exp(:, 36); d_exp(end, 36)];

    T_table = table(t_exp, T_rr, T_rl, 'VariableNames', {'Time_s', 'T_rr_Nm', 'T_rl_Nm'});
    writetable(T_table, fullfile(data_dir, sprintf('torque_profile_%s.xlsx', tag)));
    writetable(T_table, fullfile(data_dir, sprintf('torque_profile_%s.csv',  tag)));

    writetable(table(t_exp, T_rr, 'VariableNames', {'Time_s', 'T_rr_Nm'}), ...
               fullfile(data_dir, sprintf('T_rr_%s.csv', tag)));
    writetable(table(t_exp, T_rl, 'VariableNames', {'Time_s', 'T_rl_Nm'}), ...
               fullfile(data_dir, sprintf('T_rl_%s.csv', tag)));

    fprintf('Exported Simcenter torque profiles (%s) to: %s\n', tag, data_dir);
end

%% 4. Sensitivity of the TV performance to the relaxation length
sigma_values = [0, 0.25, 0.5, 1, 2];     % [m], 0 = no relaxation
sweep_relaxation(sigma_values, vehicle_param, inputs, projectRoot);