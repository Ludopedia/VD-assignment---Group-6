%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Plot Simcenter 3D Motion vs. MATLAB Torque Vectoring (Sec 3)
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Runs the MATLAB model (with and without TV, relaxation OFF), reads the
% Simcenter CSV exports from ./Simcenter_Results, aligns coordinate frames,
% exports B&W-safe comparison PNGs to ./Images, and prints a metric table.

clc;
close all;
clearvars;

%% ================= Configuration =================
target_K            = 3000;   % [Nm/(rad/s)] selected TV proportional gain
align_to_matlab     = true;   % true: +X forward, +Y left, origin at (0,0)
show_simcenter_noTV = false;   % true : 3-way plot (Sim no-TV, Sim TV, MATLAB TV) -> replaces Figs 6 & 7
                              % false: 2-way plot (Sim TV vs. MATLAB TV only)    -> saves 10..12_*.png

scale     = 1.0;              % global figure dimension multiplier
font_size = 12;               % bumped from 11 pt for crisper LaTeX rendering

sz_traj   = [900, 430];       % Global Trajectory (1:1 aspect)
sz_phi    = [900, 320];       % Heading Angle
sz_yaw    = [900, 340];       % Yaw Rate (slightly taller for 2-row legend)
%% =================================================

%% Locate project folders
base_dir = fileparts(mfilename('fullpath'));
if isempty(base_dir), base_dir = pwd; end
addpath(genpath(base_dir));

% sc_dir  = fullfile(base_dir, 'Simcenter_Results');
% img_dir = fullfile(base_dir, 'Images');
% if ~isfolder(img_dir), mkdir(img_dir); end
sc_dir  = fullfile(base_dir, 'Simcenter_Results');
img_dir = fullfile(base_dir, 'Simcenter 3D Motion', 'figures');
if ~isfolder(img_dir), mkdir(img_dir); end

%% 1. Run MATLAB simulations (relaxation OFF, matching exported torques)
relax = false;
vehicle_param = set_vehicle_param(relax);

vehicle_param.n_tyre_states = 0;
inputs                      = set_inputs(vehicle_param);

% Baseline MATLAB (Without TV) - used for Command Window comparison table
vehicle_param.TV   = false;
vehicle_param.K_tv = 0;
[X_mat_noTV, d_mat_noTV] = time_integration(vehicle_param, inputs);

% Closed-loop MATLAB (With TV, K_tv = 3000 Nm/(rad/s))
vehicle_param.TV   = true;
vehicle_param.K_tv = target_K;
[X_mat_TV, d_mat_TV] = time_integration(vehicle_param, inputs);

t_mat_state = inputs.time(:);                   % 6001x1 [s]
t_mat_data  = inputs.time(1:end-1).';           % 6000x1 [s]

X_m_noTV    = X_mat_noTV(1, :).';               % [m]
Y_m_noTV    = X_mat_noTV(2, :).';               % [m]
phi_m_noTV  = rad2deg(X_mat_noTV(3, :)).';      % [deg]
r_m_noTV    = rad2deg(d_mat_noTV(:, 25));       % [deg/s]

X_m_TV      = X_mat_TV(1, :).';                 % [m]
Y_m_TV      = X_mat_TV(2, :).';                 % [m]
phi_m_TV    = rad2deg(X_mat_TV(3, :)).';        % [deg]
r_m_TV      = rad2deg(d_mat_TV(:, 25));         % [deg/s]
r_ref_deg   = rad2deg(d_mat_TV(:, 34));         % [deg/s]

%% 2. Read Simcenter CSV files (skip the 2 '#' header lines)
traj_noTV = readmatrix(fullfile(sc_dir, 'trajectory.csv'),    'NumHeaderLines', 2);
traj_TV   = readmatrix(fullfile(sc_dir, 'TV_trajectory.csv'), 'NumHeaderLines', 2);

yaw_noTV  = readmatrix(fullfile(sc_dir, 'yaw.csv'),           'NumHeaderLines', 2);
yaw_TV    = readmatrix(fullfile(sc_dir, 'TV_yaw.csv'),        'NumHeaderLines', 2);

rate_noTV = readmatrix(fullfile(sc_dir, 'yawrate.csv'),       'NumHeaderLines', 2);
rate_TV   = readmatrix(fullfile(sc_dir, 'TV_yawrate.csv'),    'NumHeaderLines', 2);

t_yaw_noTV  = yaw_noTV(:, 1);
t_yaw_TV    = yaw_TV(:, 1);
t_rate_noTV = rate_noTV(:, 1);
t_rate_TV   = rate_TV(:, 1);

%% 3. Convert units (mm -> m) and align Simcenter to MATLAB initial frame
x0_m     = traj_noTV(1, 1) / 1000;
y0_m     = traj_noTV(1, 2) / 1000;
psi0_deg = yaw_noTV(1, 2);
psi0_rad = deg2rad(psi0_deg);

if align_to_matlab
    dx_noTV = traj_noTV(:, 1)/1000 - x0_m;
    dy_noTV = traj_noTV(:, 2)/1000 - y0_m;
    X_sc_noTV = dx_noTV * cos(psi0_rad) + dy_noTV * sin(psi0_rad);
    Y_sc_noTV = dx_noTV * sin(psi0_rad) - dy_noTV * cos(psi0_rad);

    dx_TV   = traj_TV(:, 1)/1000 - x0_m;
    dy_TV   = traj_TV(:, 2)/1000 - y0_m;
    X_sc_TV = dx_TV * cos(psi0_rad) + dy_TV * sin(psi0_rad);
    Y_sc_TV = dx_TV * sin(psi0_rad) - dy_TV * cos(psi0_rad);

    phi_sc_noTV = -(yaw_noTV(:, 2) - psi0_deg);
    phi_sc_TV   = -(yaw_TV(:, 2)   - psi0_deg);

    r_sc_noTV   = -rate_noTV(:, 2);
    r_sc_TV     = -rate_TV(:, 2);
else
    X_sc_noTV   = traj_noTV(:, 1) / 1000;
    Y_sc_noTV   = traj_noTV(:, 2) / 1000;
    X_sc_TV     = traj_TV(:, 1) / 1000;
    Y_sc_TV     = traj_TV(:, 2) / 1000;

    phi_sc_noTV = yaw_noTV(:, 2);
    phi_sc_TV   = yaw_TV(:, 2);

    r_sc_noTV   = rate_noTV(:, 2);
    r_sc_TV     = rate_TV(:, 2);
end

%% 4. Color & B&W-safe line-style definitions
c_sc_noTV = [0.00, 0.45, 0.74];   % blue       (dashed '--')
c_sc_TV   = [0.85, 0.33, 0.10];   % orange-red (bold solid '-')
c_mat_TV  = [0.15, 0.15, 0.15];   % charcoal   (dash-dot '-.')
c_ref     = [0.40, 0.40, 0.40];   % mid-grey   (dotted ':')

lbl_sc_noTV = 'Simcenter - Without TV';
lbl_sc_TV   = sprintf('Simcenter - With TV (K_{tv} = %g)', target_K);
lbl_mat_TV  = sprintf('MATLAB - With TV (K_{tv} = %g)', target_K);
lbl_ref     = 'Reference \omega_{z,ref} (MATLAB)';

%% 5. Plot 1: Global Trajectory
[fig_traj, ax_traj] = create_sized_figure('Section 3 - Global Trajectory', sz_traj, scale, 1, font_size);
h_traj = gobjects(0);
leg_traj = {};

if show_simcenter_noTV
    h_traj(end+1)   = plot(ax_traj, X_sc_noTV, Y_sc_noTV, '--', 'Color', c_sc_noTV, 'LineWidth', 1.7);
    leg_traj{end+1} = lbl_sc_noTV;
end
h_traj(end+1)   = plot(ax_traj, X_sc_TV, Y_sc_TV, '-',  'Color', c_sc_TV,  'LineWidth', 2.0);
leg_traj{end+1} = lbl_sc_TV;

h_traj(end+1)   = plot(ax_traj, X_m_TV,  Y_m_TV,  '-.', 'Color', c_mat_TV, 'LineWidth', 1.8);
leg_traj{end+1} = lbl_mat_TV;

axis(ax_traj, 'equal');
xlim(ax_traj, [0, 84]);
ylim(ax_traj, [-1, 28]);
xlabel(ax_traj, 'X [m]');
ylabel(ax_traj, 'Y [m]');
lgd_t = legend(ax_traj, h_traj, leg_traj, 'Location', 'northoutside', 'Orientation', 'horizontal');
lgd_t.NumColumns = numel(h_traj);

%% 6. Plot 2: Vehicle Heading Angle
[fig_phi, ax_phi] = create_sized_figure('Section 3 - Heading Angle', sz_phi, scale, 2, font_size);
h_phi = gobjects(0);
leg_phi = {};

if show_simcenter_noTV
    h_phi(end+1)   = plot(ax_phi, t_yaw_noTV, phi_sc_noTV, '--', 'Color', c_sc_noTV, 'LineWidth', 1.7);
    leg_phi{end+1} = lbl_sc_noTV;
end
h_phi(end+1)   = plot(ax_phi, t_yaw_TV,    phi_sc_TV, '-',  'Color', c_sc_TV,  'LineWidth', 2.0);
leg_phi{end+1} = lbl_sc_TV;

h_phi(end+1)   = plot(ax_phi, t_mat_state, phi_m_TV,  '-.', 'Color', c_mat_TV, 'LineWidth', 1.8);
leg_phi{end+1} = lbl_mat_TV;

if align_to_matlab
    yline(ax_phi, 0, 'k:', 'LineWidth', 1.0, 'HandleVisibility', 'off');
end
xlabel(ax_phi, 'Time [s]');
ylabel(ax_phi, 'Heading Angle \psi [deg]');
xlim(ax_phi, [0, inputs.time(end)]);
lgd_p = legend(ax_phi, h_phi, leg_phi, 'Location', 'northoutside', 'Orientation', 'horizontal');
lgd_p.NumColumns = numel(h_phi);

%% 7. Plot 3: Vehicle Yaw Rate
[fig_yaw, ax_yaw] = create_sized_figure('Section 3 - Yaw Rate', sz_yaw, scale, 3, font_size);
h_yaw = gobjects(0);
leg_yaw = {};

if show_simcenter_noTV
    h_yaw(end+1)   = plot(ax_yaw, t_rate_noTV, r_sc_noTV, '--', 'Color', c_sc_noTV, 'LineWidth', 1.7);
    leg_yaw{end+1} = lbl_sc_noTV;
end
h_yaw(end+1)   = plot(ax_yaw, t_rate_TV,  r_sc_TV, '-',  'Color', c_sc_TV,  'LineWidth', 2.0);
leg_yaw{end+1} = lbl_sc_TV;

h_yaw(end+1)   = plot(ax_yaw, t_mat_data, r_m_TV,  '-.', 'Color', c_mat_TV, 'LineWidth', 1.8);
leg_yaw{end+1} = lbl_mat_TV;

if align_to_matlab
    h_yaw(end+1)   = plot(ax_yaw, t_mat_data, r_ref_deg, ':', 'Color', c_ref, 'LineWidth', 1.7);
    leg_yaw{end+1} = lbl_ref;
end

yline(ax_yaw, 0, 'k:', 'LineWidth', 0.9, 'HandleVisibility', 'off');
xlabel(ax_yaw, 'Time [s]');
ylabel(ax_yaw, 'Yaw Rate \omega_z [deg/s]');
xlim(ax_yaw, [0, inputs.time(end)]);
lgd_y = legend(ax_yaw, h_yaw, leg_yaw, 'Location', 'northoutside', 'Orientation', 'horizontal');
lgd_y.NumColumns = 2;   % 2x2 layout prevents horizontal legend clipping

linkaxes([ax_phi, ax_yaw], 'x');

%% 8. Export figures to ./Images
drawnow;
if show_simcenter_noTV
    f_traj = '07_simcenter_trajectory.png';
    f_phi  = '08_simcenter_heading_angle.png';
    f_yaw  = '09_simcenter_yaw_rate.png';
else
    f_traj = '10_TV_trajectory_Sim_vs_MAT.png';
    f_phi  = '11_TV_heading_Sim_vs_MAT.png';
    f_yaw  = '12_TV_yawrate_Sim_vs_MAT.png';
end

exportgraphics(fig_traj, fullfile(img_dir, f_traj), 'Resolution', 300, 'BackgroundColor', 'white');
exportgraphics(fig_phi,  fullfile(img_dir, f_phi),  'Resolution', 300, 'BackgroundColor', 'white');
exportgraphics(fig_yaw,  fullfile(img_dir, f_yaw),  'Resolution', 300, 'BackgroundColor', 'white');
fprintf('Exported 3 comparison plots to: %s\n', img_dir);

%% 9. Print quantitative Section 3 comparison table
r_ref_sc_noTV = interp1(t_mat_data, r_ref_deg, t_rate_noTV, 'linear', 'extrap');
r_ref_sc_TV   = interp1(t_mat_data, r_ref_deg, t_rate_TV,   'linear', 'extrap');

cases = {
    'MATLAB - Without TV',    rms(deg2rad(r_ref_deg     - r_m_noTV)),  max(abs(phi_m_noTV)),  interp1(t_mat_data,  r_m_noTV,  2.0), phi_m_noTV(end),  X_m_noTV(end),  Y_m_noTV(end);
    'MATLAB - With TV',       rms(deg2rad(r_ref_deg     - r_m_TV)),    max(abs(phi_m_TV)),    interp1(t_mat_data,  r_m_TV,    2.0), phi_m_TV(end),    X_m_TV(end),    Y_m_TV(end);
    'Simcenter - Without TV', rms(deg2rad(r_ref_sc_noTV - r_sc_noTV)), max(abs(phi_sc_noTV)), interp1(t_rate_noTV, r_sc_noTV, 2.0), phi_sc_noTV(end), X_sc_noTV(end), Y_sc_noTV(end);
    'Simcenter - With TV',    rms(deg2rad(r_ref_sc_TV   - r_sc_TV)),   max(abs(phi_sc_TV)),   interp1(t_rate_TV,   r_sc_TV,   2.0), phi_sc_TV(end),   X_sc_TV(end),   Y_sc_TV(end)
};

fprintf('\n%-24s | %-12s | %-11s | %-13s | %-10s | %-8s | %-8s\n', ...
    'Case', 'RMS_err[rad/s]', 'Max|psi|[deg]', 'wz(2.0s)[deg/s]', 'psi(6s)[deg]', 'X(6s)[m]', 'Y(6s)[m]');
fprintf('%s\n', repmat('-', 1, 100));
for k = 1:size(cases, 1)
    fprintf('%-24s | %-14.4f | %-13.2f | %-15.2f | %-12.2f | %-8.2f | %-8.2f\n', ...
        cases{k,1}, cases{k,2}, cases{k,3}, cases{k,4}, cases{k,5}, cases{k,6}, cases{k,7});
end

%% ================= Helper Function =================
function [fig, ax] = create_sized_figure(fig_name, wh, scale, idx, font_size)
    w = round(wh(1) * scale);
    h = round(wh(2) * scale);
    fig = figure('Name', fig_name, 'Color', 'w', 'Units', 'pixels', ...
                 'Position', [100 + 35*idx, max(80, 420 - 40*idx), w, h]);
    ax = axes('Parent', fig, 'FontSize', font_size);
    hold(ax, 'on');
    grid(ax, 'on');
    box(ax, 'on');
end