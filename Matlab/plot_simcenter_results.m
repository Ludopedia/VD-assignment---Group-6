%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Plot Simcenter 3D Motion TV Results %
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Reads CSV exports from ./Simcenter_Results, aligns them with the MATLAB
% initial vehicle frame, and exports report-ready PNGs to ./Images.

clc;
close all;

%% Configuration
align_to_matlab = true;     % true: +X forward, +Y left, origin at (0,0) like MATLAB
                            % false: raw Simcenter global frame ( converted mm -> m )

scale     = 1.0;            % global dimension multiplier
font_size = 11;             % axes & legend font size [pt]

sz_traj   = [900, 430];     % Global Trajectory (equal axes)
sz_phi    = [900, 310];     % Heading Angle     (flatter)
sz_yaw    = [900, 310];     % Yaw Rate          (flatter)

%% Locate folders
base_dir = fileparts(mfilename('fullpath'));
if isempty(base_dir), base_dir = pwd; end

sc_dir  = fullfile(base_dir, 'Simcenter_Results');
img_dir = fullfile(base_dir, 'Images');
if ~isfolder(img_dir), mkdir(img_dir); end

%% Read Simcenter CSV files (skip the 2 '#' header lines)
traj_noTV = readmatrix(fullfile(sc_dir, 'trajectory.csv'),    'NumHeaderLines', 2);
traj_TV   = readmatrix(fullfile(sc_dir, 'TV_trajectory.csv'), 'NumHeaderLines', 2);

yaw_noTV  = readmatrix(fullfile(sc_dir, 'yaw.csv'),           'NumHeaderLines', 2);
yaw_TV    = readmatrix(fullfile(sc_dir, 'TV_yaw.csv'),        'NumHeaderLines', 2);

rate_noTV = readmatrix(fullfile(sc_dir, 'yawrate.csv'),       'NumHeaderLines', 2);
rate_TV   = readmatrix(fullfile(sc_dir, 'TV_yawrate.csv'),    'NumHeaderLines', 2);

%% Convert units (mm -> m) and align coordinate frame
t_yaw  = yaw_noTV(:, 1);
t_rate = rate_noTV(:, 1);

x0_m     = traj_noTV(1, 1) / 1000;
y0_m     = traj_noTV(1, 2) / 1000;
psi0_deg = yaw_noTV(1, 2);
psi0_rad = deg2rad(psi0_deg);

if align_to_matlab
    % Rigid-body transformation to initial vehicle frame (+X fwd, +Y left, +Z up)
    dx_noTV = traj_noTV(:, 1)/1000 - x0_m;
    dy_noTV = traj_noTV(:, 2)/1000 - y0_m;
    X_noTV  = dx_noTV * cos(psi0_rad) + dy_noTV * sin(psi0_rad);
    Y_noTV  = dx_noTV * sin(psi0_rad) - dy_noTV * cos(psi0_rad);

    dx_TV   = traj_TV(:, 1)/1000 - x0_m;
    dy_TV   = traj_TV(:, 2)/1000 - y0_m;
    X_TV    = dx_TV * cos(psi0_rad) + dy_TV * sin(psi0_rad);
    Y_TV    = dx_TV * sin(psi0_rad) - dy_TV * cos(psi0_rad);

    phi_noTV = -(yaw_noTV(:, 2) - psi0_deg);
    phi_TV   = -(yaw_TV(:, 2)   - psi0_deg);

    r_noTV   = -rate_noTV(:, 2);
    r_TV     = -rate_TV(:, 2);
else
    X_noTV   = traj_noTV(:, 1) / 1000;
    Y_noTV   = traj_noTV(:, 2) / 1000;
    X_TV     = traj_TV(:, 1) / 1000;
    Y_TV     = traj_TV(:, 2) / 1000;

    phi_noTV = yaw_noTV(:, 2);
    phi_TV   = yaw_TV(:, 2);

    r_noTV   = rate_noTV(:, 2);
    r_TV     = rate_TV(:, 2);
end

colors     = lines(2);
leg_labels = {'Without TV', 'With TV (K_{tv} = 3000 Nm/(rad/s))'};

%% 1. Global Trajectory
[fig_traj, ax_traj] = create_sized_figure('Simcenter - Global Trajectory', sz_traj, scale, 1, font_size);
h1 = plot(ax_traj, X_noTV, Y_noTV, '-', 'Color', colors(1,:), 'LineWidth', 1.8);
h2 = plot(ax_traj, X_TV,   Y_TV,   '-', 'Color', colors(2,:), 'LineWidth', 1.8);

axis(ax_traj, 'equal');
xlim(ax_traj, [0, 82]);
ylim(ax_traj, [-1, 28]);
xlabel(ax_traj, 'X [m]');
ylabel(ax_traj, 'Y [m]');
legend(ax_traj, [h1, h2], leg_labels, 'Location', 'northoutside', 'Orientation', 'horizontal');

%% 2. Vehicle Heading / Yaw Angle
[fig_phi, ax_phi] = create_sized_figure('Simcenter - Heading Angle', sz_phi, scale, 2, font_size);
h3 = plot(ax_phi, t_yaw, phi_noTV, '-', 'Color', colors(1,:), 'LineWidth', 1.8);
h4 = plot(ax_phi, t_yaw, phi_TV,   '-', 'Color', colors(2,:), 'LineWidth', 1.8);
if align_to_matlab
    yline(ax_phi, 0, 'k:', 'LineWidth', 1.0, 'HandleVisibility', 'off');
end

xlabel(ax_phi, 'Time [s]');
ylabel(ax_phi, 'Heading Angle \psi [deg]');
xlim(ax_phi, [t_yaw(1), t_yaw(end)]);
legend(ax_phi, [h3, h4], leg_labels, 'Location', 'northoutside', 'Orientation', 'horizontal');

%% 3. Yaw Rate
[fig_yaw, ax_yaw] = create_sized_figure('Simcenter - Yaw Rate', sz_yaw, scale, 3, font_size);
h5 = plot(ax_yaw, t_rate, r_noTV, '-', 'Color', colors(1,:), 'LineWidth', 1.8);
h6 = plot(ax_yaw, t_rate, r_TV,   '-', 'Color', colors(2,:), 'LineWidth', 1.8);

ref_file = fullfile(base_dir, 'data', 'r_ref_K3000_relaxOFF.csv');
if align_to_matlab && isfile(ref_file)
    ref_tbl = readtable(ref_file);
    h_ref   = plot(ax_yaw, ref_tbl.Time_s, rad2deg(ref_tbl.r_ref_rad_s), 'k--', 'LineWidth', 1.5);
    legend(ax_yaw, [h5, h6, h_ref], [leg_labels, {'Reference \omega_{z,ref} (MATLAB)'}], ...
           'Location', 'northoutside', 'Orientation', 'horizontal');
else
    legend(ax_yaw, [h5, h6], leg_labels, 'Location', 'northoutside', 'Orientation', 'horizontal');
end

yline(ax_yaw, 0, 'k:', 'LineWidth', 1.0, 'HandleVisibility', 'off');
xlabel(ax_yaw, 'Time [s]');
ylabel(ax_yaw, 'Yaw Rate \omega_z [deg/s]');
xlim(ax_yaw, [t_rate(1), t_rate(end)]);

%% Export to ./Images
drawnow;
exportgraphics(fig_traj, fullfile(img_dir, '07_simcenter_trajectory.png'),    'Resolution', 300, 'BackgroundColor', 'white');
exportgraphics(fig_phi,  fullfile(img_dir, '08_simcenter_heading_angle.png'), 'Resolution', 300, 'BackgroundColor', 'white');
exportgraphics(fig_yaw,  fullfile(img_dir, '09_simcenter_yaw_rate.png'),      'Resolution', 300, 'BackgroundColor', 'white');

fprintf('Exported 3 Simcenter comparison plots to: %s\n', img_dir);

%% Helper function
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