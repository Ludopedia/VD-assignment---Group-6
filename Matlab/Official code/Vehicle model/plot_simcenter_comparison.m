function plot_simcenter_comparison(X, data, vehicle_param, inputs, files)
% plot_simcenter_comparison  Section 1: compare the MATLAB model with the
%                            Simcenter 3D Motion model in one tabbed figure
%                            and export each tab to ./figures.
%
%   files (optional) = struct with the names of the Simcenter CSV exports:
%       files.vx   longitudinal velocity  [time, v_x in mm/s]
%       files.vy   lateral velocity       [time, v_y in mm/s]
%       files.xy   trajectory             [X in mm, Y in mm]

if nargin < 5 || isempty(files)
    files.vx = 'x_velocity_newspring1.csv';
    files.vy = 'y_velocity_newspring.csv';
    files.xy = 'XY_trajectory_newspring1.csv';
end

t      = inputs.time(1:end-1);
c_mat  = [0 0.4470 0.7410];          % MATLAB
c_sim  = [0.4660 0.6740 0.1880];     % Simcenter
c_d    = [0.45 0.45 0.45];           % steering angle
lbl    = {'MATLAB', 'Simcenter 3D Motion'};
delta_sw = rad2deg(inputs.delta(1,1:end-1) / vehicle_param.ratio);   % steering-wheel angle [deg]

%% Read Simcenter results (same conversions as before)
Vx_in = readmatrix(files.vx);
t_vx  = Vx_in(:,1);   vx_sim = Vx_in(:,2)/1000;          % [m/s]
Vy_in = readmatrix(files.vy);
t_vy  = Vy_in(:,1);   vy_sim = -Vy_in(:,2)/1000;         % [m/s], sign: y positive to the left
XY_in = readmatrix(files.xy);
X_sim = -XY_in(:,1)/1000;  Y_sim = XY_in(:,2)/1000;      % [m], car drives in -X in Simcenter
X_sim = X_sim - X_sim(1);  Y_sim = Y_sim - Y_sim(1);     % start both trajectories at the origin

%% Output folder

func_dir = fileparts(mfilename('fullpath'));
img_dir  = fullfile(func_dir, 'figures');
if ~isfolder(img_dir), mkdir(img_dir); end

fig = figure('Name', 'Section 1: MATLAB vs. Simcenter 3D Motion', ...
             'Color', 'w', 'Position', [100, 80, 1050, 700]);
tg  = uitabgroup(fig);

%% Tab 1: Longitudinal velocity + steering-wheel angle
tab_vx = uitab(tg, 'Title', 'Longitudinal Velocity', 'BackgroundColor', 'w');
ax_vx  = axes('Parent', tab_vx);
plot_with_steering(ax_vx, t, data(:,21), t_vx, vx_sim, delta_sw, ...
                   'Longitudinal velocity [m/s]', c_mat, c_sim, c_d, lbl);

%% Tab 2: Lateral velocity + steering-wheel angle
tab_vy = uitab(tg, 'Title', 'Lateral Velocity', 'BackgroundColor', 'w');
ax_vy  = axes('Parent', tab_vy);
plot_with_steering(ax_vy, t, data(:,22), t_vy, vy_sim, delta_sw, ...
                   'Lateral velocity [m/s]', c_mat, c_sim, c_d, lbl);

%% Tab 3: Global trajectory
tab_xy = uitab(tg, 'Title', 'Global Trajectory', 'BackgroundColor', 'w');
ax_xy  = axes('Parent', tab_xy); hold(ax_xy, 'on'); grid(ax_xy, 'on');
h(1) = plot(ax_xy, X(1,:), X(2,:), '-',  'Color', c_mat, 'LineWidth', 1.8);
h(2) = plot(ax_xy, X_sim,  Y_sim,  '--', 'Color', c_sim, 'LineWidth', 1.8);
axis(ax_xy, 'tight'); ylim(ax_xy, 'padded');
xlabel(ax_xy, 'X [m]'); ylabel(ax_xy, 'Y [m]');
legend(ax_xy, h, lbl, 'Location', 'northoutside', 'Orientation', 'horizontal');

linkaxes([ax_vx, ax_vy], 'x');

%% Font sizes (applied to all tabs)
fs_axes   = 20;   % tick labels and axis labels
fs_legend = 20;   % legend entries
set(findall(fig, 'Type', 'axes'),     'FontSize', fs_axes);
set(findall(fig, 'Type', 'legend'),   'FontSize', fs_legend);
set(findall(fig, 'Type', 'colorbar'), 'FontSize', fs_axes);
tls = findall(fig, 'Type', 'tiledlayout');
for k = 1:numel(tls)
    tls(k).Title.FontSize = fs_axes;   % title of each tiled layout
end

%% Export
tabs_to_export = {tab_vx, 'S1_01_longitudinal_velocity'; ...
                  tab_vy, 'S1_02_lateral_velocity'; ...
                  tab_xy, 'S1_03_global_trajectory'};
for k = 1:size(tabs_to_export, 1)
    tg.SelectedTab = tabs_to_export{k, 1};
    drawnow;
    out_file = fullfile(img_dir, [tabs_to_export{k, 2} '.png']);
    exportgraphics(tabs_to_export{k, 1}, out_file, 'Resolution', 300, 'BackgroundColor', 'white');
end
tg.SelectedTab = tab_vx;
fprintf('Exported %d plots to: %s\n', size(tabs_to_export, 1), img_dir);
end

%% Local helper: two signals on the left axis, steering-wheel angle on the right axis
function plot_with_steering(ax, t, y_mat, t_sim, y_sim, delta_sw, ylab, c_mat, c_sim, c_d, lbl)
    hold(ax, 'on'); grid(ax, 'on');
    yyaxis(ax, 'left');
    h1 = plot(ax, t,     y_mat, '-',  'Color', c_mat, 'LineWidth', 1.8);
    h2 = plot(ax, t_sim, y_sim, '--', 'Color', c_sim, 'LineWidth', 1.8);
    ylabel(ax, ylab); ylim(ax, 'padded');
    yyaxis(ax, 'right');
    h3 = plot(ax, t, delta_sw, ':', 'Color', c_d, 'LineWidth', 1.3);
    ylabel(ax, 'Steering-wheel angle [deg]'); ylim(ax, 'padded');
    ax.YAxis(1).Color = 'k'; ax.YAxis(2).Color = c_d;
    xlabel(ax, 'Time [s]'); xlim(ax, [t(1), t(end)]);
    legend(ax, [h1, h2, h3], [lbl, {'Steering-wheel angle'}], ...
           'Location', 'northoutside', 'Orientation', 'horizontal');
end