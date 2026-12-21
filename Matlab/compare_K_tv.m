function compare_K_tv(X_all, data_all, K_tv_values, vehicle_param, inputs, target_K)
% compare_K_tv  Compare key Torque Vectoring performance plots across tabs
%               in one figure window and export each plot to ./Images.

if nargin < 6 || isempty(target_K)
    trq_indices = 1:numel(K_tv_values); % plot all gains if target_K omitted
else
    trq_indices = find(K_tv_values == target_K);
    if isempty(trq_indices), trq_indices = 1:numel(K_tv_values); end
end

n_cases = numel(K_tv_values);
t       = inputs.time(1:end-1);
t_state = inputs.time;
colors  = lines(n_cases);

if vehicle_param.relax
    relax_str = 'ON';
else
    relax_str = 'OFF';
end

leg_labels = cell(1, n_cases);
for i = 1:n_cases
    leg_labels{i} = sprintf('K_{tv} = %g Nm/(rad/s)', K_tv_values(i));
end

% Locate existing 'Images' folder next to this function file
func_dir = fileparts(mfilename('fullpath'));
img_dir  = fullfile(func_dir, 'Images');
if ~isfolder(img_dir)
    img_dir = fullfile(pwd, 'Images'); % fallback to current working folder
end

% Create a single figure window with a tab group
fig = figure('Name', sprintf('Influence of Torque Vectoring Gain K_tv (Relaxation: %s)', relax_str), ...
             'Color', 'w', 'Position', [100, 80, 1050, 700]);
tg  = uitabgroup(fig);

%% Tab 1: Global Trajectory
tab_traj = uitab(tg, 'Title', 'Global Trajectory', 'BackgroundColor', 'w');
ax_traj  = axes('Parent', tab_traj);
hold(ax_traj, 'on');
grid(ax_traj, 'on');

h_traj = gobjects(1, n_cases);
for i = 1:n_cases
    X = X_all{i};
    h_traj(i) = plot(ax_traj, X(1,:), X(2,:), '-', ...
                     'Color', colors(i,:), 'LineWidth', 1.8);
end

axis(ax_traj, 'equal');
xlabel(ax_traj, 'X [m]');
ylabel(ax_traj, 'Y [m]');
% title(ax_traj, sprintf('Global Trajectory (Relaxation: %s)', relax_str));

lgd1 = legend(ax_traj, h_traj, leg_labels, ...
              'Location', 'northoutside', 'Orientation', 'horizontal');
lgd1.NumColumns = min(n_cases, 3);

%% Tab 2: Yaw Rate Tracking (dphidt: col 25, r_ref: col 34)
tab_yaw = uitab(tg, 'Title', 'Yaw Rate Tracking', 'BackgroundColor', 'w');
ax_yaw  = axes('Parent', tab_yaw);
hold(ax_yaw, 'on');
grid(ax_yaw, 'on');

h_yaw = gobjects(1, n_cases);
for i = 1:n_cases
    d = data_all{i};
    h_yaw(i) = plot(ax_yaw, t, rad2deg(d(:, 25)), '-', ...
                    'Color', colors(i,:), 'LineWidth', 1.6);
end

% Plot reference yaw rate (from last case; note r_ref depends slightly on V_long)
has_r_ref = size(data_all{end}, 2) >= 34;
if has_r_ref
    h_ref = plot(ax_yaw, t, rad2deg(data_all{end}(:, 34)), 'k--', 'LineWidth', 1.6);
    lgd2  = legend(ax_yaw, [h_yaw, h_ref], [leg_labels, {'Reference \dot{\phi}_{ref}'}], ...
                   'Location', 'northoutside', 'Orientation', 'horizontal');
    lgd2.NumColumns = min(n_cases + 1, 3);
else
    lgd2 = legend(ax_yaw, h_yaw, leg_labels, ...
                  'Location', 'northoutside', 'Orientation', 'horizontal');
    lgd2.NumColumns = min(n_cases, 3);
end

xlabel(ax_yaw, 'Time [s]');
ylabel(ax_yaw, 'Yaw Rate [deg/s]');
% title(ax_yaw, sprintf('Yaw Rate Tracking (Relaxation: %s)', relax_str));
xlim(ax_yaw, [t(1), t(end)]);

%% Tab 3: Heading / Yaw Angle (phi: state row 3)
tab_phi = uitab(tg, 'Title', 'Heading Angle', 'BackgroundColor', 'w');
ax_phi  = axes('Parent', tab_phi);
hold(ax_phi, 'on');
grid(ax_phi, 'on');

h_phi = gobjects(1, n_cases);
for i = 1:n_cases
    X = X_all{i};
    h_phi(i) = plot(ax_phi, t_state, rad2deg(X(3, :)), '-', ...
                    'Color', colors(i,:), 'LineWidth', 1.6);
end
yline(ax_phi, 0, 'k:', 'LineWidth', 1.0, 'HandleVisibility', 'off');

xlabel(ax_phi, 'Time [s]');
ylabel(ax_phi, 'Heading Angle \phi [deg]');
% title(ax_phi, sprintf('Vehicle Heading Angle (Relaxation: %s)', relax_str));
xlim(ax_phi, [t(1), t(end)]);

lgd3 = legend(ax_phi, h_phi, leg_labels, ...
              'Location', 'northoutside', 'Orientation', 'horizontal');
lgd3.NumColumns = min(n_cases, 3);

%% Tab 4: Rear Wheel Torques (T_rr: col 35, T_rl: col 36)
has_torques = size(data_all{1}, 2) >= 36;
if has_torques
    tab_trq = uitab(tg, 'Title', 'Rear Torques', 'BackgroundColor', 'w');
    ax_trq  = axes('Parent', tab_trq);
    hold(ax_trq, 'on');
    grid(ax_trq, 'on');

    h_trq = gobjects(1, numel(trq_indices));
    for idx = 1:numel(trq_indices)
        i = trq_indices(idx);
        d = data_all{i};
        h_trq(idx) = plot(ax_trq, t, d(:, 35), '-',  'Color', colors(i,:), 'LineWidth', 1.6);
                     plot(ax_trq, t, d(:, 36), '--', 'Color', colors(i,:), 'LineWidth', 1.6);
    end

    xlabel(ax_trq, 'Time [s]');
    ylabel(ax_trq, 'Wheel Torque [Nm]');
    xlim(ax_trq, [t(1), t(end)]);
    add_wheel_legend(ax_trq, h_trq, leg_labels(trq_indices), numel(trq_indices));
end
%% Tab 5: Rear Slip Angles (beta_rr: col 19, beta_rl: col 20)
tab_br = uitab(tg, 'Title', 'Slip Angle (Rear)', 'BackgroundColor', 'w');
ax_br  = axes('Parent', tab_br);
hold(ax_br, 'on');
grid(ax_br, 'on');

h_br = gobjects(1, n_cases);
for i = 1:n_cases
    d = data_all{i};
    h_br(i) = plot(ax_br, t, rad2deg(d(:, 19)), '-',  'Color', colors(i,:), 'LineWidth', 1.5);
              plot(ax_br, t, rad2deg(d(:, 20)), '--', 'Color', colors(i,:), 'LineWidth', 1.5);
end

xlabel(ax_br, 'Time [s]');
ylabel(ax_br, '\beta_{rear} [deg]');
% title(ax_br, sprintf('Slip Angle — Rear Axle (Relaxation: %s)', relax_str));
xlim(ax_br, [t(1), t(end)]);
add_wheel_legend(ax_br, h_br, leg_labels, n_cases);

%% Tab 6: Rear Longitudinal Slip (s_rr: col 15, s_rl: col 16)
tab_sr = uitab(tg, 'Title', 'Long. Slip (Rear)', 'BackgroundColor', 'w');
ax_sr  = axes('Parent', tab_sr);
hold(ax_sr, 'on');
grid(ax_sr, 'on');

h_sr = gobjects(1, n_cases);
for i = 1:n_cases
    d = data_all{i};
    h_sr(i) = plot(ax_sr, t, d(:, 15), '-',  'Color', colors(i,:), 'LineWidth', 1.5);
              plot(ax_sr, t, d(:, 16), '--', 'Color', colors(i,:), 'LineWidth', 1.5);
end

xlabel(ax_sr, 'Time [s]');
ylabel(ax_sr, 's_{rear} [-]');
% title(ax_sr, sprintf('Longitudinal Slip — Rear Axle (Relaxation: %s)', relax_str));
xlim(ax_sr, [t(1), t(end)]);
add_wheel_legend(ax_sr, h_sr, leg_labels, n_cases);

%% Synchronize x-axis zooming across all time-history tabs
time_axes = [ax_yaw, ax_phi, ax_br, ax_sr];
if has_torques
    time_axes = [time_axes, ax_trq];
end
linkaxes(time_axes, 'x');

%% Export each tab's plot (axes + legend) to ./Images
tabs_to_export = {tab_traj, '01_global_trajectory'; ...
                  tab_yaw,  '02_yaw_rate_tracking'; ...
                  tab_phi,  '03_heading_angle'; ...
                  tab_br,   '05_rear_slip_angles'; ...
                  tab_sr,   '06_rear_longitudinal_slip'};

if has_torques
    tabs_to_export = [tabs_to_export(1:3, :); ...
                      {tab_trq, '04_rear_wheel_torques'}; ...
                      tabs_to_export(4:5, :)];
end

for k = 1:size(tabs_to_export, 1)
    tg.SelectedTab = tabs_to_export{k, 1};
    drawnow;
    out_file = fullfile(img_dir, sprintf('%s_relax%s.png', tabs_to_export{k, 2}, relax_str));
    exportgraphics(tabs_to_export{k, 1}, out_file, 'Resolution', 300, 'BackgroundColor', 'white');
end

% Return view to the first tab after exporting
tg.SelectedTab = tab_traj;
fprintf('Exported %d plots to: %s\n', size(tabs_to_export, 1), img_dir);

end

%% Local helper function for wheel legends
function add_wheel_legend(ax, h_cases, leg_labels, n_cases)
    h_right = plot(ax, NaN, NaN, 'k-',  'LineWidth', 1.5);
    h_left  = plot(ax, NaN, NaN, 'k--', 'LineWidth', 1.5);

    lgd = legend(ax, [h_cases, h_right, h_left], ...
                 [leg_labels, {'Right wheel (solid)', 'Left wheel (dashed)'}], ...
                 'Location', 'northoutside', 'Orientation', 'horizontal');
    lgd.NumColumns = min(n_cases + 2, 3);
end