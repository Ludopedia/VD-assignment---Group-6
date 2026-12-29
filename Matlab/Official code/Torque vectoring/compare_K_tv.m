function compare_K_tv(X_all, data_all, K_tv_values, vehicle_param, inputs, target_K)
% compare_K_tv  Generate individually sized Torque Vectoring comparison figures
%               and export each plot to ./Images.

if nargin < 6 || isempty(target_K)
    trq_indices = 1:numel(K_tv_values); % plot all gains if target_K omitted
else
    trq_indices = find(K_tv_values == target_K);
    if isempty(trq_indices), trq_indices = 1:numel(K_tv_values); end
end

%% ================= Plot Size & Style Configuration =================
% Adjust [width, height] in pixels per plot.
% Tip: In LaTeX (\includegraphics[width=0.85\textwidth]), decreasing 'scale'
% makes text and lines appear larger; decreasing 'height' makes a plot flatter.
scale     = 1.0;            % global dimension multiplier (e.g. 0.85 or 1.15)
font_size = 11;             % axes & legend font size [pt]

sz_traj   = [900, 430];     % 1. Global Trajectory
sz_yaw    = [900, 310];     % 2. Yaw Rate Tracking  (flatter)
sz_phi    = [900, 310];     % 3. Heading Angle      (flatter)
sz_trq    = [900, 290];     % 4. Rear Wheel Torques (flatter)
sz_beta_r = [900, 380];     % 5. Rear Slip Angles
sz_slip_r = [900, 380];     % 6. Rear Longitudinal Slip
%% ===================================================================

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

% % Locate existing 'Images' folder next to this function file
% func_dir = fileparts(mfilename('fullpath'));
% img_dir  = fullfile(func_dir, 'Images');
% if ~isfolder(img_dir)
%     img_dir = fullfile(pwd, 'Images');
% end
%% Output folder

func_dir = fileparts(mfilename('fullpath'));
img_dir  = fullfile(func_dir, 'figures');
if ~isfolder(img_dir), mkdir(img_dir); end

fig = figure('Name', 'Section 1: MATLAB vs. Simcenter 3D Motion', ...
             'Color', 'w', 'Position', [100, 80, 1050, 700]);
tg  = uitabgroup(fig);

exports = {}; % cell array of {figure_handle, base_filename}

%% 1. Global Trajectory
[fig_traj, ax_traj] = create_sized_figure( ...
    sprintf('Global Trajectory (Relaxation: %s)', relax_str), sz_traj, scale, 1, font_size);

h_traj = gobjects(1, n_cases);
x_min = inf; x_max = -inf; y_min = inf; y_max = -inf;
for i = 1:n_cases
    X = X_all{i};
    h_traj(i) = plot(ax_traj, X(1,:), X(2,:), '-', ...
                     'Color', colors(i,:), 'LineWidth', 1.8);
    x_min = min(x_min, min(X(1,:))); x_max = max(x_max, max(X(1,:)));
    y_min = min(y_min, min(X(2,:))); y_max = max(y_max, max(X(2,:)));
end

% 1:1 geometric aspect ratio without extra vertical whitespace padding
daspect(ax_traj, [1, 1, 1]);
axis(ax_traj, 'equal');
xlim(ax_traj, [0, 84]);
ylim(ax_traj, [-1, 27]);

xlabel(ax_traj, 'X [m]');
ylabel(ax_traj, 'Y [m]');

lgd1 = legend(ax_traj, h_traj, leg_labels, ...
              'Location', 'northoutside', 'Orientation', 'horizontal');
lgd1.NumColumns = min(n_cases, 3);
exports(end+1, :) = {fig_traj, '01_global_trajectory'};

%% 2. Yaw Rate Tracking (dphidt: col 25, r_ref: col 34)
[fig_yaw, ax_yaw] = create_sized_figure( ...
    sprintf('Yaw Rate Tracking (Relaxation: %s)', relax_str), sz_yaw, scale, 2, font_size);

h_yaw = gobjects(1, n_cases);
for i = 1:n_cases
    d = data_all{i};
    h_yaw(i) = plot(ax_yaw, t, rad2deg(d(:, 25)), '-', ...
                    'Color', colors(i,:), 'LineWidth', 1.6);
end

has_r_ref = size(data_all{end}, 2) >= 34;
if has_r_ref
    h_ref = plot(ax_yaw, t, rad2deg(data_all{end}(:, 34)), 'k--', 'LineWidth', 1.6);
    lgd2  = legend(ax_yaw, [h_yaw, h_ref], [leg_labels, {'Reference \omega_{z,ref}'}], ...
                   'Location', 'northoutside', 'Orientation', 'horizontal');
    lgd2.NumColumns = min(n_cases + 1, 3);
else
    lgd2 = legend(ax_yaw, h_yaw, leg_labels, ...
                  'Location', 'northoutside', 'Orientation', 'horizontal');
    lgd2.NumColumns = min(n_cases, 3);
end

xlabel(ax_yaw, 'Time [s]');
ylabel(ax_yaw, 'Yaw Rate \omega_z [deg/s]');
xlim(ax_yaw, [inputs.time(1), inputs.time(end)]);   % [0, 6] so tick '6' appears
exports(end+1, :) = {fig_yaw, '02_yaw_rate_tracking'};

%% 3. Heading / Yaw Angle (phi: state row 3)
[fig_phi, ax_phi] = create_sized_figure( ...
    sprintf('Heading Angle (Relaxation: %s)', relax_str), sz_phi, scale, 3, font_size);

h_phi = gobjects(1, n_cases);
for i = 1:n_cases
    X = X_all{i};
    h_phi(i) = plot(ax_phi, t_state, rad2deg(X(3, :)), '-', ...
                    'Color', colors(i,:), 'LineWidth', 1.6);
end
yline(ax_phi, 0, 'k:', 'LineWidth', 1.0, 'HandleVisibility', 'off');

xlabel(ax_phi, 'Time [s]');
ylabel(ax_phi, 'Heading Angle \psi [deg]');
xlim(ax_phi, [inputs.time(1), inputs.time(end)]);

lgd3 = legend(ax_phi, h_phi, leg_labels, ...
              'Location', 'northoutside', 'Orientation', 'horizontal');
lgd3.NumColumns = min(n_cases, 3);
exports(end+1, :) = {fig_phi, '03_heading_angle'};

%% 4. Rear Wheel Torques (T_rr: col 35, T_rl: col 36)
has_torques = size(data_all{1}, 2) >= 36;
if has_torques
    [fig_trq, ax_trq] = create_sized_figure( ...
        sprintf('Rear Torques (Relaxation: %s)', relax_str), sz_trq, scale, 4, font_size);

    h_trq = gobjects(1, numel(trq_indices));
    t_min_val = inf; t_max_val = -inf;
    for idx = 1:numel(trq_indices)
        i = trq_indices(idx);
        d = data_all{i};
        h_trq(idx) = plot(ax_trq, t, d(:, 35), '-',  'Color', colors(i,:), 'LineWidth', 1.6);
                     plot(ax_trq, t, d(:, 36), '--', 'Color', colors(i,:), 'LineWidth', 1.6);
        t_min_val = min(t_min_val, min([d(:, 35); d(:, 36)]));
        t_max_val = max(t_max_val, max([d(:, 35); d(:, 36)]));
    end

    % Small vertical padding so saturation plateaus don't merge with plot frame
    dt_span = max(t_max_val - t_min_val, 10);
    ylim(ax_trq, [t_min_val - 0.07*dt_span, t_max_val + 0.07*dt_span]);

    xlabel(ax_trq, 'Time [s]');
    ylabel(ax_trq, 'Wheel Torque [Nm]');
    xlim(ax_trq, [inputs.time(1), inputs.time(end)]);
    add_wheel_legend(ax_trq, h_trq, leg_labels(trq_indices), numel(trq_indices));
    exports(end+1, :) = {fig_trq, '04_rear_wheel_torques'};
end

%% 5. Rear Slip Angles (beta_rr: col 19, beta_rl: col 20)
[fig_br, ax_br] = create_sized_figure( ...
    sprintf('Slip Angle Rear (Relaxation: %s)', relax_str), sz_beta_r, scale, 5, font_size);

h_br = gobjects(1, n_cases);
for i = 1:n_cases
    d = data_all{i};
    h_br(i) = plot(ax_br, t, rad2deg(d(:, 19)), '-',  'Color', colors(i,:), 'LineWidth', 1.5);
              plot(ax_br, t, rad2deg(d(:, 20)), '--', 'Color', colors(i,:), 'LineWidth', 1.5);
end

xlabel(ax_br, 'Time [s]');
ylabel(ax_br, '\beta_{rear} [deg]');
xlim(ax_br, [t(1), t(end)]);
add_wheel_legend(ax_br, h_br, leg_labels, n_cases);
exports(end+1, :) = {fig_br, '05_rear_slip_angles'};

%% 6. Rear Longitudinal Slip (s_rr: col 15, s_rl: col 16)
[fig_sr, ax_sr] = create_sized_figure( ...
    sprintf('Long. Slip Rear (Relaxation: %s)', relax_str), sz_slip_r, scale, 6, font_size);

h_sr = gobjects(1, n_cases);
for i = 1:n_cases
    d = data_all{i};
    h_sr(i) = plot(ax_sr, t, d(:, 15), '-',  'Color', colors(i,:), 'LineWidth', 1.5);
              plot(ax_sr, t, d(:, 16), '--', 'Color', colors(i,:), 'LineWidth', 1.5);
end

xlabel(ax_sr, 'Time [s]');
ylabel(ax_sr, 's_{rear} [-]');
xlim(ax_sr, [t(1), t(end)]);
add_wheel_legend(ax_sr, h_sr, leg_labels, n_cases);
exports(end+1, :) = {fig_sr, '06_rear_longitudinal_slip'};

%% Synchronize x-axis zooming across all time-history figures
time_axes = [ax_yaw, ax_phi, ax_br, ax_sr];
if has_torques
    time_axes = [time_axes, ax_trq];
end
linkaxes(time_axes, 'x');

%% Export all figures to ./Images
drawnow;
for k = 1:size(exports, 1)
    out_file = fullfile(img_dir, sprintf('%s_relax%s.png', exports{k, 2}, relax_str));
    exportgraphics(exports{k, 1}, out_file, 'Resolution', 300, 'BackgroundColor', 'white');
end

fprintf('Exported %d plots to: %s\n', size(exports, 1), img_dir);

end

%% ================= Local Helper Functions =================

function [fig, ax] = create_sized_figure(fig_name, wh, scale, idx, font_size)
    w = round(wh(1) * scale);
    h = round(wh(2) * scale);
    fig = figure('Name', fig_name, ...
                 'Color', 'w', ...
                 'Units', 'pixels', ...
                 'Position', [80 + 30*idx, max(60, 420 - 35*idx), w, h]);
    ax = axes('Parent', fig, 'FontSize', font_size);
    hold(ax, 'on');
    grid(ax, 'on');
    box(ax, 'on');
end

function add_wheel_legend(ax, h_cases, leg_labels, n_cases)
    h_right = plot(ax, NaN, NaN, 'k-',  'LineWidth', 1.5);
    h_left  = plot(ax, NaN, NaN, 'k--', 'LineWidth', 1.5);

    lgd = legend(ax, [h_cases, h_right, h_left], ...
                 [leg_labels, {'Right wheel (solid)', 'Left wheel (dashed)'}], ...
                 'Location', 'northoutside', 'Orientation', 'horizontal');
    lgd.NumColumns = min(n_cases + 2, 3);
end