function compare_K_tv(X_all, data_all, K_tv_values, vehicle_param, inputs)
% compare_K_tv  Compare global trajectory, longitudinal slip, and slip angles
%               on one figure for multiple Torque Vectoring gains (K_tv).
%
% Inputs:
%   X_all         - 1xN cell array of state matrices from time_integration
%   data_all      - 1xN cell array of data matrices from time_integration
%   K_tv_values   - 1xN numeric vector of K_tv gains [Nm/rad]
%   vehicle_param - vehicle parameter struct
%   inputs        - simulation inputs struct

n_cases = numel(K_tv_values);
t       = inputs.time(1:end-1);
colors  = lines(n_cases);

if vehicle_param.relax
    relax_str = 'ON';
else
    relax_str = 'OFF';
end

fig = figure('Name', 'Influence of Torque Vectoring Gain (K_tv)', ...
             'Color', 'w', 'Position', [100, 60, 1200, 850]);

tl = tiledlayout(fig, 3, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, sprintf('Influence of Torque Vectoring Gain K_{tv} (Relaxation: %s)', relax_str), ...
      'FontWeight', 'bold');

%% 1. Global Trajectory (top row, spanning both columns)
ax_traj = nexttile(tl, [1, 2]);
hold(ax_traj, 'on');
grid(ax_traj, 'on');

h_leg      = gobjects(1, n_cases);
leg_labels = cell(1, n_cases);

for i = 1:n_cases
    X = X_all{i};
    h_leg(i) = plot(ax_traj, X(1,:), X(2,:), '-', ...
                    'Color', colors(i,:), 'LineWidth', 1.8);
    leg_labels{i} = sprintf('K_{tv} = %g Nm/rad', K_tv_values(i));
end

% Dummy handles on ax_traj so all legend entries share one parent axes
h_right = plot(ax_traj, NaN, NaN, 'k-',  'LineWidth', 1.5);
h_left  = plot(ax_traj, NaN, NaN, 'k--', 'LineWidth', 1.5);

axis(ax_traj, 'equal');
xlabel(ax_traj, 'X [m]');
ylabel(ax_traj, 'Y [m]');
title(ax_traj, 'Global Trajectory');

lgd = legend(ax_traj, [h_leg, h_right, h_left], ...
             [leg_labels, {'Right wheel (solid)', 'Left wheel (dashed)'}], ...
             'Orientation', 'horizontal');
lgd.NumColumns  = min(n_cases + 2, 4);
lgd.Layout.Tile = 'north';

%% 2. Front Longitudinal Slip (s_fr: col 13, s_fl: col 14)
ax_sf = nexttile(tl);
hold(ax_sf, 'on');
grid(ax_sf, 'on');

for i = 1:n_cases
    d = data_all{i};
    plot(ax_sf, t, d(:, 13), '-',  'Color', colors(i,:), 'LineWidth', 1.5);
    plot(ax_sf, t, d(:, 14), '--', 'Color', colors(i,:), 'LineWidth', 1.5);
end

xlabel(ax_sf, 'Time [s]');
ylabel(ax_sf, 's_{front} [-]');
title(ax_sf, 'Longitudinal Slip — Front Axle (FR solid, FL dashed)');
xlim(ax_sf, [t(1), t(end)]);

%% 3. Rear Longitudinal Slip (s_rr: col 15, s_rl: col 16)
ax_sr = nexttile(tl);
hold(ax_sr, 'on');
grid(ax_sr, 'on');

for i = 1:n_cases
    d = data_all{i};
    plot(ax_sr, t, d(:, 15), '-',  'Color', colors(i,:), 'LineWidth', 1.5);
    plot(ax_sr, t, d(:, 16), '--', 'Color', colors(i,:), 'LineWidth', 1.5);
end

xlabel(ax_sr, 'Time [s]');
ylabel(ax_sr, 's_{rear} [-]');
title(ax_sr, 'Longitudinal Slip — Rear Axle (RR solid, RL dashed)');
xlim(ax_sr, [t(1), t(end)]);

%% 4. Front Slip Angles (beta_fr: col 17, beta_fl: col 18)
ax_bf = nexttile(tl);
hold(ax_bf, 'on');
grid(ax_bf, 'on');

for i = 1:n_cases
    d = data_all{i};
    plot(ax_bf, t, rad2deg(d(:, 17)), '-',  'Color', colors(i,:), 'LineWidth', 1.5);
    plot(ax_bf, t, rad2deg(d(:, 18)), '--', 'Color', colors(i,:), 'LineWidth', 1.5);
end

xlabel(ax_bf, 'Time [s]');
ylabel(ax_bf, '\beta_{front} [deg]');
title(ax_bf, 'Slip Angle — Front Axle (FR solid, FL dashed)');
xlim(ax_bf, [t(1), t(end)]);

%% 5. Rear Slip Angles (beta_rr: col 19, beta_rl: col 20)
ax_br = nexttile(tl);
hold(ax_br, 'on');
grid(ax_br, 'on');

for i = 1:n_cases
    d = data_all{i};
    plot(ax_br, t, rad2deg(d(:, 19)), '-',  'Color', colors(i,:), 'LineWidth', 1.5);
    plot(ax_br, t, rad2deg(d(:, 20)), '--', 'Color', colors(i,:), 'LineWidth', 1.5);
end

xlabel(ax_br, 'Time [s]');
ylabel(ax_br, '\beta_{rear} [deg]');
title(ax_br, 'Slip Angle — Rear Axle (RR solid, RL dashed)');
xlim(ax_br, [t(1), t(end)]);

% Synchronize zooming across all four time-history subplots
linkaxes([ax_sf, ax_sr, ax_bf, ax_br], 'x');

end