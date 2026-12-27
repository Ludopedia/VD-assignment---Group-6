function compare_relaxation_tabs(X_all, data_all, case_labels, vehicle_param, inputs)
% compare_relaxation_tabs  Compare the torque-vectoring response without and
%                          with relaxation length in one tabbed figure and
%                          export each tab to ./Images.
%
%   X_all       = {X0, X1}           state histories (relax OFF, relax ON)
%   data_all    = {data0, data1}     data histories  (relax OFF, relax ON)
%   case_labels = {'\sigma = 0', '\sigma = 0.5 m'}

n_cases = numel(X_all);
t       = inputs.time(1:end-1);
t_state = inputs.time;
colors  = lines(n_cases);
styles  = {'-', '--', ':', '-.'};
K_str   = sprintf('K%g', vehicle_param.K_tv);

% Locate existing 'Images' folder next to this function file
func_dir = fileparts(mfilename('fullpath'));
img_dir  = fullfile(func_dir, 'Images');
if ~isfolder(img_dir)
    img_dir = fullfile(pwd, 'Images');
    if ~isfolder(img_dir), mkdir(img_dir); end
end

fig = figure('Name', sprintf('Influence of relaxation length (K_{tv} = %g Nm/(rad/s))', vehicle_param.K_tv), ...
             'Color', 'w', 'Position', [100, 80, 1050, 700]);
tg  = uitabgroup(fig);

%% Tab 1: Global trajectory + lateral deviation
tab_traj = uitab(tg, 'Title', 'Global Trajectory', 'BackgroundColor', 'w');
tl = tiledlayout(tab_traj, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

ax_traj = nexttile(tl); hold(ax_traj, 'on'); grid(ax_traj, 'on');
h = gobjects(1, n_cases);
for i = 1:n_cases
    X = X_all{i};
    h(i) = plot(ax_traj, X(1,:), X(2,:), styles{i}, 'Color', colors(i,:), 'LineWidth', 1.8);
end
axis(ax_traj, 'tight'); ylim(ax_traj, 'padded');
ylabel(ax_traj, 'Y [m]');
legend(ax_traj, h, case_labels, 'Location', 'northoutside', 'Orientation', 'horizontal');

ax_dev = nexttile(tl); hold(ax_dev, 'on'); grid(ax_dev, 'on');
X0 = X_all{1}; X1 = X_all{end};
Y1_on_X0 = interp1(X1(1,:), X1(2,:), X0(1,:), 'linear', NaN);
plot(ax_dev, X0(1,:), Y1_on_X0 - X0(2,:), 'k', 'LineWidth', 1.5);
axis(ax_dev, 'tight'); ylim(ax_dev, 'padded');
xlabel(ax_dev, 'X [m]'); ylabel(ax_dev, '\Delta Y [m]');
title(ax_dev, sprintf('Lateral deviation (%s) - (%s)', case_labels{end}, case_labels{1}));

%% Tab 2: Yaw rate tracking (dphidt: col 25, r_ref: col 34)
tab_yaw = uitab(tg, 'Title', 'Yaw Rate Tracking', 'BackgroundColor', 'w');
ax_yaw  = axes('Parent', tab_yaw); hold(ax_yaw, 'on'); grid(ax_yaw, 'on');
h = gobjects(1, 2*n_cases); labs = cell(1, 2*n_cases);
for i = 1:n_cases
    d = data_all{i};
    h(i)         = plot(ax_yaw, t, rad2deg(d(:,25)), styles{i}, 'Color', colors(i,:), 'LineWidth', 1.6);
    h(n_cases+i) = plot(ax_yaw, t, rad2deg(d(:,34)), ':', 'Color', colors(i,:), 'LineWidth', 1.3);
    labs{i}         = case_labels{i};
    labs{n_cases+i} = ['Reference, ' case_labels{i}];
end
xlabel(ax_yaw, 'Time [s]'); ylabel(ax_yaw, 'Yaw Rate [deg/s]');
xlim(ax_yaw, [t(1), t(end)]);
lgd = legend(ax_yaw, h, labs, 'Location', 'northoutside', 'Orientation', 'horizontal');
lgd.NumColumns = n_cases;

%% Tab 3: Heading angle (phi: state row 3)
tab_phi = uitab(tg, 'Title', 'Heading Angle', 'BackgroundColor', 'w');
ax_phi  = axes('Parent', tab_phi); hold(ax_phi, 'on'); grid(ax_phi, 'on');
h = gobjects(1, n_cases);
for i = 1:n_cases
    h(i) = plot(ax_phi, t_state, rad2deg(X_all{i}(3,:)), styles{i}, 'Color', colors(i,:), 'LineWidth', 1.6);
end
yline(ax_phi, 0, 'k:', 'LineWidth', 1.0, 'HandleVisibility', 'off');
xlabel(ax_phi, 'Time [s]'); ylabel(ax_phi, 'Heading Angle \phi [deg]');
xlim(ax_phi, [t(1), t(end)]);
legend(ax_phi, h, case_labels, 'Location', 'northoutside', 'Orientation', 'horizontal');

%% Tab 4: Rear wheel torques (T_rr: col 35, T_rl: col 36)
tab_trq = uitab(tg, 'Title', 'Rear Torques', 'BackgroundColor', 'w');
ax_trq  = axes('Parent', tab_trq); hold(ax_trq, 'on'); grid(ax_trq, 'on');
h = gobjects(1, n_cases);
for i = 1:n_cases
    d = data_all{i};
    h(i) = plot(ax_trq, t, d(:,35), '-',  'Color', colors(i,:), 'LineWidth', 1.6);
           plot(ax_trq, t, d(:,36), '--', 'Color', colors(i,:), 'LineWidth', 1.6);
end
xlabel(ax_trq, 'Time [s]'); ylabel(ax_trq, 'Wheel Torque [Nm]');
xlim(ax_trq, [t(1), t(end)]);
add_wheel_legend(ax_trq, h, case_labels, n_cases);

%% Tab 5: Rear slip angles (beta_rr: col 19, beta_rl: col 20)
tab_br = uitab(tg, 'Title', 'Slip Angle (Rear)', 'BackgroundColor', 'w');
ax_br  = axes('Parent', tab_br); hold(ax_br, 'on'); grid(ax_br, 'on');
h = gobjects(1, n_cases);
for i = 1:n_cases
    d = data_all{i};
    h(i) = plot(ax_br, t, rad2deg(d(:,19)), '-',  'Color', colors(i,:), 'LineWidth', 1.5);
           plot(ax_br, t, rad2deg(d(:,20)), '--', 'Color', colors(i,:), 'LineWidth', 1.5);
end
xlabel(ax_br, 'Time [s]'); ylabel(ax_br, '\beta_{rear} [deg]');
xlim(ax_br, [t(1), t(end)]);
add_wheel_legend(ax_br, h, case_labels, n_cases);

%% Tab 6: Rear longitudinal slip (s_rr: col 15, s_rl: col 16)
tab_sr = uitab(tg, 'Title', 'Long. Slip (Rear)', 'BackgroundColor', 'w');
ax_sr  = axes('Parent', tab_sr); hold(ax_sr, 'on'); grid(ax_sr, 'on');
h = gobjects(1, n_cases);
for i = 1:n_cases
    d = data_all{i};
    h(i) = plot(ax_sr, t, d(:,15), '-',  'Color', colors(i,:), 'LineWidth', 1.5);
           plot(ax_sr, t, d(:,16), '--', 'Color', colors(i,:), 'LineWidth', 1.5);
end
xlabel(ax_sr, 'Time [s]'); ylabel(ax_sr, 's_{rear} [-]');
xlim(ax_sr, [t(1), t(end)]);
add_wheel_legend(ax_sr, h, case_labels, n_cases);

%% Tab 7: Lateral velocity and lateral acceleration (cols 22 and 24)
tab_lat = uitab(tg, 'Title', 'Lateral Response', 'BackgroundColor', 'w');
tl = tiledlayout(tab_lat, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
ax_v = nexttile(tl); hold(ax_v, 'on'); grid(ax_v, 'on');
ax_a = nexttile(tl); hold(ax_a, 'on'); grid(ax_a, 'on');
h = gobjects(1, n_cases);
for i = 1:n_cases
    d = data_all{i};
    h(i) = plot(ax_v, t, d(:,22), styles{i}, 'Color', colors(i,:), 'LineWidth', 1.6);
           plot(ax_a, t, d(:,24), styles{i}, 'Color', colors(i,:), 'LineWidth', 1.6);
end
yline(ax_a,  vehicle_param.mu*9.81, 'r:', '\mu g', 'HandleVisibility', 'off');
yline(ax_a, -vehicle_param.mu*9.81, 'r:', '-\mu g', 'HandleVisibility', 'off');
ylabel(ax_v, 'Lateral velocity [m/s]'); xlim(ax_v, [t(1), t(end)]);
ylabel(ax_a, 'a_y [m/s^2]'); xlabel(ax_a, 'Time [s]'); xlim(ax_a, [t(1), t(end)]);
legend(ax_v, h, case_labels, 'Location', 'northoutside', 'Orientation', 'horizontal');

%% Tab 8: Tyre force build-up (relaxation case only; F* in cols 26:33)
tab_F = uitab(tg, 'Title', 'Tyre Force Build-up', 'BackgroundColor', 'w');
tl = tiledlayout(tab_F, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
d  = data_all{end};
ax_fy = nexttile(tl); hold(ax_fy, 'on'); grid(ax_fy, 'on');
plot(ax_fy, t, d(:,27), 'k-', 'LineWidth', 1.5);                         % Fy_fr target
plot(ax_fy, t, d(:,9), '--', 'Color', colors(end,:), 'LineWidth', 1.5);  % Fy_fr transient
ylabel(ax_fy, 'F_{y,fr} [N]'); xlim(ax_fy, [t(1), t(end)]);
legend(ax_fy, {'Steady-state F^*', 'Transient F'}, 'Location', 'northoutside', 'Orientation', 'horizontal');
ax_fx = nexttile(tl); hold(ax_fx, 'on'); grid(ax_fx, 'on');
plot(ax_fx, t, d(:,30), 'k-', 'LineWidth', 1.5);                         % Fx_rr target
plot(ax_fx, t, d(:,7), '--', 'Color', colors(end,:), 'LineWidth', 1.5);  % Fx_rr transient
ylabel(ax_fx, 'F_{x,rr} [N]'); xlabel(ax_fx, 'Time [s]'); xlim(ax_fx, [t(1), t(end)]);

%% Tab 9: Yaw acceleration (numerical derivative of yaw rate, col 25)
tab_yacc = uitab(tg, 'Title', 'Yaw Acceleration', 'BackgroundColor', 'w');
ax_yacc  = axes('Parent', tab_yacc); hold(ax_yacc, 'on'); grid(ax_yacc, 'on');
yyaxis(ax_yacc, 'left');
h = gobjects(1, n_cases);
for i = 1:n_cases
    r_dot = gradient(data_all{i}(:,25), inputs.dt);
    h(i)  = plot(ax_yacc, t, rad2deg(r_dot), styles{i}, 'Color', colors(i,:), 'LineWidth', 1.6);
end
ylabel(ax_yacc, 'Yaw acceleration [deg/s^2]'); ylim(ax_yacc, 'padded');
yyaxis(ax_yacc, 'right');
c_d   = [0.45 0.45 0.45];
h_del = plot(ax_yacc, t, rad2deg(inputs.delta(1,1:end-1)), ':', 'Color', c_d, 'LineWidth', 1.2);
ylabel(ax_yacc, '\delta [deg]'); ylim(ax_yacc, 'padded');
ax_yacc.YAxis(1).Color = 'k'; ax_yacc.YAxis(2).Color = c_d;
xlabel(ax_yacc, 'Time [s]'); xlim(ax_yacc, [t(1), t(end)]);
legend(ax_yacc, [h, h_del], [case_labels, {'\delta (wheel)'}], ...
       'Location', 'northoutside', 'Orientation', 'horizontal');
% %% Tab 10: Force-slip loop (hysteresis), relaxation case only
% % Without relaxation every point lies on the static Dugoff curve F*(alpha);
% % with relaxation the transient force forms a loop around it, because the
% % force differs depending on whether the slip angle is rising or falling.
% tab_hys = uitab(tg, 'Title', 'Force-Slip Loop', 'BackgroundColor', 'w');
% tl = tiledlayout(tab_hys, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
% d1    = data_all{end};
% pairs = {17, 9, 27, 'Front right tyre';  19, 11, 31, 'Rear right tyre'};   % alpha col, F col, F* col
% ax_hys = gobjects(1, 2);
% for p = 1:2
%     ax_hys(p) = nexttile(tl); hold(ax_hys(p), 'on'); grid(ax_hys(p), 'on');
%     alpha = -rad2deg(d1(:, pairs{p,1}));                                    % slip angle (textbook sign)
%     plot(ax_hys(p), alpha, d1(:, pairs{p,3}), 'k-', 'LineWidth', 1.5);      % static Dugoff F*
%     plot(ax_hys(p), alpha, d1(:, pairs{p,2}), '--', 'Color', colors(end,:), 'LineWidth', 1.5);  % transient F
%     xlabel(ax_hys(p), '\alpha [deg]'); ylabel(ax_hys(p), 'F_y [N]'); title(ax_hys(p), pairs{p,4});
%     legend(ax_hys(p), {'Steady state F^*(\alpha)', ['Transient F, ' case_labels{end}]}, 'Location', 'best');
% end
 % Tab 10: Force-slip loop (hysteresis), relaxation case only
% Top row:    F_y versus slip angle; the transient force is coloured by time
%             and labelled every 0.5 s, so the direction of travel and the
%             speed at which the loop is traversed become visible.
% Bottom row: time histories of the slip angle and of the gap F - F*,
%             which shows where (in time and in alpha) the lag is largest.
tab_hys = uitab(tg, 'Title', 'Force-Slip Loop', 'BackgroundColor', 'w');
tl = tiledlayout(tab_hys, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
d1    = data_all{end};
pairs = {17, 9, 27, 'Front right tyre';  19, 11, 31, 'Rear right tyre'};   % alpha col, F col, F* col
t_mark = 0.5:0.5:4.5;                                    % time labels [s]
ax_hys  = gobjects(1, 2);
ax_hyst = gobjects(1, 2);
for p = 1:2
    alpha = -rad2deg(d1(:, pairs{p,1}));                 % slip angle (textbook sign) [deg]
    F     = d1(:, pairs{p,2});                           % transient force
    Fs    = d1(:, pairs{p,3});                           % steady-state force

    % --- Loop coloured by time
    ax_hys(p) = nexttile(tl, p); hold(ax_hys(p), 'on'); grid(ax_hys(p), 'on');
    plot(ax_hys(p), alpha, Fs, 'k-', 'LineWidth', 1.0);
    scatter(ax_hys(p), alpha, F, 6, t(:), 'filled');
    colormap(ax_hys(p), turbo); clim(ax_hys(p), [t(1) t(end)]);
    for tm = t_mark
        [~, k] = min(abs(t - tm));
        plot(ax_hys(p), alpha(k), F(k), 'ko', 'MarkerSize', 5, 'MarkerFaceColor', 'w', ...
             'HandleVisibility', 'off');
        text(ax_hys(p), alpha(k), F(k), sprintf('  %.1f s', tm), 'FontSize', 8);
    end
    xlabel(ax_hys(p), '\alpha [deg]'); ylabel(ax_hys(p), 'F_y [N]'); title(ax_hys(p), pairs{p,4});
    legend(ax_hys(p), {'Steady state F^*', ['Transient F, ' case_labels{end}]}, 'Location', 'best');
    if p == 2
        cb = colorbar(ax_hys(p)); cb.Label.String = 'Time [s]';
    end

    % --- Time histories: slip angle and lag F - F*
    ax_hyst(p) = nexttile(tl, p + 2); hold(ax_hyst(p), 'on'); grid(ax_hyst(p), 'on');
    yyaxis(ax_hyst(p), 'left');
    plot(ax_hyst(p), t, alpha, 'b-', 'LineWidth', 1.4);
    ylabel(ax_hyst(p), '\alpha [deg]');
    yyaxis(ax_hyst(p), 'right');
    plot(ax_hyst(p), t, F - Fs, 'r-', 'LineWidth', 1.4);
    ylabel(ax_hyst(p), 'F - F^* [N]');
    ax_hyst(p).YAxis(1).Color = 'b'; ax_hyst(p).YAxis(2).Color = 'r';
    xline(ax_hyst(p), t_mark, ':', 'Color', [0.6 0.6 0.6], 'HandleVisibility', 'off');
    xlabel(ax_hyst(p), 'Time [s]'); xlim(ax_hyst(p), [t(1), t(end)]);
end
%% Tab 11: Yaw-rate tracking error e = r_ref - r
tab_err = uitab(tg, 'Title', 'Tracking Error', 'BackgroundColor', 'w');
ax_err  = axes('Parent', tab_err); hold(ax_err, 'on'); grid(ax_err, 'on');
h = gobjects(1, n_cases);
for i = 1:n_cases
    d = data_all{i};
    h(i) = plot(ax_err, t, rad2deg(d(:,34) - d(:,25)), styles{i}, 'Color', colors(i,:), 'LineWidth', 1.5);
end
yline(ax_err, 0, 'k:', 'HandleVisibility', 'off');
xlabel(ax_err, 'Time [s]'); ylabel(ax_err, 'r_{ref} - r [deg/s]');
xlim(ax_err, [t(1), t(end)]);
legend(ax_err, h, case_labels, 'Location', 'northoutside', 'Orientation', 'horizontal');

%% Tab 12: Difference plots  Delta y = y(relax ON) - y(relax OFF)
tab_diff = uitab(tg, 'Title', 'Differences', 'BackgroundColor', 'w');
tl = tiledlayout(tab_diff, 3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
d0 = data_all{1};
q  = {25, '\Delta r [rad/s]'; 24, '\Delta a_y [m/s^2]'; 22, '\Delta v [m/s]'};
ax_diff = gobjects(1, 3);
for i = 1:3
    ax_diff(i) = nexttile(tl);
    plot(ax_diff(i), t, d1(:, q{i,1}) - d0(:, q{i,1}), 'k', 'LineWidth', 1.4);
    grid(ax_diff(i), 'on'); ylabel(ax_diff(i), q{i,2}); xlim(ax_diff(i), [t(1), t(end)]);
end
xlabel(ax_diff(3), 'Time [s]');
title(tl, sprintf('Difference (%s) - (%s)', case_labels{end}, case_labels{1}));

%% Synchronize x-axis zooming across all time-history axes
linkaxes([ax_yaw, ax_phi, ax_trq, ax_br, ax_sr, ax_v, ax_a, ax_fy, ax_fx, ax_yacc, ax_err, ax_diff], 'x');

%% Export each tab to ./Images
tabs_to_export = {tab_traj, '01_global_trajectory'; ...
                  tab_yaw,  '02_yaw_rate_tracking'; ...
                  tab_phi,  '03_heading_angle'; ...
                  tab_trq,  '04_rear_wheel_torques'; ...
                  tab_br,   '05_rear_slip_angles'; ...
                  tab_sr,   '06_rear_longitudinal_slip'; ...
                  tab_lat,  '07_lateral_response'; ...
                  tab_F,    '08_tyre_force_buildup'; ...
                  tab_yacc, '09_yaw_acceleration'; ...
                  tab_hys,  '10_force_slip_loop'; ...
                  tab_err,  '11_yaw_rate_tracking_error'; ...
                  tab_diff, '12_differences'};

for k = 1:size(tabs_to_export, 1)
    tg.SelectedTab = tabs_to_export{k, 1};
    drawnow;
    out_file = fullfile(img_dir, sprintf('%s_relaxCompare_%s.png', tabs_to_export{k, 2}, K_str));
    exportgraphics(tabs_to_export{k, 1}, out_file, 'Resolution', 300, 'BackgroundColor', 'white');
end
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
    lgd.NumColumns = min(n_cases + 2, 4);
end