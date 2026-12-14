function compare_relaxation(X0, data0, X1, data1, vehicle_param, inputs)
% Compares the response without (0) and with (1) relaxation length.

t   = inputs.time(1:end-1);
dt  = inputs.dt;
del = rad2deg(inputs.delta(1,1:end-1));        % steering angle at the wheels [deg]
tr  = vehicle_param.tr;

c0 = [0 0.4470 0.7410];                         % sigma = 0
c1 = [0.8500 0.3250 0.0980];                    % sigma = 0.5 m
cd = [0.45 0.45 0.45];                          % steering angle
lg = {'\sigma = 0', '\sigma = 0.5 m'};

%% 1. Vehicle response
figure('Name','Relaxation length: vehicle response')
tiledlayout(2,2,'TileSpacing','compact','Padding','compact')

nexttile
plot_with_delta(t, data0(:,25), data1(:,25), del, 'Yaw rate [rad/s]', c0, c1, cd, lg)
title('Yaw rate')

nexttile
plot_with_delta(t, data0(:,24), data1(:,24), del, 'a_y [m/s^2]', c0, c1, cd, lg)
title('Lateral acceleration')

nexttile
plot_with_delta(t, gradient(data0(:,25), dt), gradient(data1(:,25), dt), del, ...
                'Yaw acceleration [rad/s^2]', c0, c1, cd, lg)
title('Yaw acceleration')

nexttile
plot_pair(t, data0(:,22), data1(:,22), 'Lateral velocity [m/s]', c0, c1, lg)
title('Lateral velocity')

%% 2. Slip
figure('Name','Relaxation length: slip')
tiledlayout(2,2,'TileSpacing','compact','Padding','compact')

nexttile
plot_pair(t, rad2deg(data0(:,17)), rad2deg(data1(:,17)), '\alpha_{fr} [deg]', c0, c1, lg)
title('Slip angle front right')

nexttile
plot_pair(t, rad2deg(data0(:,19)), rad2deg(data1(:,19)), '\alpha_{rr} [deg]', c0, c1, lg)
title('Slip angle rear right')

nexttile
plot_pair(t, data0(:,15), data1(:,15), 's_{rr} [-]', c0, c1, lg)
title('Longitudinal slip rear right')

nexttile
plot_pair(t, data0(:,16), data1(:,16), 's_{rl} [-]', c0, c1, lg)
title('Longitudinal slip rear left')

%% 3. Tyre force build-up and torque-vectoring yaw moment
figure('Name','Relaxation length: tyre forces')
tiledlayout(3,1,'TileSpacing','compact','Padding','compact')

nexttile
plot(t, data1(:,27), 'k', 'LineWidth', 1.5); hold on
plot(t, data1(:,9), '--', 'Color', c1, 'LineWidth', 1.5)
grid on, axis tight, ylim padded, ylabel('F_{y,fr} [N]')
legend('Steady-state F^*', 'Transient F', 'Location', 'best')
title('Lateral force build-up, front right tyre')

nexttile
plot(t, data1(:,30), 'k', 'LineWidth', 1.5); hold on
plot(t, data1(:,7), '--', 'Color', c1, 'LineWidth', 1.5)
grid on, axis tight, ylim padded, ylabel('F_{x,rr} [N]')
legend('Steady-state F^*', 'Transient F', 'Location', 'best')
title('Longitudinal force build-up, rear right tyre')

nexttile
Mz0 = (data0(:,7) - data0(:,8)) * tr/2;
Mz1 = (data1(:,7) - data1(:,8)) * tr/2;
plot_with_delta(t, Mz0, Mz1, del, 'M_{z,TV} [Nm]', c0, c1, cd, lg)
% Commanded torque-vectoring yaw moment (feedforward, same in both runs)
T_base = inputs.T(2,1:end-1).'/2;                                   % base torque per rear wheel
dT_cmd = min(max(vehicle_param.K_tv*inputs.delta(1,1:end-1).', -T_base), T_base);
Mz_cmd = 2*dT_cmd/vehicle_param.r_w * tr/2;
yyaxis left
plot(t, Mz_cmd, 'k-.', 'LineWidth', 1.2)
legend([lg, {'M_{z,TV} commanded', '\delta'}], 'Location', 'best')

title('Yaw moment from rear longitudinal forces')
xlabel('Time [s]')


%% 4. Trajectory
figure('Name','Relaxation length: trajectory')
tiledlayout(2,1,'TileSpacing','compact','Padding','compact')

nexttile
plot(X0(1,:), X0(2,:), 'Color', c0, 'LineWidth', 1.5); hold on
plot(X1(1,:), X1(2,:), '--', 'Color', c1, 'LineWidth', 1.5)
grid on, axis tight, ylim padded
ylabel('Y [m]'), legend(lg, 'Location', 'best')
title('Trajectory')

nexttile
Y1_on_X0 = interp1(X1(1,:), X1(2,:), X0(1,:), 'linear', NaN);
plot(X0(1,:), Y1_on_X0 - X0(2,:), 'k', 'LineWidth', 1.5)
grid on, axis tight, ylim padded
xlabel('X [m]'), ylabel('\Delta Y [m]')
title('Lateral deviation (\sigma = 0.5 m) - (\sigma = 0)')

%% Torque vercotirng check
dT_cmd = min(max(vehicle_param.K_tv*inputs.delta(1,1:end-1).', -100), 100);  % per wheel
Mz_cmd = 2*dT_cmd/vehicle_param.r_w * vehicle_param.tr/2;
plot(t, Mz_cmd, 'k:', 'LineWidth', 1.2)   % add to the M_z,TV tile
end

%% ---------------- Local helper functions ----------------
function plot_pair(t, y0, y1, ylab, c0, c1, lg)
plot(t, y0, '-',  'Color', c0, 'LineWidth', 1.5); hold on
plot(t, y1, '--', 'Color', c1, 'LineWidth', 1.5)
grid on, axis tight, ylim padded
xlabel('Time [s]'), ylabel(ylab)
legend(lg, 'Location', 'best')
end

function plot_with_delta(t, y0, y1, del, ylab, c0, c1, cd, lg)
yyaxis left
plot(t, y0, '-',  'Color', c0, 'LineWidth', 1.5); hold on
plot(t, y1, '--', 'Color', c1, 'LineWidth', 1.5)
ylabel(ylab), ylim padded
yyaxis right
plot(t, del, ':', 'Color', cd, 'LineWidth', 1.2)
ylabel('\delta [deg]'), ylim padded
ax = gca;  ax.YAxis(1).Color = 'k';  ax.YAxis(2).Color = cd;
grid on, xlim([t(1) t(end)]), xlabel('Time [s]')
legend([lg, {'\delta'}], 'Location', 'best')
end