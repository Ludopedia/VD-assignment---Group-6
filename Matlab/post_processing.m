function [] = post_processing(X, data, vehicle_param, inputs)
%
% This function is for post_processing the information form the
% time-integration. 

%% Animation
for k = 1:0.1/inputs.dt:length(inputs.time)
    
    p(:,1) = [X(1,k) + cos(X(3,k))*vehicle_param.a; ...
              X(2,k) + sin(X(3,k))*vehicle_param.a]; 
    p(:,2) = [X(1,k) ; X(2,k)];     
    p(:,3) = [X(1,k) - cos(X(3,k))*vehicle_param.b; ...
              X(2,k) - sin(X(3,k))*vehicle_param.b];
    
    Fw (:,1) = [X(1,k) + cos(X(3,k))*vehicle_param.a;  ...
                X(2,k) + sin(X(3,k))*vehicle_param.a];
    Fw (:,2) = [X(1,k) + cos(X(3,k))*vehicle_param.a ...
                       + cos(X(3,k)+inputs.delta(1,k))*vehicle_param.r_w; ...
                X(2,k) + sin(X(3,k))*vehicle_param.a ...
                       + sin(X(3,k)+inputs.delta(1,k))*vehicle_param.r_w];
    Fw (:,3) = [X(1,k) + cos(X(3,k))*vehicle_param.a ...
                       - cos(X(3,k)+inputs.delta(1,k))*vehicle_param.r_w; ...
                X(2,k) + sin(X(3,k))*vehicle_param.a ...
                       - sin(X(3,k)+inputs.delta(1,k))*vehicle_param.r_w];
    
    Rw (:,1) = [X(1,k) - cos(X(3,k))*vehicle_param.b ...
                       + cos(X(3,k))*vehicle_param.r_w; ...
                X(2,k) - sin(X(3,k))*vehicle_param.b ...
                       + sin(X(3,k))*vehicle_param.r_w];
    Rw (:,2) = [X(1,k) - cos(X(3,k))*vehicle_param.b ...
                       - cos(X(3,k))*vehicle_param.r_w; ...
                X(2,k) - sin(X(3,k))*vehicle_param.b ...
                       - sin(X(3,k))*vehicle_param.r_w];
    
    figure(123)
    clf
    plot(X( 1,:) , X( 2,:) , 'k--', 'linewidth', 1); hold on;
    plot(p( 1,:)', p( 2,:)', 'b', ...
         Fw(1,:)', Fw(2,:)', 'g', ...
         Rw(1,:)', Rw(2,:)', 'r', 'linewidth', 2);
    axis equal;
    xlim([min(X(1,:)) - vehicle_param.L, ...
          max(X(1,:)) + vehicle_param.L]);
    ylim([min(X(2,:)) - vehicle_param.L, ...
          max(X(2,:)) + vehicle_param.L]);
    title('Animation')
    
end

%% Position and wheel speed
figure('Name','Position and wheel speed')
subplot(3,1,1);
plot(inputs.time, cumsum((X(8,:).*cos(X(3,:)) + X(9,:).*sin(X(3,:)))*inputs.dt), 'linewidth', 2);
hold on;
plot(inputs.time, X(4,:)*vehicle_param.r_w, 'g', 'linewidth', 2);
plot(inputs.time, X(5,:)*vehicle_param.r_w, 'g', 'linewidth', 2);
plot(inputs.time, X(6,:)*vehicle_param.r_w, 'g', 'linewidth', 2);
plot(inputs.time, X(7,:)*vehicle_param.r_w, 'g', 'linewidth', 2);
axis tight, xlabel('time [s]'), ylabel('X(1) [m]');
legend('COG', 'Front right wheel travel', 'Front left wheel travel', ...
       'Rear right wheel travel', 'Rear left wheel travel');
subplot(3,1,2);
plot(inputs.time, X(11,:), 'linewidth', 2);
hold on;
plot(inputs.time, X(12,:), 'linewidth', 2);
plot(inputs.time, X(13,:), 'linewidth', 2);
plot(inputs.time, X(14,:), 'linewidth', 2);
axis tight, xlabel('time [s]'), ylabel('\omega [rad/s]');
legend('front right wheel', 'front left wheel', 'rear right wheel', 'rear left wheel');
subplot(3,1,3)
plot(inputs.time, X(3,:), 'linewidth', 2);
axis tight, xlabel('time [s]'), ylabel('Phi [rad]');

%% Wheel slip
figure('Name','Wheel slip')
subplot(2,1,1)
plot(inputs.time(1:end-1), data(:,13), 'linewidth', 2);
hold on;
plot(inputs.time(1:end-1), data(:,14), 'linewidth', 2);
plot(inputs.time(1:end-1), data(:,15), 'linewidth', 2);
plot(inputs.time(1:end-1), data(:,16), 'linewidth', 2);
axis tight, xlabel('time [s]'), ylabel('s [-]');
legend('front right wheel', 'front left wheel', 'rear right wheel', 'rear left wheel');
subplot(2,1,2);
plot(inputs.time(1:end-1), data(:,17), 'linewidth', 2);
hold on;
plot(inputs.time(1:end-1), data(:,18), 'linewidth', 2);
plot(inputs.time(1:end-1), data(:,19), 'linewidth', 2);
plot(inputs.time(1:end-1), data(:,20), 'linewidth', 2);
axis tight, xlabel('time [s]'), ylabel('\beta [rad]');

%% Tire forces
figure('Name','Tyre forces')
subplot(1,2,1);
plot(inputs.time(1:end-1), data(:,5 ), '-' , 'linewidth', 2, 'Color', [0 0.4470 0.7410]);
hold on;
plot(inputs.time(1:end-1), data(:,9 ), '-' , 'linewidth', 2, 'Color', [0.8500 0.3250 0.0980]);
plot(inputs.time(1:end-1), sqrt(data(:,5 ).^2 + data(:,9 ).^2), '-' , 'linewidth', 2, 'Color', [0.9290 0.6940 0.1250]);
plot(inputs.time(1:end-1), data(:,1)*vehicle_param.mu, '-' , 'linewidth', 2, 'Color', [0.4940 0.1840 0.5560]);
plot(inputs.time(1:end-1), data(:,6 ), '--', 'linewidth', 2, 'Color', [0 0.4470 0.7410]);
plot(inputs.time(1:end-1), data(:,10), '--', 'linewidth', 2, 'Color', [0.8500 0.3250 0.0980]);
plot(inputs.time(1:end-1), sqrt(data(:,6 ).^2 + data(:,10).^2), '--', 'linewidth', 2, 'Color', [0.9290 0.6940 0.1250]);
plot(inputs.time(1:end-1), data(:,2)*vehicle_param.mu, '--', 'linewidth', 2, 'Color', [0.4940 0.1840 0.5560]);
axis tight, xlabel('time [s]'), ylabel('F_{front} [-]');
legend('Longitudinal - right wheel', 'Lateral - right wheel', ...
       'Total - right wheel', 'Friction limit - right wheel', ...
       'Longitudinal - left wheel', 'Lateral - left wheel', ...
       'Total - left wheel', 'Friction limit - left wheel');
subplot(1,2,2);
plot(inputs.time(1:end-1), data(:,7 ), '-' , 'linewidth', 2, 'Color', [0 0.4470 0.7410]);
hold on;
plot(inputs.time(1:end-1), data(:,11), '-' , 'linewidth', 2, 'Color', [0.8500 0.3250 0.0980]);
plot(inputs.time(1:end-1), sqrt(data(:,7 ).^2 + data(:,11).^2), '-' , 'linewidth', 2, 'Color', [0.9290 0.6940 0.1250]);
plot(inputs.time(1:end-1), data(:,3)*vehicle_param.mu, '-' , 'linewidth', 2, 'Color', [0.4940 0.1840 0.5560]);
plot(inputs.time(1:end-1), data(:,8 ), '--', 'linewidth', 2, 'Color', [0 0.4470 0.7410]);
plot(inputs.time(1:end-1), data(:,12), '--', 'linewidth', 2, 'Color', [0.8500 0.3250 0.0980]);
plot(inputs.time(1:end-1), sqrt(data(:,8 ).^2 + data(:,12).^2), '--', 'linewidth', 2, 'Color', [0.9290 0.6940 0.1250]);
plot(inputs.time(1:end-1), data(:,4)*vehicle_param.mu, '--', 'linewidth', 2, 'Color', [0.4940 0.1840 0.5560]);
axis tight, xlabel('time [s]'), ylabel('F_{rear} [-]');

%% Energy
energy = 0.5 * ( (X(8,:).^2 + X(9,:).^2)*vehicle_param.M + ...
                 X(10,:).^2*vehicle_param.Izz            + ...
                 (X(11,:).^2 + X(12,:).^2 + X(13,:).^2 + X(14,:).^2) * ...
                 vehicle_param.I_w);

figure
plot(inputs.time, energy, 'linewidth', 2);
axis tight, xlabel('t [s]'), ylabel('Energy [J]');

%% Longitudinal velocity comparison

delta_SteeringWheel = inputs.delta / vehicle_param.ratio;

% Extract time signal and velocity from Simcenter NX
InputX = readmatrix('x_velocity_newspring1.csv');
t_sim = InputX(:, 1);
V_sim = InputX(:, 2)/1000;


figure('Name','Longitudinal Velocity and Steering Angle')
hold on;
% Left axis: Longitudinal velocity
yyaxis left
plot(inputs.time(1:end-1), data(:,21), 'b', 'LineWidth', 2);
hold on;
plot(t_sim, V_sim, 'g', 'LineWidth', 2);

ylabel('Longitudinal velocity [m/s]');
ylim padded

% Right axis: Steering angle
yyaxis right
plot(inputs.time(1:end-1), rad2deg(delta_SteeringWheel(1,1:end-1)), ...
    'r', 'LineWidth', 2);

ylabel('Steering angle [deg]');

% General formatting
xlabel('Time [s]');
title('Longitudinal Velocity and Steering Angle');
legend('Longitudinal velocity MATLAB', ...
       'Longitudinal velocity Simcenter', ...
       'Steering angle', ...
       'Location', 'best');

grid on;
axis tight


%% Lateral velocity comparison

delta_SteeringWheel = inputs.delta / vehicle_param.ratio;

% Extract time signal and velocity from Simcenter NX
InputY = readmatrix('y_velocity_newspring.csv');
t_sim = InputY(:, 1);
V_sim = -InputY(:, 2)/1000;

figure('Name','Lateral Velocity and Steering Angle')
hold on;
% Left axis: Lateral velocity
yyaxis left
plot(inputs.time(1:end-1), data(:,22), 'b', 'LineWidth', 2);
hold on;
plot(t_sim, V_sim, 'g', 'LineWidth', 2);

ylabel('Lateral velocity [m/s]');
ylim padded

% Right axis: Steering angle
yyaxis right
plot(inputs.time(1:end-1), rad2deg(delta_SteeringWheel(1,1:end-1)), ...
    'r', 'LineWidth', 2);

ylabel('Steering angle [deg]');

% General formatting
xlabel('Time [s]');
title('Lateral Velocity and Steering Angle');
legend('Lateral velocity MATLAB', ...
       'Lateral velocity Simcenter', ...
       'Steering angle', ...
       'Location', 'best');

grid on;
axis tight


%% Trajectory 

% Extract time signal and velocity from Simcenter NX
InputT = readmatrix('XY_trajectory_newspring1.csv');
X_sim = -InputT(:, 1)/1000;
Y_sim = InputT(:, 2)/1000;

figure('Name','Glogal Trajectory')
hold on;
% Left axis: Longitudinal velocity
yyaxis left
plot(X(1,1:end-1), X(2,1:end-1), 'b', 'LineWidth', 2);
hold on;
plot(X_sim, Y_sim, 'g', 'LineWidth', 2);

ylabel('Y [m]');
ylim padded

% General formatting
xlabel('X [m]');
title('Global Trajectory');
legend('MATLAB', ...
       'Simcenter', ...
       'Location', 'best');

grid on;
axis tight
%% Acceleration vs. friction limit
g   = 9.81;
t   = inputs.time(1:end-1);
ax  = data(:,23);
ay  = data(:,24);
r   = data(:,25);
u   = data(:,21);
del = inputs.delta(1,1:end-1).';

% Demanded lateral acceleration (linear bicycle model, steady state)
Caf = 2*vehicle_param.Cy_f;   Car = 2*vehicle_param.Cy_r;
L   = vehicle_param.a + vehicle_param.b;
K   = vehicle_param.M/L*(vehicle_param.b/Caf - vehicle_param.a/Car);
ay_dem = u.^2 .* del ./ (L + K*u.^2);

figure('Name','Acceleration vs friction limit')
plot(t, ay, 'b', 'LineWidth', 2); hold on
plot(t, hypot(ax, ay), 'k', 'LineWidth', 1.5)
plot(t, ay_dem, 'm--', 'LineWidth', 1.5)
plot(t, u.*r, 'c:', 'LineWidth', 1.5)
yline( vehicle_param.mu*g, 'r', 'LineWidth', 1.5)
yline(-vehicle_param.mu*g, 'r', 'LineWidth', 1.5)
grid on, xlabel('Time [s]'), ylabel('Acceleration [m/s^2]')
legend('a_y achieved', '|a| total', 'a_y demanded (linear)', 'u\cdotr', ...
       '\pm\mu g', 'Location', 'best')
title('Lateral acceleration vs. friction limit')

%% Tyre utilisation (friction circle)
eta = [hypot(data(:,5), data(:,9 ))./(vehicle_param.mu*data(:,1)), ...  % FR
       hypot(data(:,6), data(:,10))./(vehicle_param.mu*data(:,2)), ...  % FL
       hypot(data(:,7), data(:,11))./(vehicle_param.mu*data(:,3)), ...  % RR
       hypot(data(:,8), data(:,12))./(vehicle_param.mu*data(:,4))];     % RL

figure('Name','Tyre utilisation')
plot(t, eta, 'LineWidth', 1.5); hold on
yline(1, 'r--', 'Friction limit', 'LineWidth', 1.5)
grid on, xlabel('Time [s]'), ylabel('\eta = |F| / (\mu F_n) [-]')
legend('FR', 'FL', 'RR', 'RL', 'Location', 'best')
title('Tyre force utilisation')

vG = data(:,22);  r = data(:,25);  t = inputs.time(1:end-1);
figure; plot(t, vG, t, vG + vehicle_param.a*r, t, vG - vehicle_param.b*r, 'LineWidth', 1.5)
hold on; plot(t_sim, V_sim, 'g--', 'LineWidth', 1.5)
legend('COG', 'Front axle', 'Rear axle', 'Simcenter'); grid on
end