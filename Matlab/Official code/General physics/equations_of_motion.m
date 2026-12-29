function    [dX, data] = equations_of_motion(vehicle_param, inputs, X, dX_old, k)
%
% This file solves the equations of motion with respect to the acceleration
% in order to determine dX. Other interesting variables can be stored in
% 'data'. 
%
%   dX = [velocity;
%         acceleration]
%          

% X = [x, y, phi, phi_fr, phi_fl, phi_rr, phi_rl, x_dot, y_dot, phi_dot, omega_fr, omega_fl, omega_rr, omega_rl]

%% Initialize dX:
% dX = zeros(vehicle_param.n_dofs*2,1);

dofs = vehicle_param.n_dofs;
dX = zeros(2*dofs + vehicle_param.n_tyre_states,1);
g = 9.81;
delta = inputs.delta(k);
%% Velocity equals the velocity from the previous time-step:
% dX(1:dofs) = X(dofs+1:end); %no relax. length
dX(1:dofs) = X(dofs+1:dofs*2); % with relax. length


%% Add intermediate calculations to determine necessary forces (eg. tyre-forces)
% Projections of the velocities:
phi = X(3);
dphidt = X(vehicle_param.n_dofs+3);


V_long =  X(8)*cos(phi) + X(9)*sin(phi); %velocities in xyz -> x'y'
V_lat  = -X(8)*sin(phi) + X(9)*cos(phi);

% Calculate aerodynamics forces:
F_aero = 0.5 * vehicle_param.rho_air * vehicle_param.Cv * vehicle_param.A_front * V_long * abs(V_long);

% Calculate wheel velocities:
[V_fr, V_fl, V_rr, V_rl] = get_wheel_velocities(vehicle_param, inputs, X, k); 

% Calculate longitudinal slip:
[s_fr, sign_Fx_fr] = calc_slip(V_fr(1), X(11) * vehicle_param.r_w);
[s_fl, sign_Fx_fl] = calc_slip(V_fl(1), X(12) * vehicle_param.r_w);
[s_rr, sign_Fx_rr] = calc_slip(V_rr(1), X(13) * vehicle_param.r_w);
[s_rl, sign_Fx_rl] = calc_slip(V_rl(1), X(14) * vehicle_param.r_w);
% Calculate normal forces:
a_x_local_old = dX_old(dofs+1)*cos(phi) + dX_old(dofs+2)*sin(phi);
a_y_local_old = - dX_old(dofs+1)*sin(phi) + dX_old(dofs+2)*cos(phi);

Fn_f = (vehicle_param.b*vehicle_param.M*g - vehicle_param.h*vehicle_param.M*a_x_local_old - vehicle_param.h_aero*F_aero) / (vehicle_param.a + vehicle_param.b);
Fn_r = (vehicle_param.a*vehicle_param.M*g + vehicle_param.h*vehicle_param.M*a_x_local_old + vehicle_param.h_aero*F_aero) / (vehicle_param.a + vehicle_param.b);

Fn_fr = Fn_f/2 + vehicle_param.M*a_y_local_old*vehicle_param.h/vehicle_param.tf*vehicle_param.b/(vehicle_param.a + vehicle_param.b);
Fn_fl = Fn_f/2 - vehicle_param.M*a_y_local_old*vehicle_param.h/vehicle_param.tf*vehicle_param.b/(vehicle_param.a + vehicle_param.b);
Fn_rr = Fn_r/2 + vehicle_param.M*a_y_local_old*vehicle_param.h/vehicle_param.tr*vehicle_param.a/(vehicle_param.a + vehicle_param.b);
Fn_rl = Fn_r/2 - vehicle_param.M*a_y_local_old*vehicle_param.h/vehicle_param.tr*vehicle_param.a/(vehicle_param.a + vehicle_param.b);


% Calculate tyre forces:
[F_fr] = tyre_model_Dugoff(Fn_fr, V_fr(3), s_fr, vehicle_param.mu, vehicle_param.Cx_f, vehicle_param.Cy_f, sign_Fx_fr);
[F_fl] = tyre_model_Dugoff(Fn_fl, V_fl(3), s_fl, vehicle_param.mu, vehicle_param.Cx_f, vehicle_param.Cy_f, sign_Fx_fl);
[F_rr] = tyre_model_Dugoff(Fn_rr, V_rr(3), s_rr, vehicle_param.mu, vehicle_param.Cx_r, vehicle_param.Cy_r, sign_Fx_rr);
[F_rl] = tyre_model_Dugoff(Fn_rl, V_rl(3), s_rl, vehicle_param.mu, vehicle_param.Cx_r, vehicle_param.Cy_r, sign_Fx_rl);

%% Relaxation length: first-order lag on the tyre forces
% Steady-state (target) tyre forces from Dugoff: [Fx; Fy] per tyre
% Steady-state (target) tyre forces from Dugoff: [Fx; Fy] per tyre
F_ss = [reshape(F_fr(1:2), 2, 1);
        reshape(F_fl(1:2), 2, 1);
        reshape(F_rr(1:2), 2, 1);
        reshape(F_rl(1:2), 2, 1)];                    % 8x1          % 8x1

idx = 2*dofs + (1:8);                                 % indices of tyre-force states
if vehicle_param.relax
    F_tr  = X(idx);                                   % transient (lagged) forces
    Vx    = abs([V_fr(1); V_fr(1); V_fl(1); V_fl(1); ...
                 V_rr(1); V_rr(1); V_rl(1); V_rl(1)]);
    sigma = repmat([vehicle_param.sigma_x; vehicle_param.sigma_y], 4, 1);
    dX(idx) = Vx ./ sigma .* (F_ss - F_tr);           % sigma/|Vx| * dF/dt = F* - F
    % Use the lagged forces in the equations of motion
    F_fr = F_tr(1:2);  F_fl = F_tr(3:4);
    F_rr = F_tr(5:6);  F_rl = F_tr(7:8);
end

%% Torque Vectoring (Closed-loop Yaw-Rate Tracking)
T_base = inputs.T(2, k) / 2;   % 100 Nm per rear wheel (200 Nm total)

% Reference yaw rate: mildly understeered / neutral bicycle model, friction-bounded
r_ref_raw = (V_long / (vehicle_param.L + vehicle_param.K_us_des * V_long^2)) * delta;
r_max     = 0.85 * vehicle_param.mu * g / max(abs(V_long), 1.0);
r_ref     = sign(r_ref_raw) * min(abs(r_ref_raw), r_max);

if vehicle_param.TV
    % K_tv now acts as yaw-rate feedback gain Kp [Nm / (rad/s)]
    % Typical tuning range: 500 to 2500 Nm/(rad/s)
    dT_raw = vehicle_param.K_tv * (r_ref - dphidt);
    dT_max = 250;              % [Nm] symmetric limit (use 100 for active diff, ~250 for dual e-motors)
    dT     = max(-dT_max, min(dT_max, dT_raw));
else
    dT = 0;
end

T_rl = T_base - dT;
T_rr = T_base + dT;            % T_rl + T_rr = 2*T_base = 200 Nm always conserved
%% Acceleration is determined from the force-equilibrium of the system
F_fr_local = zeros(2, 1);
F_fr_local(1) = F_fr(1)*cos(delta) - F_fr(2)*sin(delta); % Longitudinal projection
F_fr_local(2) = F_fr(1)*sin(delta) + F_fr(2)*cos(delta); % Lateral projection

F_fl_local = zeros(2, 1);
F_fl_local(1) = F_fl(1)*cos(delta) - F_fl(2)*sin(delta); % Longitudinal projection
F_fl_local(2) = F_fl(1)*sin(delta) + F_fl(2)*cos(delta); % Lateral projection

a_x_local = (F_fr_local(1) + F_fl_local(1) + F_rr(1) + F_rl(1) - F_aero) / vehicle_param.M; % Local longitudinal acceleration
a_y_local = (F_fr_local(2) + F_fl_local(2) + F_rr(2) + F_rl(2)) / vehicle_param.M;          % Local lateral acceleration


% Project local accelerations back to the global frame:
dX(dofs+1)  = a_x_local*cos(phi) - a_y_local*sin(phi); 
dX(dofs+2)  = a_x_local*sin(phi) + a_y_local*cos(phi); 
dX(dofs+3) = ((F_fr_local(2) + F_fl_local(2))*vehicle_param.a ...
            - (F_rr(2) + F_rl(2))*vehicle_param.b ...
            + (F_fr_local(1) - F_fl_local(1))*vehicle_param.tf/2 ...
            + (F_rr(1) - F_rl(1))*vehicle_param.tr/2) / vehicle_param.Izz;
dX(dofs+4)  = (inputs.T(1, k)/2 - F_fr(1)*vehicle_param.r_w) / vehicle_param.I_w; %phi_fr_dotdot
dX(dofs+5)  = (inputs.T(1, k)/2 - F_fl(1)*vehicle_param.r_w) / vehicle_param.I_w; %phi_fl_dotdot
dX(dofs+6) = (T_rr - F_rr(1)*vehicle_param.r_w) / vehicle_param.I_w; %phi_rr_dotdot
dX(dofs+7) = (T_rl - F_rl(1)*vehicle_param.r_w) / vehicle_param.I_w; %phi_rl_dotdot


%% Additional interesting data can be stored in data:
data( 1, 1) = Fn_fr;   % Normal force front right tire
data( 2, 1) = Fn_fl;   % Normal force front left tire
data( 3, 1) = Fn_rr;   % Normal force rear right tire
data( 4, 1) = Fn_rl;   % Normal force rear left tire
data( 5, 1) = F_fr(1); % Longitudinal force front right tire
data( 6, 1) = F_fl(1); % Longitudinal force front left tire
data( 7, 1) = F_rr(1); % Longitudinal force rear right tire
data( 8, 1) = F_rl(1); % Longitudinal force rear left tire
data( 9, 1) = F_fr(2); % Lateral force front right tire
data(10, 1) = F_fl(2); % Lateral force front left tire
data(11, 1) = F_rr(2); % Lateral force rear right tire
data(12, 1) = F_rl(2); % Lateral force rear left tire
data(13, 1) = s_fr;    % Longitudinal slip front right tire
data(14, 1) = s_fl;    % Longitudinal slip front left tire
data(15, 1) = s_rr;    % Longitudinal slip rear right tire
data(16, 1) = s_rl;    % Longitudinal slip rear left tire
data(17, 1) = V_fr(3); % Lateral slip angle front right tire
data(18, 1) = V_fl(3); % Lateral slip angle front left tire
data(19, 1) = V_rr(3); % Lateral slip angle rear right tire
data(20, 1) = V_rl(3); % Lateral slip angle rear left tire
data(21, 1) = V_long;  %longitudinal velocity
data(22, 1) = V_lat;   % Lateral velocity
data(23, 1) = a_x_local;   % local longitudinal acceleration [m/s^2]
data(24, 1) = a_y_local;   % local lateral acceleration [m/s^2]
data(25, 1) = dphidt;      % yaw rate [rad/s]
data(26:33, 1) = F_ss;     % steady-state target forces [Fx_fr Fy_fr Fx_fl Fy_fl Fx_rr Fy_rr Fx_rl Fy_rl]
data(34, 1) = r_ref;           % reference yaw rate [rad/s]
data(35, 1) = T_rr;            % rear right wheel torque [Nm]
data(36, 1) = T_rl;            % rear left wheel torque [Nm]
end