function vehicle_param = set_vehicle_param(relax)
%
% This function is for defining the vehicle parameters in a structure
% 'vehicle_param'. 

% Set number of degrees-of-freedom for the model:
vehicle_param.n_dofs = 7;

% Different simulation cases
vehicle_param.TV = false;

%% Relaxation lentgh parameters
vehicle_param.relax   = relax;   % switch on/off for the comparison
vehicle_param.sigma_x = 0.5;    % longitudinal relaxation length [m]
vehicle_param.sigma_y = 0.5;    % lateral relaxation length [m]
if vehicle_param.relax
    vehicle_param.n_tyre_states = 8;% extra states 4 real longitudinal slips and 4 real/effective lateral slips
else 
    vehicle_param.n_tyre_states = 0;
end 

% Define additional system parameters:
vehicle_param.M = 1500; % vehicle mass [kg]
vehicle_param.Izz = 2058; % vehicle moment of inertia [kgm²]
vehicle_param.L = 3.18; % Wheel base [m]
vehicle_param.h = 0.5;  % cog heigth wrt wheel axle [m]
vehicle_param.a = 1.609;  % Distance between front axle and cog [m] (adapted)
vehicle_param.b = vehicle_param.L-vehicle_param.a;

% Aerodynamic data
vehicle_param.h_aero = 0.4; % height of aerodynamic center [m]
vehicle_param.Cv = 0.3; % Aerodynamics drag coefficient [Ns²/(m.kg)]
vehicle_param.A_front = 1.9; % frontal surface area [m²]
vehicle_param.rho_air = 1.3; % density of air [kg/m³]

% Tyre data
vehicle_param.r_w = 0.3; % wheel radius [m]
vehicle_param.I_w = 25; % Moment of inertia for wheel [kgm²]
vehicle_param.Cx_f = 1.3e5; % longitudinal tyre-stiffness front wheels
vehicle_param.Cy_f = 3e4; % lateral tyre-stiffness front wheels
vehicle_param.Cx_r = 1.3e5; % longitudinal tyre-stiffness rear wheels
vehicle_param.Cy_r = 3e4; % lateral tyre-stiffness rear wheels
vehicle_param.mu = 1; % friction constant between wheel-road [/]

% Vehicle data
vehicle_param.tf = 1.8; % Track width of the front axle [m]
vehicle_param.tr = 1.8; % Track width of the rear axle [m]

vehicle_param.ratio = 2/3; % steering ratio
vehicle_param.K_tv = 200;
vehicle_param.K_us_des  = 0.005;             % desired understeer gradient [s^2/m^2] (0 = neutral steer)
vehicle_param.dT_max = 250;

end