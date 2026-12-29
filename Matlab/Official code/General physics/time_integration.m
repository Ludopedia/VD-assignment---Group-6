function [X, data] = time_integration(vehicle_param, inputs)
%
% [X, data] = time_integration(vehicle_param, inputs)
%
%   vehicle_param = parameters of simulated vehicle system
%   inputs = inputs for simulation
%
%   X = state variables (positions and velocities)
%   data = structure with interesting data for post-processing (eg.
%   slip-angles, forces)
%   
% This function performs the time integration of the vehicle system for the
% given inputs with a FORWARD EULER INTEGRATION. 

% Initialize state-space vector:
n_states = 2*vehicle_param.n_dofs + vehicle_param.n_tyre_states;   % 14 + 8 = 22 relaxation 
X  = zeros(n_states, length(inputs.time));
X(8,1) = inputs.V_ini;

X(11,1) = inputs.V_ini/vehicle_param.r_w;
X(12,1) = X(11,1);
X(13,1) = X(11,1);
X(14,1) = X(11,1);

dX = zeros(n_states, length(inputs.time));
dX(1,1) = inputs.V_ini;
dX(11,1) = inputs.V_ini/vehicle_param.r_w;
dX(12,1) = dX(11,1);
dX(13,1) = dX(11,1);
dX(14,1) = dX(11,1);

% Create waitbar to track simulation progress:
wbar = waitbar(0,'Simulation running. Please wait...');

% Define first estimate of state-space derivative vector
dX_Estim = dX(:,1);

% Loop over time for integration:
for k = 1:length(inputs.time)-1
    
    % Calculate change of variables from equations of motion:
    [dX(:,k), data(k,:)] = equations_of_motion(vehicle_param, inputs, ...
                                               X(:,k), dX_Estim, k);
    
    % Euler integration step:
    X(:,k+1) = X(:,k) + dX(:,k)*inputs.dt;

    % Save current state-sapce derivative vector as an estimate for next
    % time step
    dX_Estim = dX(:,k);
    
    % Update wait-bar:
    waitbar(k/length(inputs.time), wbar)

end

% Close waitbar:
close(wbar)

end