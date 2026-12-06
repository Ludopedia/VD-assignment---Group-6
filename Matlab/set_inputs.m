function inputs = set_inputs(vehicle_param)
%
% This function is for defining the inputs for the time-simulation in a structure
% 'inputs'. This always has to include the time-vector and the time-step.  
%

% Obligatory time information:
inputs.dt = 0.001;
inputs.time = (0:inputs.dt:15);


% Other inputs are dependent on the model used. (eg. steering angle, engine
% torque, ...)

% Wheel Torque:
inputs.T = ones(2, length(inputs.time))*300;


% Inclination of road:
inputs.inclin_angle = 0*pi/180; % [rad]

% Steering angle:
% inputs.delta = ones(size(inputs.time))*pi/12;
inputs.delta = GetInputSignal(inputs.dt, vehicle_param.ratio);

end