function inputs = set_inputs(vehicle_param)
%
% This function is for defining the inputs for the time-simulation in a structure
% 'inputs'. This always has to include the time-vector and the time-step.  
%

% Obligatory time information:
inputs.dt = 0.001;
inputs.time = (0:inputs.dt:6);


% Other inputs are dependent on the model used. (eg. steering angle, engine
% torque, ...)

% Wheel Torque:
% inputs.T = ones(2, length(inputs.time))*100;
inputs.T = [zeros(1, numel(inputs.time));
            200*ones(1, numel(inputs.time))];  % row 1 = front axle, row 2 = rear axle

% Inclination of road:
inputs.inclin_angle = 0*pi/180; % [rad]

% Steering angle:
% inputs.delta = ones(size(inputs.time))*pi/12;
inputs.delta = GetInputSignal(inputs.dt, vehicle_param.ratio);

%Initial velocity
inputs.V_ini = 15; %[m/s]

end