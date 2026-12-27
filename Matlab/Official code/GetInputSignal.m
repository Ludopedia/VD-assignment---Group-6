function [delta, t] = GetInputSignal(dt, ratio)
%
% This function generates the steering angle at the wheels (delta in
% radians) for the assignment. The loaded data is the steering angle at the
% steering wheel, which means that the ratio of the steering mechanism
% needs to be taken into account. This function also generates the
% time-vector (t in seconds), and the user can select the
% time-sampling-rate (dt in seconds) which is used.

% Load data from Excel-file
Input = readmatrix('GetInputSignal.xlsx');

% Extract time signal & steering wheel input from Input
t_input = Input(:, 1);
delta_SteeringWheel_input = Input(:, 2) * pi/180;

% Define time signal & steering wheel input for simulation
t = (0:dt:6);
delta_SteeringWheel = interp1(t_input, delta_SteeringWheel_input, t);

% Compute steering angle at the wheels
delta = ratio * delta_SteeringWheel;

end