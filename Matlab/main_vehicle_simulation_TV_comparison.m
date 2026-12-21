
%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Main Vehicle Simulation %
%%%%%%%%%%%%%%%%%%%%%%%%%%%
%
% This is the main file for the simulation of a vehicle system. 
% In this file all parameters and inputs are defined, the integration
% algorithm is called and the results are post-processed. 

clc
close all
clear all

projectRoot = fileparts(mfilename('fullpath'));     % folder where this script is stored
addpath(genpath(projectRoot));                      % add that folder and all subfolders to the path


%% Define vehicle parameters:
vehicle_param = set_vehicle_param;


%% Define simulation inputs:
inputs = set_inputs(vehicle_param);


%% Perform time-integration of vehicle system over inputs:
% [X, data] = time_integration(vehicle_param, inputs); 

%% Sweep K_tv values and compare
K_tv_values = [0, 200, 500, 1000, 2000];  % [Nm/rad] (0 = TV disabled)

vehicle_param.TV    = true;               % ensure TV branch is active
vehicle_param.relax = false;               % keep relaxation consistent across runs

n_cases  = numel(K_tv_values);
X_all    = cell(1, n_cases);
data_all = cell(1, n_cases);

for i = 1:n_cases
    vehicle_param.K_tv = K_tv_values(i);
    [X_all{i}, data_all{i}] = time_integration(vehicle_param, inputs);
end

compare_K_tv(X_all, data_all, K_tv_values, vehicle_param, inputs);


%% Post-process results: 
% post_processing(X1, data1, vehicle_param, inputs);