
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

% For comparing with and without relax. length
vehicle_param.relax = false;
[X0, data0] = time_integration(vehicle_param, inputs);

vehicle_param.relax = true;
[X1, data1] = time_integration(vehicle_param, inputs);

compare_relaxation(X0, data0, X1, data1, vehicle_param, inputs);


%% Post-process results: 
post_processing(X1, data1, vehicle_param, inputs);