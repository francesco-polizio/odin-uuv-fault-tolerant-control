%This script is meant to set up the environment for the simulations.
%It also generates the test trajectory. Two options are available.
%Commenting the parts of the code at the end one can generate one
%trajectory or the other.
%Also current irrotational disturbances are set in this script.

clc;
clear;
close all;

%% Parameters
r=0.3116; %ODIN's radius %it is different from the paper. In this way
%it is slighlty buoyant

m=125; %ODIN's dry mass
zG=0.05; %distance of the Center of gravity (coincident with center of mass
% for the ODIN) from the Geometric center (coincident with Center of
% Buoyancy)

rho=1000; %density of water
rho_v=965; %average density of the AUV
g=9.81;
d_t=248; %translational quadratic damping factor
d_1=280; %angular quadratic damping factor
d_2=230; %angular linear damping factor

%needed for allocation matrix
R=0.381; %distance from the center of the vehicle to the vertical thruster's
%center

Rz=0.508; %radial distance from the center of the vehicle to the horizontal 
% thruster's center

%velocity vector of ocean current
v_c=[0.225,0.225,0.225,0,0,0]';
v_c=zeros(6,1);%to uncomment for the no current test
%% Dynamic model matrices

% inertia moments w.r. to the three principal inertia axes
Ixx=8*(pi*rho_v*r^5)/15;
Iyy=Ixx;
Izz=Ixx;

%rigid body inertia  
M_RB=[m 0 0 0 m*zG 0;
    0 m 0 -m*zG 0 0;
    0 0 m 0 0 0;
    0 -m*zG 0 Ixx 0 0;
    m*zG 0 0 0 Iyy 0;
    0 0 0 0 0 Izz];

%Added mass effect 
mA = (2/3) * pi * rho * r^3;
M_A = diag([mA, mA, mA, 0, 0, 0]);


%Coriolis matrix due to Rigid Body acceleration in Matlab function
%Added Coriolis terms in Matlab functions
%Damping matrix in matlab functions
%Since they all depend on velocity %for the added terms relative velocity
%is used to account for oceanic currents too

%% Motors

%thruster control matrix
s=sin(pi/4);

E=[s -s -s s 0 0 0 0;
    s s -s -s 0 0 0 0;
    0 0 0 0 -1 -1 -1 -1;
    0 0 0 0 R*s R*s -R*s -R*s;
    0 0 0 0 R*s -R*s -R*s R*s;
    Rz -Rz Rz -Rz 0 0 0 0]; %specifies thrusters' distribution geometry



%% Allocation controller gains
Kp = 100 * eye(6);
Kd = 10 * eye(6);

%% Desired trajectory generation #1
%check the desired trajectory initial conditions in Simulink
%They should be: [0,0,0]' and [1,0,0;0,1,0;0,0,1]

% Time parameters
t_movement = 140;      % The trajectory stops moving at 140s
t_simulation = 200;    % The simulation keeps running until 200
sampling_step = 0.001; 


[ts_eta_d, ts_eta_dot_d, ts_eta_ddot_d] = generate_trajectory_spiral(t_movement, t_simulation, sampling_step);

disp('Trajectory timeseries generated successfully in the workspace.');

%% Desired trajectory generation #2 (paper)
% %check the timings in simulink: simtime should be 400
% %check the desired trajectory initial conditions 
% %They should be: [2.5; 2.5; 0]' and rotz(pi/2)
% 
% % Time parameters
% t_movement = 360;      % The trajectory stops moving at 140s
% t_simulation = 400;    % The simulation keeps running until 200
% sampling_step = 0.001; 
% 
% 
% [ts_eta_d, ts_eta_dot_d, ts_eta_ddot_d] = generate_trajectory_paper(t_movement, t_simulation, sampling_step);
% 
% disp('Trajectory timeseries generated successfully in the workspace.');