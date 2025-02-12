% simulate_quadrotor.m
% Planar quadrotor physics simulation and control script.
function simulate_quadrotor()

clc; clear; close all;
addpath('src'); % Add source directory to MATLAB path

% --- Configuration ---
config.drone.mass = 0.28;
config.drone.gravity = 9.81;
config.drone.arm_length = 0.086;
config.drone.Ixx = 0.00025;
config.drone.height = 0.05;

% Controller Gains
config.gains.Kp_y = 20;   config.gains.Kd_y = 3;
config.gains.Kp_z = 200;  config.gains.Kd_z = 100;
config.gains.Kp_phi = 400; config.gains.Kd_phi = 20;

% Simulation settings
config.sim.duration = 5.0; 
config.sim.t_step = 0.01;
config.sim.fps_dt = 0.05; 
config.sim.num_frames = config.sim.duration / config.sim.fps_dt;
config.sim.multiplier = config.sim.fps_dt / config.sim.t_step;

% Choose trajectory: 'figure8', 'sine', 'line', 'diamond', 'step'
selected_path = 'figure8';

% --- Initial Conditions ---
target_init = TrajectoryGenerator.compute_target(selected_path, 0);
% State vector: [y; y_dot; z; z_dot; phi; phi_dot]
state_init = [target_init.pos(1); target_init.vel(1); target_init.pos(2); target_init.vel(2); 0; 0];

% --- ODE Solving ---
t_span = 0 : config.sim.t_step : (config.sim.duration - config.sim.t_step);
[t_sim, state_history] = ode45(@(t, state) quadrotor_dynamics(t, state, selected_path, config), t_span, state_init);

% --- Visualization ---
visualize_trajectory(t_sim, state_history, selected_path, config);

end
