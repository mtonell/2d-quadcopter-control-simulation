function state_derivative = quadrotor_dynamics(t, current_state, path_name, config)
% Computes the state derivatives for the planar quadrotor.

% Extract states from [y; y_dot; z; z_dot; phi; phi_dot]
pos_y  = current_state(1);
vel_y  = current_state(2);
pos_z  = current_state(3);
vel_z  = current_state(4);
angle  = current_state(5);
rate   = current_state(6);

% Get target kinematics
target = TrajectoryGenerator.compute_target(path_name, t);

% --- Position Control (PD) ---
err_y = target.pos(1) - pos_y;
err_y_dot = target.vel(1) - vel_y;
err_z = target.pos(2) - pos_z;
err_z_dot = target.vel(2) - vel_z;

% Calculate desired accelerations via PD control
acc_y_cmd = target.acc(1) + config.gains.Kd_y * err_y_dot + config.gains.Kp_y * err_y;
acc_z_cmd = target.acc(2) + config.gains.Kd_z * err_z_dot + config.gains.Kp_z * err_z;

% --- Thrust and Attitude Control ---
% Required thrust to maintain altitude and execute z-acceleration
thrust = config.drone.mass * (config.drone.gravity + acc_z_cmd);

% Required roll angle to achieve y-acceleration
target_angle = -(1 / config.drone.gravity) * acc_y_cmd;

% We assume the desired angular velocity and acceleration are derived from the target angle
target_rate = -(1 / config.drone.gravity) * (config.gains.Kd_y * target.acc(1) + config.gains.Kp_y * err_y_dot);
target_accel = -(1 / config.drone.gravity) * (config.gains.Kp_y * target.acc(1));

% Torque PD controller
err_phi = target_angle - angle;
err_rate = target_rate - rate;

torque = config.drone.Ixx * (target_accel + config.gains.Kd_phi * err_rate + config.gains.Kp_phi * err_phi);

% --- System Physics (State-Space) ---
state_derivative = zeros(6,1);
state_derivative(1) = vel_y;
state_derivative(2) = -(thrust * sin(angle)) / config.drone.mass;
state_derivative(3) = vel_z;
state_derivative(4) = (thrust * cos(angle)) / config.drone.mass - config.drone.gravity;
state_derivative(5) = rate;
state_derivative(6) = torque / config.drone.Ixx;

end
