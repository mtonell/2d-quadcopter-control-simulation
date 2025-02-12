function visualize_trajectory(t_sim, state_history, path_name, config)

% Extract history mapping
% state = [y; y_dot; z; z_dot; phi; phi_dot]
y_hist = state_history(:,1);
z_hist = state_history(:,3);
phi_hist = state_history(:,5);
ydot_hist = state_history(:,2);
zdot_hist = state_history(:,4);

% Precompute references
num_frames = config.sim.num_frames;
ref_pts = nan(num_frames, 2);
for i = 1:num_frames
    tgt = TrajectoryGenerator.compute_target(path_name, i * config.sim.fps_dt);
    ref_pts(i,:) = tgt.pos';
end

t_fine = t_sim;
ref_fine = nan(length(t_fine), 3);
for i = 1:length(t_fine)
    tgt = TrajectoryGenerator.compute_target(path_name, t_fine(i));
    ref_fine(i,:) = [tgt.pos(1), tgt.pos(2), 0];
end

y_bounds = [min(ref_pts(:,1)) - 0.2, max(ref_pts(:,1)) + 0.2];
z_bounds = [min(ref_pts(:,2)) - 0.2, max(ref_pts(:,2)) + 0.2];
if (4*(z_bounds(2) - z_bounds(1)) < y_bounds(2) - y_bounds(1))
    z_bounds(1) = z_bounds(1) - (y_bounds(2) - y_bounds(1))/8;
    z_bounds(2) = z_bounds(2) + (y_bounds(2) - y_bounds(1))/8;
end

% Setup Figure
h_fig = figure; sz = [1100 650]; screensize = get(0,'ScreenSize');
set(h_fig, 'Position', [ceil((screensize(3)-sz(1))/2) ceil((screensize(4)-sz(2))/2) sz], 'Color', 'w') 

h_3d = subplot(3,3,[1,2,4,5]); axis equal; grid on; view(115,35); 
xlabel('y [m]'); ylabel('x [m]'); zlabel('z [m]'); ylim(y_bounds); zlim(z_bounds); xlim([-0.2,0.2]); hold all;
plot3(zeros(num_frames,1), ref_pts(:,1), ref_pts(:,2), 'k--', 'LineWidth', 1.5, 'Color', [0.6 0.6 0.6]);

h_2d = subplot(3,3,[7,8]); axis equal; grid on; view(90,0);    
xlabel('y [m]'); ylabel('x [m]'); zlabel('z [m]'); ylim(y_bounds); zlim(z_bounds); hold all;
plot3(zeros(num_frames,1), ref_pts(:,1), ref_pts(:,2), 'k--', 'LineWidth', 1.5, 'Color', [0.6 0.6 0.6]);

subplot(3,3,3); hold on; grid on; xlabel('t [s]'); ylabel('y [m]');
plot(t_fine, ref_fine(:,1), 'k--', 'LineWidth', 1.5, 'Color', [0.6 0.6 0.6]);
h_y_act = plot(t_fine(1), y_hist(1), 'b-', 'LineWidth', 1.5);
legend('Target', 'Drone', 'Location', 'best');

subplot(3,3,6); hold on; grid on; xlabel('t [s]'); ylabel('z [m]');
plot(t_fine, ref_fine(:,2), 'k--', 'LineWidth', 1.5, 'Color', [0.6 0.6 0.6]);
h_z_act = plot(t_fine(1), z_hist(1), 'b-', 'LineWidth', 1.5);

subplot(3,3,9); hold on; grid on; xlabel('t [s]'); ylabel('\phi [deg]');
plot(t_fine, ref_fine(:,3), 'k--', 'LineWidth', 1.5, 'Color', [0.6 0.6 0.6]);
h_phi_act = plot(t_fine(1), 180/pi.*phi_hist(1), 'b-', 'LineWidth', 1.5);

set(gcf,'Renderer','OpenGL');
time_tracker = 0;

for frame_idx = 1:num_frames
    tic;
    idx = min(1 + config.sim.multiplier * frame_idx, length(t_sim));
    current_state = state_history(idx, :)';
    
    if frame_idx == 1
        vis_state = DroneKinematics.state_to_vis(state_history(1,:)');
        drone_3d = DroneModel(vis_state, config, h_3d);   
        drone_3d.render(vis_state);
        title_3d = title(h_3d, sprintf('t = %4.2f [s]', time_tracker));
        
        vis_state_2d = DroneKinematics.state_to_vis(state_history(1,:)');
        drone_2d = DroneModel(vis_state_2d, config, h_2d);   
        drone_2d.render(vis_state_2d);
        title_2d = title(h_2d, sprintf('t = %4.2f [s]', time_tracker));
    end

    vis_state = DroneKinematics.state_to_vis(current_state);
    drone_3d.render(vis_state);
    set(title_3d, 'String', sprintf('t = %4.2f [s]', time_tracker + config.sim.fps_dt));

    drone_2d.render(vis_state);
    set(title_2d, 'String', sprintf('t = %4.2f [s]', time_tracker + config.sim.fps_dt));
    
    time_tracker = time_tracker + config.sim.fps_dt; 

    set(h_y_act, 'XData', t_sim(1:idx), 'YData', y_hist(1:idx));
    set(h_z_act, 'XData', t_sim(1:idx), 'YData', z_hist(1:idx));
    set(h_phi_act, 'XData', t_sim(1:idx), 'YData', 180/pi.*phi_hist(1:idx));

    % Ensure media directory exists
    if ~exist('media', 'dir'), mkdir('media'); end
    gif_path = fullfile('media', [path_name, '.gif']);

    frame = getframe(h_fig);
    im = frame2im(frame);
    [imind,cm] = rgb2ind(im,256);
    if frame_idx == 1
        imwrite(imind,cm, gif_path, 'gif', 'Loopcount',inf, 'DelayTime', config.sim.fps_dt);
    else
        imwrite(imind,cm, gif_path, 'gif', 'WriteMode','append', 'DelayTime', config.sim.fps_dt);
    end

    dt_compute = toc;
    if dt_compute < config.sim.fps_dt
        pause(config.sim.fps_dt - dt_compute);
    end
end

fprintf('\nFinal tracking errors:\n');
tgt = TrajectoryGenerator.compute_target(path_name, inf);
fprintf('  Y-Pos Error: %.5f m\n', abs(y_hist(end) - tgt.pos(1)));
fprintf('  Z-Pos Error: %.5f m\n', abs(z_hist(end) - tgt.pos(2)));
fprintf('  Y-Vel Error: %.5f m/s\n', abs(ydot_hist(end) - tgt.vel(1)));
fprintf('  Z-Vel Error: %.5f m/s\n', abs(zdot_hist(end) - tgt.vel(2)));
fprintf('  Angle Error: %.5f deg\n', abs(180/pi*phi_hist(end)));

end
