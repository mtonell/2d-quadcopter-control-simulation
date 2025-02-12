classdef DroneKinematics
    methods (Static) 
        % Maps our custom state [y, y_dot, z, z_dot, phi, phi_dot] to the 13D visualization array
        function vis_array = state_to_vis(custom_state)
            vis_array = zeros(13,1);
            vis_array(2) = custom_state(1); % y
            vis_array(3) = custom_state(3); % z
            vis_array(5) = custom_state(2); % y_dot
            vis_array(6) = custom_state(4); % z_dot
            
            angle = custom_state(5);
            vis_array(7) = cos(-angle/2);   % qw
            vis_array(8) = sin(-angle/2);   % qx
            vis_array(12) = custom_state(6);% phi_dot
        end
        
        function R = quat_to_rot(q)
            q = q ./ norm(q);
            q_hat = [0, -q(4), q(3); q(4), 0, -q(2); -q(3), q(2), 0];
            R = eye(3) + 2*q_hat*q_hat + 2*q(1)*q_hat;
        end
        
        function points = calculate_geometry(pos, rot, arm_L, height)
            T_world = [rot, pos(:); 0 0 0 1]; 
            geom_body = [arm_L 0 0 1; 0 arm_L 0 1; -arm_L 0 0 1; 0 -arm_L 0 1; 0 0 0 1; 0 0 height 1]';
            geom_world = T_world * geom_body;
            points = geom_world(1:3, :);
        end
    end
end
