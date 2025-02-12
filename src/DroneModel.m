classdef DroneModel < handle
    properties (SetAccess = public)
        geom; rot; h_3d; config;
        h_front; h_back; h_body; h_trail;
        trail_pts; trail_count;
    end

    methods
        function obj = DroneModel(state_array, config, axes_handle)
            obj.config = config;
            obj.trail_pts = nan(3, 1000); 
            obj.trail_count = 0;

            obj.rot = DroneKinematics.quat_to_rot(state_array(7:10));
            obj.geom = DroneKinematics.calculate_geometry(state_array(1:3), obj.rot, config.drone.arm_length, config.drone.height);

            obj.h_3d = axes_handle;
            hold(obj.h_3d, 'on');
            
            obj.h_trail = plot3(obj.h_3d, nan, nan, nan, '-', 'Color', [0.4 0.4 0.4], 'LineWidth', 1);
            obj.h_front = plot3(obj.h_3d, obj.geom(1,[1 3]), obj.geom(2,[1 3]), obj.geom(3,[1 3]), ...
                '-o', 'MarkerFaceColor', [0.9 0.2 0.2], 'MarkerEdgeColor', 'k', 'MarkerSize', 6, 'LineWidth', 2, 'Color', [0.2 0.2 0.2]);
            obj.h_back = plot3(obj.h_3d, obj.geom(1,[2 4]), obj.geom(2,[2 4]), obj.geom(3,[2 4]), ...
                '-o', 'MarkerFaceColor', [0.2 0.8 0.2], 'MarkerEdgeColor', 'k', 'MarkerSize', 6, 'LineWidth', 2, 'Color', [0.2 0.2 0.2]);
            obj.h_body = plot3(obj.h_3d, obj.geom(1,[5 6]), obj.geom(2,[5 6]), obj.geom(3,[5 6]), ...
                'Color', [0.2 0.2 0.2], 'LineWidth', 3);
            
            hold(obj.h_3d, 'off');
        end

        function render(obj, state_array)
            obj.rot = DroneKinematics.quat_to_rot(state_array(7:10))'; 
            obj.geom = DroneKinematics.calculate_geometry(state_array(1:3), obj.rot, obj.config.drone.arm_length, obj.config.drone.height);
            
            obj.trail_count = obj.trail_count + 1;
            obj.trail_pts(:, obj.trail_count) = state_array(1:3);

            set(obj.h_front, 'XData', obj.geom(1,[1 3]), 'YData', obj.geom(2,[1 3]), 'ZData', obj.geom(3,[1 3]));
            set(obj.h_back, 'XData', obj.geom(1,[2 4]), 'YData', obj.geom(2,[2 4]), 'ZData', obj.geom(3,[2 4]));
            set(obj.h_body, 'XData', obj.geom(1,[5 6]), 'YData', obj.geom(2,[5 6]), 'ZData', obj.geom(3,[5 6]));
            set(obj.h_trail, 'XData', obj.trail_pts(1,1:obj.trail_count), 'YData', obj.trail_pts(2,1:obj.trail_count), 'ZData', obj.trail_pts(3,1:obj.trail_count));
            drawnow;
        end
    end
end
