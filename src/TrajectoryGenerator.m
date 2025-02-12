classdef TrajectoryGenerator
    methods (Static) 
        function target = compute_target(path_name, t)
            switch path_name
                case 'figure8'
                    target = TrajectoryGenerator.path_figure8(t);
                case 'sine'
                    target = TrajectoryGenerator.path_sine(t);
                case 'line'
                    target = TrajectoryGenerator.path_line(t);
                case 'diamond'
                    target = TrajectoryGenerator.path_diamond(t);
                case 'step'
                    target = TrajectoryGenerator.path_step(t);
                otherwise
                    error('Unknown trajectory requested.');
            end
        end

        function target = path_figure8(t)
            % A completely new parametric figure-8 trajectory (Lemniscate)
            period = 5; 
            omega = 2*pi / period;
            
            % Parametric equations
            pos_y = 1.0 * sin(omega * t);
            vel_y = 1.0 * omega * cos(omega * t);
            acc_y = -1.0 * omega^2 * sin(omega * t);
            
            pos_z = 0.5 * sin(2 * omega * t);
            vel_z = 0.5 * 2 * omega * cos(2 * omega * t);
            acc_z = -0.5 * (2*omega)^2 * sin(2 * omega * t);

            target.pos = [pos_y; pos_z];
            target.vel = [vel_y; vel_z];
            target.acc = [acc_y; acc_z];
        end

        function target = path_sine(t)
            % Cleaned up sine wave without the messy piecewise pruning
            start_pos = [0; 0];
            v_max = 2; a_max = 2;
            
            % Smooth ramp up using standard min-jerk logic approximation
            if t <= v_max/a_max
                ay = a_max; vy = ay*t; py = 0.5*ay*t^2;
            elseif t <= 2*v_max/a_max
                dt = t - v_max/a_max; ay = 0; vy = v_max; py = (v_max^2)/(2*a_max) + v_max*dt;
            elseif t <= 3*v_max/a_max
                dt = t - 2*v_max/a_max; ay = -a_max; vy = v_max + ay*dt;
                py = 3*(v_max^2)/(2*a_max) + v_max*dt + 0.5*ay*dt^2;
            else
                ay = 0; vy = 0; py = 2*(v_max^2)/a_max;
            end
            
            % Z oscillation
            t_bound = 3*v_max/a_max;
            w = 4*pi/t_bound;
            if t < t_bound
                pz = 0.25 * (1 - cos(w*t));
                vz = 0.25 * w * sin(w*t);
                az = 0.25 * w^2 * cos(w*t);
            else
                pz = 0.25 * (1 - cos(w*t_bound)); vz = 0; az = 0;
            end
            
            target.pos = start_pos + [py; pz];
            target.vel = [vy; vz];
            target.acc = [ay; az];
        end

        function target = path_line(t)
            v_max = 2; a_max = 2;
            if t <= v_max/a_max
                a = a_max; v = a*t; p = 0.5*a*t^2;
            elseif t <= 2*v_max/a_max
                dt = t - v_max/a_max; a = 0; v = v_max; p = (v_max^2)/(2*a_max) + v_max*dt;
            elseif t <= 3*v_max/a_max
                dt = t - 2*v_max/a_max; a = -a_max; v = v_max + a*dt; p = 3*(v_max^2)/(2*a_max) + v_max*dt + 0.5*a*dt^2;
            else
                a = 0; v = 0; p = 2*(v_max^2)/a_max;
            end
            target.pos = [p; 1]; target.vel = [v; 0]; target.acc = [a; 0];
        end

        function target = path_diamond(t)
            v_max = 2; a_max = 4;
            p_base = [0; 1.8];
            L = 2*v_max^2/a_max;
            % Precalculate corners
            corners = [p_base, p_base + L*[cos(pi/4); sin(pi/4)], ...
                       p_base + L*[cos(pi/4); sin(pi/4)] + L*[cos(-pi/4); sin(-pi/4)], ...
                       p_base + L*[cos(pi/4); sin(pi/4)] + L*[cos(-pi/4); sin(-pi/4)] + L*[cos(-3*pi/4); sin(-3*pi/4)]];
            
            t_segment = 4*v_max/a_max;
            segment_idx = floor(max(0, t - 1e-5) / t_segment);
            t_local = mod(max(0, t - 1e-5), t_segment);
            
            if t >= 4*t_segment
                t_local = t_segment; segment_idx = 3;
            end
            
            p_start = corners(:, min(segment_idx+1, 4));
            theta = pi/4 - segment_idx * pi/2;
            R = [cos(theta) -sin(theta); sin(theta) cos(theta)];
            
            if t_local <= v_max/a_max
                a = a_max; v = a*t_local; p = 0.5*a*t_local^2;
            elseif t_local <= 2*v_max/a_max
                dt = t_local - v_max/a_max; a = 0; v = v_max; p = v_max^2/(2*a_max) + v_max*dt;
            elseif t_local <= 3*v_max/a_max
                dt = t_local - 2*v_max/a_max; a = -a_max; v = v_max + a*dt; p = 3*v_max^2/(2*a_max) + v_max*dt + 0.5*a*dt^2;
            else
                a = 0; v = 0; p = L;
            end
            
            target.pos = p_start + R*[p; 0]; target.vel = R*[v; 0]; target.acc = R*[a; 0];
        end

        function target = path_step(t)
            if t < 1
                p = 0;
            else
                p = 0.5;
            end
            target.pos = [p; 0]; target.vel = [0; 0]; target.acc = [0; 0];
        end
    end
end
