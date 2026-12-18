function [ts_eta_d, ts_eta_dot_d, ts_eta_ddot_d] = generate_trajectory_paper(t_path, t_total, dt)
    % Generates the trajectory described in the 
    % paper.
    %
    % The trajectory is sequential:
    % 1. Z-axis movement for 120s 
    % 2. Y-axis movement for 120s 
    % 3. X-axis movement for 120s 
    % 4. Hovering for 40s
    % A trapezoidal velocity profile is used for all movements.
    
    % Override t_total to match the paper's exact 400 seconds
    t_total = 400; 
    t = (0:dt:t_total)';
    N = length(t);
    
    % Preallocate state matrices
    eta_d      = zeros(N, 6);
    eta_dot_d  = zeros(N, 6);
    eta_ddot_d = zeros(N, 6);
    
    
    % Attitudes is kept constant: [0, 0, 90].
    yaw_target = pi / 2; 
    eta_d(:, 4) = 0;          % Roll
    eta_d(:, 5) = 0;          % Pitch
    eta_d(:, 6) = yaw_target; % Yaw
    
    % Initial positions (Starting from 2.5m on X and Y)
    start_x = 2.5;
    start_y = 2.5;
    start_z = 0.0;
    
    % Generate trapezoidal profiles for each axis independently
    
    % Z-axis: starts at 0s, ends at 120s. Moves from 0 to 2m
    [z_p, z_v, z_a] = trapezoidal_profile(t, 0, 120, start_z, start_z + 2.0);
    
    % Y-axis: starts at 120s, ends at 240s. Moves from 2.5 to 4.5m
    [y_p, y_v, y_a] = trapezoidal_profile(t, 120, 240, start_y, start_y + 2.0);
    
    % X-axis: starts at 240s, ends at 360s. Moves from 2.5 to 4.5m
    [x_p, x_v, x_a] = trapezoidal_profile(t, 240, 360, start_x, start_x + 2.0);
    
    % Assign computed profiles to the state matrices
    eta_d(:, 1) = x_p;
    eta_d(:, 2) = y_p;
    eta_d(:, 3) = z_p;
    
    eta_dot_d(:, 1) = x_v;
    eta_dot_d(:, 2) = y_v;
    eta_dot_d(:, 3) = z_v;
    
    eta_ddot_d(:, 1) = x_a;
    eta_ddot_d(:, 2) = y_a;
    eta_ddot_d(:, 3) = z_a;
    
    % Convert to timeseries objects for Simulink
    ts_eta_d      = timeseries(eta_d, t);
    ts_eta_dot_d  = timeseries(eta_dot_d, t);
    ts_eta_ddot_d = timeseries(eta_ddot_d, t);
end

%% LOCAL FUNCTION: Trapezoidal Velocity Profile Generator
function [p, v, a] = trapezoidal_profile(t_vec, t_start, t_end, p_start, p_end)
    % Generates a 1D trajectory using a trapezoidal velocity profile
    
    N = length(t_vec);
    p = ones(N, 1) * p_start;
    v = zeros(N, 1);
    a = zeros(N, 1);
    
    D = p_end - p_start;
    T = t_end - t_start;
    
    % Acceleration time (assuming 20% of the total movement time)
    t_acc = T * 0.2; 
    
    % Maximum velocity and constant acceleration
    V_max = D / (T - t_acc);
    accel = V_max / t_acc;
    
    for i = 1:N
        t = t_vec(i);
        
        if t > t_start && t <= t_end
            t_rel = t - t_start; % Time since movement started
            
            if t_rel <= t_acc
                % Constant Acceleration
                a(i) = accel;
                v(i) = accel * t_rel;
                p(i) = p_start + 0.5 * accel * t_rel^2;
                
            elseif t_rel <= (T - t_acc)
                % Constant Velocity
                a(i) = 0;
                v(i) = V_max;
                p(i) = p_start + 0.5 * accel * t_acc^2 + V_max * (t_rel - t_acc);
                
            else
                % Constant Deceleration
                t_dec = t_rel - (T - t_acc);
                a(i) = -accel;
                v(i) = V_max - accel * t_dec;
                p(i) = p_start + 0.5 * accel * t_acc^2 + V_max * (T - 2*t_acc) ...
                       + V_max * t_dec - 0.5 * accel * t_dec^2;
            end
            
        elseif t > t_end
            % Holding final position
            p(i) = p_end;
        end
    end
end