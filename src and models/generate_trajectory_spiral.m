function [ts_eta_d, ts_eta_dot_d, ts_eta_ddot_d] = generate_trajectory_spiral(t_path, t_total, dt)
    % Generates a cylindrical spiral with a Quintic 
    % Polynomial velocity profile. This ensures zero velocity and zero 
    % acceleration at both the start and the end of the path.
    % The trajectory starts from the origin [0,0,0]
    %Attitude shoul be kept fixed except for yaw which should allow for the
    %"nose" to follow the heading direction
    
    t = (0:dt:t_total)';
    N = length(t);
    
    % Spiral geometric parameters
    R_circle = 3;               % Radius (m)
    T_period = 100;              % Time to complete one revolution (s)
    
    % Calculate the total targets to reach by the end of t_path
    n_turns = t_path / T_period; 
    Theta_tot = n_turns * (2*pi); % Total unwrapped angle
    
    V_z_avg = 0.02; 
    Z_tot = V_z_avg * t_path;     % Total vertical distance to reach
    
    % Preallocate state matrices
    eta_d      = zeros(N, 6);
    eta_dot_d  = zeros(N, 6);
    eta_ddot_d = zeros(N, 6);
    
    for i = 1:N
        current_t = t(i);
        
        if current_t <= t_path
            % tau is the normalized time (from 0 to 1)
            tau = current_t / t_path;
            
            % Quintic Polynomial s(tau) and its time derivatives
            % Guarantees that at tau=0 and tau=1, s_dot=0 and s_ddot=0
            s      = 10*tau^3 - 15*tau^4 + 6*tau^5;
            s_dot  = (1/t_path)   * (30*tau^2 - 60*tau^3 + 30*tau^4);
            s_ddot = (1/t_path^2) * (60*tau - 180*tau^2 + 120*tau^3);
            
            % Smooth angular dynamics
            theta      = Theta_tot * s;
            theta_dot  = Theta_tot * s_dot;
            theta_ddot = Theta_tot * s_ddot;
            
            % Positions (Centered at the origin at t=0)
            eta_d(i, 1) = R_circle * sin(theta);                  % X 
            eta_d(i, 2) = R_circle - R_circle * cos(theta);       % Y
            eta_d(i, 3) = Z_tot * s;                              % Z
            eta_d(i, 6) = theta;                                  % Yaw
            
            % Velocities 
            eta_dot_d(i, 1) = R_circle * cos(theta) * theta_dot;
            eta_dot_d(i, 2) = R_circle * sin(theta) * theta_dot;
            eta_dot_d(i, 3) = Z_tot * s_dot;
            eta_dot_d(i, 6) = theta_dot;
            
            % Accelerations 
            eta_ddot_d(i, 1) = -R_circle * sin(theta) * theta_dot^2 + R_circle * cos(theta) * theta_ddot;
            eta_ddot_d(i, 2) =  R_circle * cos(theta) * theta_dot^2 + R_circle * sin(theta) * theta_ddot;
            eta_ddot_d(i, 3) = Z_tot * s_ddot;
            eta_ddot_d(i, 6) = theta_ddot;
            
        else
            % Stopping phase (t > t_path)
            % Hovering post
            eta_d(i, 1) = R_circle * sin(Theta_tot);
            eta_d(i, 2) = R_circle - R_circle * cos(Theta_tot);
            eta_d(i, 3) = Z_tot;
            eta_d(i, 6) = Theta_tot;
            
            % Velocities and accelerations remain at zero
            eta_dot_d(i, :) = zeros(1, 6);
            eta_ddot_d(i, :) = zeros(1, 6);
        end
    end
    
    % Convert to timeseries objects for Simulink
    ts_eta_d      = timeseries(eta_d, t);
    ts_eta_dot_d  = timeseries(eta_dot_d, t);
    ts_eta_ddot_d = timeseries(eta_ddot_d, t);
end

