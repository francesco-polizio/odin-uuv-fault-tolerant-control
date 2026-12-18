function F_td = solve_allocation_qp(tau_des, mu, health)
    %#codegen 
    
    n = 8;% # of thrusters
    m = 6;% # of slack variables
    
    %MINIMIZING SPENT ENERGY
    % W penalizes thruster usage
    W = eye(n); 
    
    %slack variables weights (chosen as different for position and attitude
    %control)

    gamma_pos = 5e4; % Surge, Sway, Heave
    gamma_att = 1e2; % More tolerant for attitude
    
    
    Gamma_vec = [gamma_pos; gamma_pos; gamma_pos; gamma_att; gamma_att; gamma_att];
    Gamma_matrix = diag(Gamma_vec);
    

    H = blkdiag(2*W, 2*Gamma_matrix);
    f = zeros(n+m, 1);
    
    % equality constraints (mu*F - s = tau_des)
    Aeq = [mu, -eye(m)];
    beq = tau_des;
    
    A = [];
    b = [];
    
    % physical limits
    F_max = 27; 
    %setting bounds according to faults
    lb_F = -F_max * health;
    ub_F =  F_max * health;
    
    lb_s = -inf(m, 1);
    ub_s =  inf(m, 1);
    
    lb = [lb_F; lb_s];
    ub = [ub_F; ub_s];
    
    % Solver options
    options = optimoptions('quadprog', 'Algorithm', 'active-set', ...
                           'Display', 'off', ...
                           'OptimalityTolerance', 1e-3, ...
                           'MaxIterations', 500, ...
                           'StepTolerance', 1e-3);
    
    x0 = zeros(n+m,1); %starting point for optimization problem
    
    % solving
    [x, ~, exitflag] = quadprog(H, f, A, b, Aeq, beq, lb, ub, x0, options);
    
    % Extract forces
    if exitflag >= -1 
        F_td = x(1:n);
    else
        F_td = zeros(n, 1); 
    end
end