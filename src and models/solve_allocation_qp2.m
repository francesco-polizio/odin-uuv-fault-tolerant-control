function F_td = solve_allocation_qp2(tau_des, mu, health)
    %#codegen 
    
    n = 8;% # of thrusters
    m = 6;% # of slack variables
    
    % WEAR-LEVELING allocation
    % problem formulation
    L = 8 * eye(n) - ones(n, n);
    epsilon = 0.01; 
    W = L + epsilon * eye(n); 
    
    
    % slack variables weights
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
    %the following code defines bounds to exerted thrusts according to
    %faults
    lb_physical = -F_max * health; 
    ub_physical =  F_max * health;
    
    lb_s = -inf(m, 1);
    ub_s =  inf(m, 1);
    
    %setting bounds 
    lb = [lb_physical; lb_s];
    ub = [ub_physical; ub_s];
    
    % Solver options
    options = optimoptions('quadprog', 'Algorithm', 'active-set', ...
                           'Display', 'off', ...
                           'OptimalityTolerance', 1e-3, ...
                           'MaxIterations', 500, ...
                           'StepTolerance', 1e-3);
    
    x0 = zeros(n+m, 1);% starting point for computing the solution
    % solver might improve performance implementing a way to use the
    % previous solution as starting point
    
    % solving
    [x, ~, exitflag] = quadprog(H, f, A, b, Aeq, beq, lb, ub, x0, options);
    
    % Extract forces
    if exitflag >= -1 
        F_td = x(1:n);
    else
        F_td = zeros(n, 1); 
    end
end