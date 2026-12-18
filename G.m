function [out] = G(R, m, g, r, rho, zG)
    
    
    W = m * g; % Gravity force
    B = (4/3) * pi * r^3 * rho * g; % Buoyancy for a sphere

    %vectors in fixed frame
    W_i = [0; 0; W];
    B_i = [0; 0; B];

    %transformation into bodyframe
    f_g_b = R' * W_i;
    f_b_b = -R' * B_i;

    %position vectors with respect to body frame origin 
    r_b_b = [0; 0; 0];
    r_c_b = [0; 0; zG];

    %torques
    M_g = skew_sym(r_c_b) * f_g_b;
    M_b = skew_sym(r_b_b) * f_b_b;

    %final wrench
    out = -[f_g_b + f_b_b; 
              M_g + M_b];
end

%utility function
function S = skew_sym(v)
    S = [  0,   -v(3),  v(2);
          v(3),   0,   -v(1);
         -v(2),  v(1),   0  ];
end
