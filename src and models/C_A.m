function [out] = C_A(wr, m)

    % Hydrodynamic effect in the Coriolis matrix
    
    out = [0, 0, 0, 0, m*wr(3), -m*wr(2);
           0, 0, 0, -m*wr(3), 0, m*wr(1);
           0, 0, 0, m*wr(2), -m*wr(1), 0;
           0, -m*wr(3), m*wr(2), 0, 0, 0;
           m*wr(3), 0, -m*wr(1), 0, 0, 0;
           -m*wr(2), m*wr(1), 0, 0, 0, 0];
end

