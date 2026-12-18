function [out] = C_RB(w,m,zG,I)
% w is the bodyframe velocity of the AUV
%the other variables are parameters defined in the main file
out=[0 0 0 m*zG*w(6) m*w(3) -m*w(2);
    0 0 0 -m*w(3) m*zG*w(6) m*w(1);
    0 0 0 m*(w(2)-zG*w(4)) -m*(w(1)+zG*w(5)) 0;
    -m*zG*w(6) m*w(3) -m*(w(2)-zG*w(4)) 0 I*w(6) -I*w(5);
    -m*w(3) -m*zG*w(6) m*(w(1)+zG*w(5)) -I*w(6) 0 I*w(4);
    m*w(2) -m*w(1) 0 I*w(5) -I*w(4) 0];

end

