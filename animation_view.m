out=sim('ODIN_control_optimization2_faults.slx');

% Extract data from the Simulink output 
%This uses timeseries stored in the workspace
p_r = out.p_wf.Data;       
p_d = ts_eta_d.Data(:, 1:3);  
R   = out.R.Data;     

% Call the animation function
animationODIN(p_r, p_d, R, 'ODIN.stl');%this also registers the video in the folder