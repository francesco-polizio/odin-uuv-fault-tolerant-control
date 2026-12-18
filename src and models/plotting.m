clc;
close all;

%This script is meant to run under different conditions (to set manually in
%the simulink models)
%with no oceanic current + worst case faults(without underactuation)
%with oceanic current + worst case faults(without underactuation)
%with oceanic current + worst case faults(underactuated case)
%with a more challenging trajectory

%% SIMULATION 1
psinv_out=sim('ODIN_control_weighted_pseudoinv_faults.slx');

%% SIMULATION 2
opt1_out=sim('ODIN_control_optimization_faults.slx');

%% SIMULATION 3
opt2_out=sim('ODIN_control_optimization2_faults.slx');

%% PREPROCESSING

%fault times and position at those instants (just to show on the figure
%when faults happen)

t_fault1=80;
t_fault2=100;

%sim1
t1=psinv_out.p_wf.Time;
[~, idx] = min(abs(t1 - t_fault1));
psinv_at_fault1 = psinv_out.p_wf.Data(idx, :);

[~, idx] = min(abs(t1 - t_fault2));
psinv_at_fault2 = psinv_out.p_wf.Data(idx, :);

%sim2
t2=opt1_out.p_wf.Time;
[~, idx] = min(abs(t2 - t_fault1));
opt1_at_fault1 = opt1_out.p_wf.Data(idx, :);

[~, idx] = min(abs(t2 - t_fault2));
opt1_at_fault2 = opt1_out.p_wf.Data(idx, :);

%sim3
t3=opt2_out.p_wf.Time;
[~, idx] = min(abs(t3 - t_fault1));
opt2_at_fault1 = opt2_out.p_wf.Data(idx, :);

[~, idx] = min(abs(t3 - t_fault2));
opt2_at_fault2 = opt2_out.p_wf.Data(idx, :);

%position error norm computation

%sim1
t_common = ts_eta_d.Time;  
x_des = ts_eta_d.Data(:,1);
y_des = ts_eta_d.Data(:,2);
z_des = ts_eta_d.Data(:,3);


x_act = interp1(psinv_out.p_wf.Time, psinv_out.p_wf.Data(:,1), t_common);
y_act = interp1(psinv_out.p_wf.Time, psinv_out.p_wf.Data(:,2), t_common);
z_act = interp1(psinv_out.p_wf.Time, psinv_out.p_wf.Data(:,3), t_common);


ex = x_des - x_act;
ey = y_des - y_act;
ez = z_des - z_act;
e_norm1 = sqrt(ex.^2 + ey.^2 + ez.^2);

%sim2
x_act = interp1(opt1_out.p_wf.Time, opt1_out.p_wf.Data(:,1), t_common);
y_act = interp1(opt1_out.p_wf.Time, opt1_out.p_wf.Data(:,2), t_common);
z_act = interp1(opt1_out.p_wf.Time, opt1_out.p_wf.Data(:,3), t_common);


ex = x_des - x_act;
ey = y_des - y_act;
ez = z_des - z_act;
e_norm2 = sqrt(ex.^2 + ey.^2 + ez.^2);

%sim3
x_act = interp1(opt2_out.p_wf.Time, opt2_out.p_wf.Data(:,1), t_common);
y_act = interp1(opt2_out.p_wf.Time, opt2_out.p_wf.Data(:,2), t_common);
z_act = interp1(opt2_out.p_wf.Time, opt2_out.p_wf.Data(:,3), t_common);


ex = x_des - x_act;
ey = y_des - y_act;
ez = z_des - z_act;
e_norm3 = sqrt(ex.^2 + ey.^2 + ez.^2);

% systemic control effort norm computation
tau1 = squeeze(psinv_out.contr_eff.Data);   
t1   = psinv_out.contr_eff.Time;

tau2 = squeeze(opt1_out.contr_eff.Data);
t2   = opt1_out.contr_eff.Time;

tau3 = squeeze(opt2_out.contr_eff.Data);
t3   = opt2_out.contr_eff.Time;


%norms
norm1 = sqrt(sum(tau1.^2, 1)).';
norm2 = sqrt(sum(tau2.^2, 1)).';
norm3 = sqrt(sum(tau3.^2, 1)).';

%% PLOT

% desired trajectory + actual trajectory in space
figure();

subplot(1,3,1);
plot3(ts_eta_d.Data(:,1),ts_eta_d.Data(:,2),ts_eta_d.Data(:,3), 'LineWidth', 1.0, 'LineStyle', '--','Color','y')
grid on;

hold on;
plot3(psinv_out.p_wf.Data(:,1),psinv_out.p_wf.Data(:,2),psinv_out.p_wf.Data(:,3), 'LineWidth', 1.5, 'Color','b')

hold on;

plot3(psinv_at_fault1(1),psinv_at_fault1(2),psinv_at_fault1(3),'p', ...
    'MarkerSize', 15, ...          
    'MarkerEdgeColor', 'r', ...    
    'MarkerFaceColor', 'none', ... 
    'LineWidth', 2)

hold on;

plot3(psinv_at_fault2(1),psinv_at_fault2(2),psinv_at_fault2(3),'p', ...
    'MarkerSize', 15, ...          
    'MarkerEdgeColor', 'r', ...    
    'MarkerFaceColor', 'none', ... 
    'LineWidth', 2)

xlabel('[m]')
ylabel('[m]')
zlabel('[m]')

subplot(1,3,2);
plot3(ts_eta_d.Data(:,1),ts_eta_d.Data(:,2),ts_eta_d.Data(:,3), 'LineWidth', 1.0, 'LineStyle', '--','Color','y')
grid on;

hold on;
plot3(opt1_out.p_wf.Data(:,1),opt1_out.p_wf.Data(:,2),opt1_out.p_wf.Data(:,3), 'LineWidth', 1.5, 'Color','b')

hold on;

plot3(opt1_at_fault1(1),opt1_at_fault1(2),opt1_at_fault1(3),'p', ...
    'MarkerSize', 15, ...          
    'MarkerEdgeColor', 'r', ...    
    'MarkerFaceColor', 'none', ... 
    'LineWidth', 2)

hold on;

plot3(opt1_at_fault2(1),opt1_at_fault2(2),opt1_at_fault2(3),'p', ...
    'MarkerSize', 15, ...          
    'MarkerEdgeColor', 'r', ...    
    'MarkerFaceColor', 'none', ... 
    'LineWidth', 2)


xlabel('[m]')
ylabel('[m]')
zlabel('[m]')

subplot(1,3,3);
plot3(ts_eta_d.Data(:,1),ts_eta_d.Data(:,2),ts_eta_d.Data(:,3), 'LineWidth', 1.0, 'LineStyle', '--','Color','y')
grid on;

hold on;
plot3(opt2_out.p_wf.Data(:,1),opt2_out.p_wf.Data(:,2),opt2_out.p_wf.Data(:,3), 'LineWidth', 1.5, 'Color','b')

hold on;

plot3(opt2_at_fault1(1),opt2_at_fault1(2),opt2_at_fault1(3),'p', ...
    'MarkerSize', 15, ...          
    'MarkerEdgeColor', 'r', ...    
    'MarkerFaceColor', 'none', ... 
    'LineWidth', 2)

hold on;

plot3(opt2_at_fault2(1),opt2_at_fault2(2),opt2_at_fault2(3),'p', ...
    'MarkerSize', 15, ...          
    'MarkerEdgeColor', 'r', ...    
    'MarkerFaceColor', 'none', ... 
    'LineWidth', 2,'HandleVisibility','off')


xlabel('[m]')
ylabel('[m]')
zlabel('[m]')


legend('desired traj.','actual traj.','fault','Location', 'best')
sgtitle('Trajectory tracking for each controller');

%error norms
figure()
subplot(3,1,1);
plot(t_common, e_norm1, 'LineWidth', 1.5);
xline(t_fault1, '--k', 'Fault', 'LabelOrientation', 'horizontal','HandleVisibility','off');
xline(t_fault2, '--k', 'Fault', 'LabelOrientation', 'horizontal','HandleVisibility','off');
title('Tracking error norm pseudoinv strategy');
xlabel('Time [s]')
ylabel('[m]')
grid on;

subplot(3,1,2);
plot(t_common, e_norm2, 'LineWidth', 1.5);
xline(t_fault1, '--k', 'Fault', 'LabelOrientation', 'horizontal','HandleVisibility','off');
xline(t_fault2, '--k', 'Fault', 'LabelOrientation', 'horizontal','HandleVisibility','off');
title('Tracking error norm opt1 strategy');
xlabel('Time [s]')
ylabel('[m]')
grid on;

subplot(3,1,3);
plot(t_common, e_norm3, 'LineWidth', 1.5);
xline(t_fault1, '--k', 'Fault', 'LabelOrientation', 'horizontal','HandleVisibility','off');
xline(t_fault2, '--k', 'Fault', 'LabelOrientation', 'horizontal','HandleVisibility','off');
title('Tracking error norm opt2 strategy');
xlabel('Time [s]')
ylabel('[m]')
grid on;



%thrusters control effort
figure();

subplot(3,1,1);
plot(psinv_out.contr_eff.Time, squeeze(psinv_out.contr_eff.Data), 'LineWidth', 1.2)
% yline(27, '--r','saturation thrust', 'LabelOrientation', 'horizontal','HandleVisibility','off')
% yline(-27, '--r','saturation thrust', 'LabelOrientation', 'horizontal','HandleVisibility','off')
title('Exerted thrust- pseudoinv. controller')
ylabel('Thrust force [N]')
grid on

subplot(3,1,2);
plot(opt1_out.contr_eff.Time, squeeze(opt1_out.contr_eff.Data), 'LineWidth', 1.2)
% yline(27, '--r','saturation thrust', 'LabelOrientation', 'horizontal','HandleVisibility','off')
% yline(-27, '--r','saturation thrust', 'LabelOrientation', 'horizontal','HandleVisibility','off')
title('Exerted thrust- opt1. controller')
ylabel('Thrust force [N]')
grid on

subplot(3,1,3);
plot(opt2_out.contr_eff.Time, squeeze(opt2_out.contr_eff.Data), 'LineWidth', 1.2)
% yline(27, '--r','saturation thrust', 'LabelOrientation', 'horizontal','HandleVisibility','off')
% yline(-27, '--r','saturation thrust', 'LabelOrientation', 'horizontal','HandleVisibility','off')
title('Exerted thrust- opt2. controller')
ylabel('Thrust force [N]')
xlabel('Time [s]')
grid on


legend('Vert. thruster1','Vert. thruster2','Vert. thruster3','Vert. thruster4','Horiz. thruster1','Horiz. thruster2','Horiz. thruster3','Horiz. thruster4','Location','bestoutside')


%systemic control effort comparison
figure('Name', 'Systemic Effort Norm Comparison');
hold on;
plot(t1, norm1, 'b-', 'LineWidth', 1.5, 'DisplayName', 'Pseudoinverse');
plot(t2, norm2, 'r-', 'LineWidth', 1.5, 'DisplayName', 'Optimization 1');
plot(t3, norm3, 'g-', 'LineWidth', 1.5, 'DisplayName', 'Optimization 2');

% Add fault lines
xline(t_fault1, '--k', 'Fault 1', 'LabelOrientation', 'horizontal', ...
    'LabelVerticalAlignment', 'bottom', 'LineWidth', 1.2,'HandleVisibility','off');
xline(t_fault2, '--k', 'Fault 2', 'LabelOrientation', 'horizontal', ...
    'LabelVerticalAlignment', 'bottom', 'LineWidth', 1.2,'HandleVisibility','off');

xlabel('Time [s]');
ylabel('Thrust [N]');
title('Systemic Control Effort Norm');
legend('Location', 'best');
grid on;
hold off;


%% Attitude error norm and components for all three controllers using e_att

% Common time grid (using the time vector of one of the e_att signals)
t_common = opt2_out.e_att.Time;

% List of simulation outputs
outs = {psinv_out, opt1_out, opt2_out};
names = {'Pseudoinv', 'Opt1', 'Opt2'};
numC = length(outs);

% Preallocate for components: N x 3 components x numC controllers
e_components_all = zeros(length(t_common), 3, numC);

figure('Name', 'Attitude error norm');
hold on;
for c = 1:numC
    e_att = outs{c}.e_att;
    t_e = e_att.Time;
    data = e_att.Data;  % size: 3 x N (roll, pitch, yaw)
    
    % Interpolate each component on the common time grid
    e_interp = zeros(length(t_common), 3);
    for i = 1:3
        e_interp(:,i) = interp1(t_e, data(i,:), t_common, 'linear');
    end
    e_components_all(:,:,c) = e_interp;
    
    % Norm of the error vector
    e_norm = sqrt(sum(e_interp.^2, 2));
    plot(t_common, e_norm, 'LineWidth', 1.5, 'DisplayName', names{c});
end
xline(t_fault1, '--k', 'Fault 1','HandleVisibility','off');
xline(t_fault2, '--k', 'Fault 2','HandleVisibility','off');
xlabel('Time [s]'); ylabel('||e_{att}|| [rad]');
title('Attitude error norm comparison');
legend('Location','best');
grid on;

% Plot components (roll, pitch, yaw) in separate subplots
figure('Name', 'Attitude error components');
comp_labels = {'e_\phi [rad]', 'e_\theta [rad]', 'e_\psi [rad]'};
comp_titles = {'Roll error', 'Pitch error', 'Yaw error'};
for comp = 1:3
    subplot(3,1,comp);
    hold on;
    for c = 1:numC
        plot(t_common, e_components_all(:,comp,c), 'LineWidth', 1.2, 'DisplayName', names{c});
    end
    xline(t_fault1, '--k', 'Fault 1','HandleVisibility','off');
    xline(t_fault2, '--k', 'Fault 2','HandleVisibility','off');
    ylabel(comp_labels{comp});
    title(comp_titles{comp});
    grid on;
    if comp == 1
        legend('Location','best');
    end
end
xlabel('Time [s]');