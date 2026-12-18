clc
close all

%This is a script meant to plot results on the hard trajectory under
%current disturbance and faults

%%
%just the last algorithm was employed
opt2_out=sim('ODIN_control_optimization2_faults.slx');

%%
t_fault1=80;
t_fault2=100;

t3=opt2_out.p_wf.Time;
[~, idx] = min(abs(t3 - t_fault1));
opt2_at_fault1 = opt2_out.p_wf.Data(idx, :);

[~, idx] = min(abs(t3 - t_fault2));
opt2_at_fault2 = opt2_out.p_wf.Data(idx, :);



x_act = interp1(opt2_out.p_wf.Time, opt2_out.p_wf.Data(:,1), t_common);
y_act = interp1(opt2_out.p_wf.Time, opt2_out.p_wf.Data(:,2), t_common);
z_act = interp1(opt2_out.p_wf.Time, opt2_out.p_wf.Data(:,3), t_common);

x_des = interp1(ts_eta_d.Time, ts_eta_d.Data(:,1), t_common);
y_des = interp1(ts_eta_d.Time, ts_eta_d.Data(:,2), t_common);
z_des = interp1(ts_eta_d.Time, ts_eta_d.Data(:,3), t_common);


ex = x_des - x_act;
ey = y_des - y_act;
ez = z_des - z_act;
e_norm3 = sqrt(ex.^2 + ey.^2 + ez.^2);

%%  Plot in space
figure();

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
title('Trajectory tracking (wear-leveling controller) with a hard trajectory');

%% Error norm
figure()

plot(t_common, e_norm3, 'LineWidth', 1.5);
xline(t_fault1, '--k', 'Fault', 'LabelOrientation', 'horizontal','HandleVisibility','off');
xline(t_fault2, '--k', 'Fault', 'LabelOrientation', 'horizontal','HandleVisibility','off');
title('Tracking error norm');
xlabel('Time [s]')
ylabel('[m]')
grid on;

%% Exerted thrusts

figure()
plot(opt2_out.contr_eff.Time, squeeze(opt2_out.contr_eff.Data), 'LineWidth', 1.2)
yline(27, '--r','saturation thrust', 'LabelOrientation', 'horizontal','HandleVisibility','off')
yline(-27, '--r','saturation thrust', 'LabelOrientation', 'horizontal','HandleVisibility','off')
title('Exerted thrust- opt2. controller')
ylabel('Thrust force [N]')
xlabel('Time [s]')
grid on
legend('Vert. thruster1','Vert. thruster2','Vert. thruster3','Vert. thruster4','Horiz. thruster1','Horiz. thruster2','Horiz. thruster3','Horiz. thruster4','Location','bestoutside')

%% Attitude errors

figure();

subplot(3,1,1)
plot(opt2_out.e_att.Time, squeeze(opt2_out.e_att.Data(1,:)),'LineWidth',1.5); 
grid on
xline(t_fault1,'--k','Fault 1'); xline(t_fault2,'--k','Fault 2');
ylabel('e_\phi [rad]'); title('Roll error')

subplot(3,1,2)
plot(opt2_out.e_att.Time, squeeze(opt2_out.e_att.Data(2,:)),'LineWidth',1.5); grid on
xline(t_fault1,'--k','Fault 1'); xline(t_fault2,'--k','Fault 2');
ylabel('e_\theta [rad]'); title('Pitch error')

subplot(3,1,3)
plot(opt2_out.e_att.Time, squeeze(opt2_out.e_att.Data(3,:)),'LineWidth',1.5); grid on
xline(t_fault1,'--k','Fault 1'); xline(t_fault2,'--k','Fault 2');
ylabel('e_\psi [rad]'); title('Yaw error')
xlabel('Time [s]')