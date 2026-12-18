%This script is meant to be run to plot the desired trajectory
%specifications. It works both for the upward spiral trajectory and the
%simple paper-inspired trajectory

clc
close all

%% Plot in 3 the space
figure()
plot3(ts_eta_d.Data(:,1),ts_eta_d.Data(:,2),ts_eta_d.Data(:,3),'LineWidth',2.0,'Color','b')
hold on
plot3(ts_eta_d.Data(1,1),ts_eta_d.Data(1,2),ts_eta_d.Data(1,3),'o', 'MarkerSize',8,'MarkerFaceColor','g')
hold on 
plot3(ts_eta_d.Data(end,1),ts_eta_d.Data(end,2),ts_eta_d.Data(end,3),'o', 'MarkerSize',8,'MarkerFaceColor','cyan')
grid on
%the following axes limits are needed just to view the simple trajectory
%better, but they should be commented for the spiraling trajectory
% xlim([0,5])
% ylim([0,5])
% zlim([0,5])
title('Trajectory 3D view')
legend('desired trajectory', 'START','END')

%% Position, velocity and acceleration profiles for surge, sway, heave 
figure()
subplot(3,1,1);
plot(ts_eta_d.Time,ts_eta_d.Data(:,1), 'LineWidth',1.8,'Color','b')
hold on 
plot(ts_eta_d.Time,ts_eta_d.Data(:,2), 'LineWidth',1.8,'Color','r')
hold on
plot(ts_eta_d.Time,ts_eta_d.Data(:,3), 'LineWidth',1.8,'Color','g')
grid on
title('Desired trajectory position components')

subplot(3,1,2);
plot(ts_eta_d.Time,ts_eta_dot_d.Data(:,1), 'LineWidth',1.8,'Color','b')
hold on 
plot(ts_eta_d.Time,ts_eta_dot_d.Data(:,2), 'LineWidth',1.8,'Color','r')
hold on
plot(ts_eta_d.Time,ts_eta_dot_d.Data(:,3), 'LineWidth',1.8,'Color','g')
grid on
title('Desired trajectory velocity components')

subplot(3,1,3);
plot(ts_eta_d.Time,ts_eta_ddot_d.Data(:,1), 'LineWidth',1.8,'Color','b')
hold on 
plot(ts_eta_d.Time,ts_eta_ddot_d.Data(:,2), 'LineWidth',1.8,'Color','r')
hold on
plot(ts_eta_d.Time,ts_eta_ddot_d.Data(:,3), 'LineWidth',1.8,'Color','g')
grid on
title('Desired trajectory acceleration components')
legend('surge','sway','heave')
