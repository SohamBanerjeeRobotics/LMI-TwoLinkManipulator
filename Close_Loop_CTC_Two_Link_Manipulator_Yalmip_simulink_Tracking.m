%% Gain tuning in CTC of a two link manipulator by regional pole placement using LMI.
clc; clear; close all;

% user specified parameters.
percentage_Overshoot = input("Enter Max. Percentage Overshoot allowed: ");
settling_Time = input("Enter Settling Time Range [Max, Min] : ");

% calcultion of Boundaries for regional pole placement.
zeta = sqrt((log(percentage_Overshoot/100)) ^ 2)/sqrt((pi^2) + ...
    ((log(percentage_Overshoot/100)) ^ 2)); % Calculation for Damping ratio.
theta = acos(zeta); % Calculating the half cone angle.
alpha = 4 / settling_Time(1,1); % calculating the Min. real part of the pole.
Radius = 6 / settling_Time(1,2); % calculating the approx. Max real part of the pole.
% To loosen the tight bound on the left hand side of the region, it has
% been considered 6, instead of 4.

% performing LMI using YALMIP to tune the gains so to meet the performance criterias
A = [0, 0, 1, 0, 0, 0; 0, 0, 0, 1, 0, 0; 0, 0, 0, 0, 1, 0; 0, 0, 0, 0, 0, 1; 0, 0, 0, 0, 0, 0; 0, 0, 0, 0, 0, 0]; % system matrix after feedback linearization
B = [0, 0; 0, 0; 0, 0; 0, 0; 1, 0; 0, 1]; % Input matrix after feedback linearization.
% defining semi-definite variables.
P = sdpvar(6,6); Y = sdpvar(2,6); % Y = KP
% writing the LMI constraints.
F = [P >= 0, A * P + P * A' + B * Y + Y' * B' + 2 * alpha * P <= 0]; % constraint for straight line bound on the right.
F = [F, [(-Radius) * P, A * P; P * A', (-Radius) * P] <= 0]; % constraint semi-circular bound on the left.
F = [F, [sin(theta) * (A * P + P * A' + B * Y + Y' * B'), cos(theta) * (A * P - P * A' + B * Y - Y' * B'); 
    cos(theta) * (P * A' - A * P + Y' * B' - B * Y), sin(theta) * (A * P + P * A' + B * Y + Y' * B')] <= 0];
% constraint for conic section bound.
optimize(F, trace(Y * Y')); % Here the objective is to minimize the control effort.
Pfeasible = value(P); Yfeasible = value(Y);
K = Yfeasible / Pfeasible; % calculating Gain Matrix.

Robustness = input("What's the avg. weight that you wanna carry? "); 
% simulating the simulink model to check the response.
Cartesian_X_Start = input("Enter X-Cordinate of the starting point: ");
Cartesian_Y_Start = input("Enter Y-Cordinate of the starting point: ");
Cartesian_X_Finish = input("Enter X-Cordinate of the finishing point: ");
Cartesian_Y_Finish = input("Enter Y-Cordinate of the finishing point: ");
% Tracking without mass variation. put Initial_Mass = 0 and Final_Mass = 0.
Initial_Mass = input("Enter the initial mass of the object: ");
Final_Mass = input("Enter the final mass of the object: ");

Initial_theta_1 = 0; % It is given in the following way: Initial_theta_2 = Initial_theta_1;

sim("Close_Loop_CTC_Two_Link_Manipulator_LMI_simulink_Tracking.slx");

Theta_1 = [ans.theta_1d, ans.theta_1]; Theta_2 = [ans.theta_2d, ans.theta_2];
Theta_Dot_1 = [ans.theta_dot_1d, ans.theta_dot_1]; Theta_Dot_2 = [ans.theta_dot_2d, ans.theta_dot_2];
Torque_1 = ans.torque_1; Torque_2 = ans.torque_2;
ISE_Theta_1 = ans.ISE_theta_1; ISE_Theta_2 = ans.ISE_theta_2;
ITAE_Theta_1 = ans.ITAE_theta_1; ITAE_Theta_2 = ans.ITAE_theta_2;


%% For Hit and trial case.
clear K ans;
K = [-1, 0, -2, 0, -3, 0; 0, -1, 0, -2, 0, -3];
sim("Close_Loop_CTC_Two_Link_Manipulator_LMI_simulink_Tracking.slx");

Theta_1 = [Theta_1, ans.theta_1]; Theta_2 = [Theta_2, ans.theta_2];
Theta_Dot_1 = [Theta_Dot_1, ans.theta_dot_1]; Theta_Dot_2 = [Theta_Dot_2, ans.theta_dot_2];
Torque_1 = [Torque_1, ans.torque_1]; Torque_2 = [Torque_2, ans.torque_2];
ISE_Theta_1 = [ISE_Theta_1, ans.ISE_theta_1]; ISE_Theta_2 = [ISE_Theta_2, ans.ISE_theta_2];
ITAE_Theta_1 = [ITAE_Theta_1, ans.ITAE_theta_1]; ITAE_Theta_2 = [ITAE_Theta_2, ans.ITAE_theta_2];

%% Plotting
figure;
plot(ans.tout, Theta_1(:,1), "LineStyle", "-", "LineWidth", 2, "Color", [0,0,1]);
hold on;
plot(ans.tout, Theta_1(:,2), "LineStyle", "--", "LineWidth", 2, "Color", [1,0,0]);
plot(ans.tout, Theta_1(:,3), "LineStyle", "--", "LineWidth", 2, "Color", [0,1,0]);
xlabel("Time(s)"); ylabel("Joint angle - 1(rad) -->");
legend("Desired Joint Angle - 1", "Joint angle - 1 (LMI)", "Joint angle - 1 (Hit & Trial)");

% saveas(gcf, "Tracking_Joint_angle_1_Without_Mass_Variation_Matlab.fig");
% saveas(gcf, "Tracking_Joint_angle_1_Without_Mass_Variation_Png.png");
% saveas(gcf, "Tracking_Joint_angle_1_Without_Mass_Variation_Eps.eps");

saveas(gcf, "Tracking_Joint_angle_1_With_Mass_Variation_Matlab.fig");
saveas(gcf, "Tracking_Joint_angle_1_With_Mass_Variation_Eps.eps");
saveas(gcf, "Tracking_Joint_angle_1_With_Mass_Variation_Png.png");


figure;
plot(ans.tout, Theta_2(:,1), "LineStyle", "-", "LineWidth", 2, "Color", [0,0,1]);
hold on;
plot(ans.tout, Theta_2(:,2), "LineStyle", "--", "LineWidth", 2, "Color", [1,0,0]);
plot(ans.tout, Theta_2(:,3), "LineStyle", "--", "LineWidth", 2, "Color", [0,1,0]);
xlabel("Time(s)"); ylabel("Joint angle - 2(rad) -->");
legend("Desired Joint Angle - 2", "Joint angle - 2 (LMI)", "Joint angle - 2 (Hit & Trial)");

% saveas(gcf, "Tracking_Joint_angle_2_Without_Mass_Variation_Matlab.fig");
% saveas(gcf, "Tracking_Joint_angle_2_Without_Mass_Variation_Png.png");
% saveas(gcf, "Tracking_Joint_angle_2_Without_Mass_Variation_Eps.eps");

saveas(gcf, "Tracking_Joint_angle_2_With_Mass_Variation_Matlab.fig");
saveas(gcf, "Tracking_Joint_angle_2_With_Mass_Variation_Eps.eps");
saveas(gcf, "Tracking_Joint_angle_2_With_Mass_Variation_Png.png");

figure;
plot(ans.tout, Theta_Dot_1(:,1), "LineStyle", "-", "LineWidth", 2, "Color", [0,0,1]);
hold on;
plot(ans.tout, Theta_Dot_1(:,2), "LineStyle", "--", "LineWidth", 2, "Color", [1,0,0]);
plot(ans.tout, Theta_Dot_1(:,3), "LineStyle", "--", "LineWidth", 2, "Color", [0,1,0]);
xlabel("Time(s)"); ylabel("Joint velocity - 1(rad/s) -->");
legend("Desired Joint velocity - 1", "Joint velocity - 1 (LMI)", "Joint velocity - 1 (Hit & Trial)");

% saveas(gcf, "Tracking_Joint_velocity_1_Without_Mass_Variation_Matlab.fig");
% saveas(gcf, "Tracking_Joint_velocity_1_Without_Mass_Variation_Png.png");

saveas(gcf, "Tracking_Joint_velocity_1_With_Mass_Variation_Matlab.fig");
saveas(gcf, "Tracking_Joint_velocity_1_With_Mass_Variation_Png.png");

figure;
plot(ans.tout, Theta_Dot_2(:,1), "LineStyle", "-", "LineWidth", 2, "Color", [0,0,1]);
hold on;
plot(ans.tout, Theta_Dot_2(:,2), "LineStyle", "--", "LineWidth", 2, "Color", [1,0,0]);
plot(ans.tout, Theta_Dot_2(:,3), "LineStyle", "--", "LineWidth", 2, "Color", [0,1,0]);
xlabel("Time(s)"); ylabel("Joint velocity - 2(rad/s) -->");
legend("Desired Joint velocity - 2", "Joint velocity - 2 (LMI)", "Joint velocity - 2 (Hit & Trial)");
% saveas(gcf, "Tracking_Joint_velocity_2_Without_Mass_Variation_Matlab.fig");
% saveas(gcf, "Tracking_Joint_velocity_2_Without_Mass_Variation_Png.png");

saveas(gcf, "Tracking_Joint_velocity_2_With_Mass_Variation_Matlab.fig");
saveas(gcf, "Tracking_Joint_velocity_2_With_Mass_Variation_Png.png");

figure;
plot(ans.tout, Torque_1(:,1), "LineStyle", "-", "LineWidth", 2, "Color", [1,0,0]);
hold on;
plot(ans.tout, Torque_1(:,2), "LineStyle", "-", "LineWidth", 2, "Color", [0,0,1]);
xlabel("Time(s)"); ylabel("Torque(N.m)");
legend("Torque - Joint angle 1 (LMI)", "Torque - Joint angle 1 (Hit & Trial)");
% saveas(gcf, "Tracking_Joint_torque_1_Without_Mass_Variation_Matlab.fig");
% saveas(gcf, "Tracking_Joint_torque_1_Without_Mass_Variation_Png.png");

saveas(gcf, "Tracking_Joint_torque_1_With_Mass_Variation_Matlab.fig");
saveas(gcf, "Tracking_Joint_torque_1_With_Mass_Variation_Png.png");

figure;
plot(ans.tout, Torque_2(:,1), "LineStyle", "-", "LineWidth", 2, "Color", [1,0,0]);
hold on;
plot(ans.tout, Torque_2(:,2), "LineStyle", "-", "LineWidth", 2, "Color", [0,0,1]);
xlabel("Time(s)"); ylabel("Torque(N.m)");
legend("Torque - Joint angle 2 (LMI)", "Torque - Joint angle 2 (Hit & Trial)");
% saveas(gcf, "Tracking_Joint_torque_2_Without_Mass_Variation_Matlab.fig");
% saveas(gcf, "Tracking_Joint_torque_2_Without_Mass_Variation_Png.png");

saveas(gcf, "Tracking_Joint_torque_2_With_Mass_Variation_Matlab.fig");
saveas(gcf, "Tracking_Joint_torque_2_With_Mass_Variation_Png.png");

figure;
plot(ans.tout, ISE_Theta_1(:,1), "LineStyle", "-", "LineWidth", 2, "Color", [1,0,0]);
hold on;
plot(ans.tout, ISE_Theta_1(:,2), "LineStyle", "-", "LineWidth", 2, "Color", [0,0,1]);
xlabel("Time(s)"); ylabel("ISE");
legend("ISE - Joint 1 (LMI)", "ISE - Joint 1 (Hit & Trial)");
% saveas(gcf, "Tracking_Joint_ISE_theta_1_Without_Mass_Variation_Matlab.fig");
% saveas(gcf, "Tracking_Joint_ISE_theta_1_Without_Mass_Variation_Png.png");

saveas(gcf, "Tracking_Joint_ISE_theta_1_With_Mass_Variation_Matlab.fig");
saveas(gcf, "Tracking_Joint_ISE_theta_1_With_Mass_Variation_Png.png");

figure;
plot(ans.tout, ISE_Theta_2(:,1), "LineStyle", "-", "LineWidth", 2, "Color", [1,0,0]);
hold on;
plot(ans.tout, ISE_Theta_2(:,2), "LineStyle", "-", "LineWidth", 2, "Color", [0,0,1]);
xlabel("Time(s)"); ylabel("ISE");
legend("ISE - Joint 2 (LMI)", "ISE - Joint 2 (Hit & Trial)");
% saveas(gcf, "Tracking_Joint_ISE_theta_2_Without_Mass_Variation_Matlab.fig");
% saveas(gcf, "Tracking_Joint_ISE_theta_2_Without_Mass_Variation_Png.png");

saveas(gcf, "Tracking_Joint_ISE_theta_2_With_Mass_Variation_Matlab.fig");
saveas(gcf, "Tracking_Joint_ISE_theta_2_With_Mass_Variation_Png.png");

figure;
plot(ans.tout, ITAE_Theta_1(:,1), "LineStyle", "-", "LineWidth", 2, "Color", [1,0,0]);
hold on;
plot(ans.tout, ITAE_Theta_1(:,2), "LineStyle", "-", "LineWidth", 2, "Color", [0,0,1]);
xlabel("Time(s)"); ylabel("ITAE");
legend("ITAE - Joint 1 (LMI)", "ITAE - Joint 1 (Hit & Trial)");
% saveas(gcf, "Tracking_Joint_ITAE_theta_1_Without_Mass_Variation_Matlab.fig");
% saveas(gcf, "Tracking_Joint_ITAE_theta_1_Without_Mass_Variation_Png.png");

saveas(gcf, "Tracking_Joint_ITAE_theta_1_With_Mass_Variation_Matlab.fig");
saveas(gcf, "Tracking_Joint_ITAE_theta_1_With_Mass_Variation_Png.png");

figure;
plot(ans.tout, ITAE_Theta_2(:,1), "LineStyle", "-", "LineWidth", 2, "Color", [1,0,0]);
hold on;
plot(ans.tout, ITAE_Theta_2(:,2), "LineStyle", "-", "LineWidth", 2, "Color", [0,0,1]);
xlabel("Time(s)"); ylabel("ITAE");
legend("ITAE - Joint 2 (LMI)", "ITAE - Joint 2 (Hit & Trial)");
% saveas(gcf, "Tracking_Joint_ITAE_theta_1_Without_Mass_Variation_Matlab.fig");
% saveas(gcf, "Tracking_Joint_ITAE_theta_1_Without_Mass_Variation_Png.png");

saveas(gcf, "Tracking_Joint_ITAE_theta_2_With_Mass_Variation_Matlab.fig");
saveas(gcf, "Tracking_Joint_ITAE_theta_2_With_Mass_Variation_Png.png");

