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

Robustness = input("How much robust you want your system to be? ");
% simulating the simulink model to check the response.
mass_workspace = Robustness; % mass value to be supplied when Initial value is varied.
% % Initial value to be supplied when mass value is varied.
% Initial_theta_1 = 0; % It is given in the following way: Initial_theta_2 = Initial_theta_1;

time = zeros(1001, 791);
theta_1 = zeros(1001, 791); theta_2 = zeros(1001, 791); 
theta_dot_1 = zeros(1001, 791); theta_dot_2 = zeros(1001, 791); 

torque_1 = zeros(1001, 791); torque_2 = zeros(1001, 791);

ISE_theta_1 = zeros(1001, 791); ISE_theta_2 = zeros(1001, 791);
ITAE_theta_1 = zeros(1001, 791); ITAE_theta_2 = zeros(1001, 791);

counter = 1;
for Initial_theta_1 = -(pi/2) : (pi/790) : pi/2 % In simulink model cond. is given: Initial_theta_2 = Initial_theta_1
% for mass_workspace = 0.1 : 0.01 : 8
    sim("Close_Loop_CTC_Two_Link_Manipulator_LMI_simulink_Friction.slx");
    time(:, counter) = ans.tout; 
    theta_1(:,counter) = ans.theta_1; theta_2(:,counter) = ans.theta_2;
    theta_dot_1(:,counter) = ans.theta_dot_1; theta_dot_2(:,counter) = ans.theta_dot_2;

    torque_1(:,counter) = ans.torque_1; torque_2(:,counter) = ans.torque_2;

    ISE_theta_1(:,counter) = ans.ISE_theta_1; ISE_theta_2(:,counter) = ans.ISE_theta_2;
    ITAE_theta_1(:,counter) = ans.ITAE_theta_1; ITAE_theta_2(:,counter) = ans.ITAE_theta_2;
    counter = counter + 1;
    disp(counter-1);
end
% save("Response_Data_Simulink_Yalmip_Mass_Variation.mat", "time", "theta_1", "theta_2", "theta_dot_1", "theta_dot_2", "torque_1", "torque_2", ...
%     "ISE_theta_1","ISE_theta_2","ITAE_theta_1", "ITAE_theta_2");
save("Response_Data_Simulink_Yalmip_Initial_Pos_Variation.mat", "time", "theta_1", "theta_2", "theta_dot_1", "theta_dot_2", "torque_1", "torque_2", ...
    "ISE_theta_1","ISE_theta_2","ITAE_theta_1", "ITAE_theta_2");