%% Writing LMI optimization algorithm for tuning Gains of PD controller used in CTC of a Two link Manipulator.
clc; clearvars; close all;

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

% performing LMI using LMI toolbox to tune the gains so to meet the performance criterias.
A = [0, 0, 1, 0; 0, 0, 0, 1; 0, 0, 0, 0; 0, 0, 0, 0]; % system matrix after feedback linearization
B = [0, 0; 0, 0; 1, 0; 0, 1]; % Input matrix after feedback linearization.

setlmis([]); % Initializing the system of LMIs.

% Creating variables for my LMI system.
P = lmivar(1, [4, 1]); Y = lmivar(2, [2, 4]); 

% writing LMIs for the system.
% This is the first LMI condition for putting a straight line bound on Right.
lmiterm([1, 1, 1, P], A, 1); lmiterm([1, 1, 1, P], 1, transpose(A));
lmiterm([1, 1, 1, Y], B, 1); lmiterm([1, 1, 1, -Y], 1, transpose(B));
lmiterm([1, 1, 1, P], (2 * alpha), 1);

% This is to put a conic sectional bound using LMI.
lmiterm([2, 1, 1, P], sin(theta) * A, 1); lmiterm([2, 1, 1, P], sin(theta), transpose(A));
lmiterm([2, 1, 1, Y], sin(theta) * B, 1); lmiterm([2, 1, 1, -Y], sin(theta), transpose(B));

lmiterm([2, 1, 2, P], cos(theta) * A, 1); lmiterm([2, 1, 2, P], (-cos(theta)), transpose(A));
lmiterm([2, 1, 2, Y], cos(theta) * B, 1); lmiterm([2, 1, 2, -Y], (-cos(theta)), transpose(B));

lmiterm([2, 2, 1, P], cos(theta), transpose(A)); lmiterm([2, 2, 1, P], (-cos(theta) * A), 1);
lmiterm([2, 2, 1, -Y], cos(theta), transpose(B)); lmiterm([2, 2, 1, Y], (-cos(theta) * B), 1);

lmiterm([2, 2, 2, P], sin(theta) * A, 1); lmiterm([2, 2, 2, P], sin(theta), transpose(A));
lmiterm([2, 2, 2, Y], sin(theta) * B, 1); lmiterm([2, 2, 2, -Y], sin(theta), transpose(B));

% This is to put a semi circular bound using LMI.
lmiterm([3, 1, 1, P], (-Radius), 1); lmiterm([3, 1, 2, P], A, 1);
lmiterm([3, 2, 1, P], 1, transpose(A)); lmiterm([3, 2, 2, P], (-Radius), 1);

% Enforcing P > 0
lmiterm([4, 1, 1, P], (-1), 1);
% solving the LMIs
lmisys = getlmis; 

% Defining objective to minimise the control effort.
T_c_effort = mat2dec(lmisys, Y);
[fopt, xopt] = mincx(lmisys, T_c_effort);

% Results.
Psol = dec2mat(lmisys, xopt, P);  Ysol = dec2mat(lmisys, xopt, Y); 
% Compute Gains.
K = Ysol / Psol;

Robustness = input("How much robust you want your system to be? ");
% simulating the simulink model to check the response.
mass_workspace = 0; % mass value to be supplied when Initial value is varied.
% Initial value to be supplied when mass value is varied.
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
    sim("Close_Loop_CTC_Two_Link_Manipulator_LMI_simscape.slx");
    time(:, counter) = ans.tout; 
    theta_1(:,counter) = ans.theta_1; theta_2(:,counter) = ans.theta_2;
    theta_dot_1(:,counter) = ans.theta_dot_1; theta_dot_2(:,counter) = ans.theta_dot_2;

    torque_1(:,counter) = ans.torque_1; torque_2(:,counter) = ans.torque_2;

    ISE_theta_1(:,counter) = ans.ISE_theta_1; ISE_theta_2(:,counter) = ans.ISE_theta_2;
    ITAE_theta_1(:,counter) = ans.ITAE_theta_1; ITAE_theta_2(:,counter) = ans.ITAE_theta_2;
    counter = counter + 1;
    disp(counter-1);
end
% save("Response_Data_Simscape_LMI_Mass_Variation.mat", "time", "theta_1", "theta_2", "theta_dot_1", "theta_dot_2", "torque_1", "torque_2", ...
%     "ISE_theta_1","ISE_theta_2","ITAE_theta_1", "ITAE_theta_2");
save("Response_Data_Simscape_LMI_Initial_Pos_Variation.mat", "time", "theta_1", "theta_2", "theta_dot_1", "theta_dot_2", "torque_1", "torque_2", ...
    "ISE_theta_1","ISE_theta_2","ITAE_theta_1", "ITAE_theta_2");