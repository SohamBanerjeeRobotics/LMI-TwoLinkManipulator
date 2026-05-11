%% Variation of Close loop pole location with alpha of straightline bound to minimize control gain.
clc; clear; close all;

% user specified parameters.
percentage_Overshoot = input("Enter Max. Percentage Overshoot allowed: ");
settling_Time = input("Enter Min. Settling Time : ");

% calcultion of Boundaries for regional pole placement.
zeta = sqrt((log(percentage_Overshoot/100)) ^ 2)/sqrt((pi^2) + ...
    ((log(percentage_Overshoot/100)) ^ 2)); % Calculation for Damping ratio.
theta = acos(zeta); % Calculating the half cone angle.
Radius = 6 / settling_Time(1,1); % calculating the approx. Max real part of the pole.
% To loosen the tight bound on the left hand side of the region, it has
% been considered 6, instead of 4.

% Plotting the constant part.
plot(-12:1:0, (-tan(theta)) * (-12:1:0), "LineStyle", "-", "LineWidth", 2, "Color", [0,1,0]);
hold on;
plot(-12:1:0, tan(theta) * (-12:1:0), "LineStyle", "-", "LineWidth", 2, "Color", [0,1,0]);
plot(-Radius:0.01:0, sqrt((Radius ^ 2) - ((-Radius:0.01:0) .^ 2)), "LineStyle", "-", "LineWidth", 2, "Color", [0,0,1]);
plot(-Radius:0.01:0, -sqrt((Radius ^ 2) - ((-Radius:0.01:0) .^ 2)), "LineStyle", "-", "LineWidth", 2, "Color", [0,0,1]);
color_count = 0; 
for alpha = 1 : 0.2 : 2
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

    % Get the close loop pole location.
    A_Cl = A + (B * K); % close loop system matrix.
    CL_Pole = eig(A_Cl); % extracting the close loop poles.

    % Plotting the close Region and close loop pole locations.
    plot(ones(17,1) * (-alpha), -8:1:8, 'LineStyle', '-', "LineWidth", 2, "Color", [1-color_count,0,0]);
    plot(real(CL_Pole(1,1)), imag(CL_Pole(1,1)), "x", "Markersize", 10, "Color", [1-color_count,0,0]);
    plot(real(CL_Pole(2,1)), imag(CL_Pole(2,1)), "x", "Markersize", 10, "Color", [1-color_count,0,0]);
    plot(real(CL_Pole(3,1)), imag(CL_Pole(3,1)), "x", "Markersize", 10, "Color", [1-color_count,0,0]);
    plot(real(CL_Pole(4,1)), imag(CL_Pole(4,1)), "x", "Markersize", 10, "Color", [1-color_count,0,0]);
    plot(real(CL_Pole(5,1)), imag(CL_Pole(5,1)), "x", "Markersize", 10, "Color", [1-color_count,0,0]);
    plot(real(CL_Pole(6,1)), imag(CL_Pole(6,1)), "x", "Markersize", 10, "Color", [1-color_count,0,0]);
    color_count = color_count + 0.2;
    clear F;
end
plot(-8:1:0, zeros(9,1), "LineStyle", "--", "LineWidth", 2, "Color", [0,0,0]);
plot(zeros(17,1), -8:1:8, "LineStyle", "--", "LineWidth", 2, "Color", [0,0,0]);

axis([-8, 0, -8, 8]); % X range and Y range of the plot.
xlabel("Real Axis"); ylabel("Imaginary Axis"); 
grid off;
saveas(gcf, "Variation_Of_Close_Loop_Pole_Locations_With_alpha_Png.png"); % saving the figure in png format.
saveas(gcf, "Variation_Of_Close_Loop_Pole_Locations_With_alpha_Matlab.fig"); % saving the figure in fig format.
saveas(gcf, "Variation_Of_Close_Loop_Pole_Locations_With_alpha_Eps.eps"); % saving the figure in eps format.