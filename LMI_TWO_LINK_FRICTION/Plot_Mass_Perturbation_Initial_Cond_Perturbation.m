%% Plotting for mass perturbation and Initial condition variation.
clc; clear; close all;
% load("Response_Data_Simulink_Yalmip_Initial_Pos_Variation.mat");
load("Response_Data_Simulink_Yalmip_Mass_Variation.mat");

%% Plots for mass variation.
% For theta_1
% Individual
for i = 271 : 10 : 331 % plotting for mass of 2.8 Kg to 3.1 Kg 
    figure;
    plot(time(:,i), theta_1(:,i), "LineStyle", "-", "LineWidth", 1, "Color", [0, 0 , 0]);
    xlabel("Time(s)"); ylabel("Joint Angle -1 (rad)");
    saveas(gcf, "Time_History_theta_1_Mass_Variation_mass_" + num2str((i + 9)/100) + "kg_Matlab.fig");
    saveas(gcf, "Time_History_theta_1_Mass_Variation_mass_" + num2str((i + 9)/100) + "kg_Png.png");
    close all;
end 
% combined
figure;
for i = 271 : 10 : 331 % plotting for mass of 2.8 Kg to 3.1 Kg
    plot(time(:,i), theta_1(:,i), "LineStyle", "-", "LineWidth", 1, "Color", [((255/60) * (i - 271))/255, 0 , 0]);
    hold on;
end 
xlabel("Time(s)"); ylabel("Joint Angle -1 (rad)");
legend("m = 2.8 kg", "m = 2.9 kg", "m = 3.0 kg", "m = 3.1 kg", "m = 3.2 kg", ...
    "m = 3.3 Kg", "m = 3.4 kg");
saveas(gcf, "Time_History_theta_1_Mass_Variation_Combined_Matlab.fig");
saveas(gcf, "Time_History_theta_1_Mass_Variation_Combined_Png.png");
saveas(gcf, "Time_History_theta_1_Mass_Variation_Combined_Eps.eps");
close all;

% For theta_2
% Individual
for i = 271 : 10 : 331 % plotting for mass of 2.8 Kg to 3.1 Kg
    figure;
    plot(time(:,i), theta_2(:,i), "LineStyle", "-", "LineWidth", 1, "Color", [0, 0 , 0]);
    xlabel("Time(s)"); ylabel("Joint Angle -2 (rad)");
    saveas(gcf, "Time_History_theta_2_Mass_Variation_mass_" + num2str((i + 9)/100) + "kg_Matlab.fig");
    saveas(gcf, "Time_History_theta_2_Mass_Variation_mass_" + num2str((i + 9)/100) + "kg_Png.png");
    close all;
end 
% combined
figure;
for i = 271 : 10 : 331 % plotting for mass of 2.8 Kg to 3.1 Kg
    plot(time(:,i), theta_2(:,i), "LineStyle", "-", "LineWidth", 1, "Color", [((255/60) * (i - 271))/255, 0 , 0]);
    hold on;
end 
xlabel("Time(s)"); ylabel("Joint Angle -2 (rad)");
legend("m = 2.8 kg", "m = 2.9 kg", "m = 3.0 kg", "m = 3.1 kg", "m = 3.2 kg", ...
    "m = 3.3 Kg", "m = 3.4 kg");
saveas(gcf, "Time_History_theta_2_Mass_Variation_Combined_Matlab.fig");
saveas(gcf, "Time_History_theta_2_Mass_Variation_Combined_Png.png");
saveas(gcf, "Time_History_theta_2_Mass_Variation_Combined_Eps.eps");
close all;

% For torque_1
% Individual
for i = 271 : 10 : 331 % plotting for mass of 2.8 Kg to 3.1 Kg
    figure;
    plot(time(:,i), torque_1(:,i), "LineStyle", "-", "LineWidth", 1, "Color", [0, 0 , 0]);
    xlabel("Time(s)"); ylabel("Torque(N.m)");
    saveas(gcf, "Time_History_torque_1_Mass_Variation_mass_" + num2str((i + 9)/100) + "kg_Matlab.fig");
    saveas(gcf, "Time_History_torque_1_Mass_Variation_mass_" + num2str((i + 9)/100) + "kg_Png.png");
    close all;
end 

% For torque_2
% Individual
for i = 271 : 10 : 331 % plotting for mass of 2.8 Kg to 3.1 Kg
    figure;
    plot(time(:,i), torque_2(:,i), "LineStyle", "-", "LineWidth", 1, "Color", [0, 0 , 0]);
    xlabel("Time(s)"); ylabel("Torque(N.m)");
    saveas(gcf, "Time_History_torque_2_Mass_Variation_mass_" + num2str((i + 9)/100) + "kg_Matlab.fig");
    saveas(gcf, "Time_History_torque_2_Mass_Variation_mass_" + num2str((i + 9)/100) + "kg_Png.png");
    close all;
end

% For ISE_theta_1
% Individual
for i = 271 : 10 : 331 % plotting for mass of 2.8 Kg to 3.1 Kg
    figure;
    plot(time(:,i), ISE_theta_1(:,i), "LineStyle", "-", "LineWidth", 1, "Color", [0, 0 , 0]);
    xlabel("Time(s)"); ylabel("ISE");
    saveas(gcf, "Time_History_ISE_theta_1_Mass_Variation_mass_" + num2str((i + 9)/100) + "kg_Matlab.fig");
    saveas(gcf, "Time_History_ISE_theta_1_Mass_Variation_mass_" + num2str((i + 9)/100) + "kg_Png.png");
    close all;
end 
% combined
figure;
for i = 271 : 10 : 331 % plotting for mass of 2.8 Kg to 3.1 Kg
    plot(time(:,i), ISE_theta_1(:,i), "LineStyle", "-", "LineWidth", 1, "Color", [((255/60) * (i - 271))/255, 0 , 0]);
    hold on;
end 
xlabel("Time(s)"); ylabel("ISE");
legend("m = 2.8 kg", "m = 2.9 kg", "m = 3.0 kg", "m = 3.1 kg", "m = 3.2 kg", ...
    "m = 3.3 Kg", "m = 3.4 kg");
saveas(gcf, "Time_History_ISE_theta_1_Mass_Variation_Combined_Matlab.fig");
saveas(gcf, "Time_History_ISE_theta_1_Mass_Variation_Combined_Png.png");
saveas(gcf, "Time_History_ISE_theta_1_Mass_Variation_Combined_Eps.eps");
close all;

% For ISE_theta_2
% Individual
for i = 271 : 10 : 331 % plotting for mass of 2.8 Kg to 3.1 Kg
    figure;
    plot(time(:,i), ISE_theta_2(:,i), "LineStyle", "-", "LineWidth", 1, "Color", [0, 0 , 0]);
    xlabel("Time(s)"); ylabel("ISE");
    saveas(gcf, "Time_History_ISE_theta_2_Mass_Variation_mass_" + num2str((i + 9)/100) + "kg_Matlab.fig");
    saveas(gcf, "Time_History_ISE_theta_2_Mass_Variation_mass_" + num2str((i + 9)/100) + "kg_Png.png");
    close all;
end 
% combined
figure;
for i = 271 : 10 : 331 % plotting for mass of 2.8 Kg to 3.1 Kg
    plot(time(:,i), ISE_theta_2(:,i), "LineStyle", "-", "LineWidth", 1, "Color", [((255/60) * (i - 271))/255, 0 , 0]);
    hold on;
end 
xlabel("Time(s)"); ylabel("ISE");
legend("m = 2.8 kg", "m = 2.9 kg", "m = 3.0 kg", "m = 3.1 kg", "m = 3.2 kg", ...
    "m = 3.3 Kg", "m = 3.4 kg");
saveas(gcf, "Time_History_ISE_theta_2_Mass_Variation_Combined_Matlab.fig");
saveas(gcf, "Time_History_ISE_theta_2_Mass_Variation_Combined_Png.png");
saveas(gcf, "Time_History_ISE_theta_2_Mass_Variation_Combined_Eps.eps");
close all;

% For ITAE_theta_1
% Individual
for i = 271 : 10 : 331 % plotting for mass of 2.8 Kg to 3.1 Kg
    figure;
    plot(time(:,i), ITAE_theta_1(:,i), "LineStyle", "-", "LineWidth", 1, "Color", [0, 0 , 0]);
    xlabel("Time(s)"); ylabel("ITAE");
    saveas(gcf, "Time_History_ITAE_theta_1_Mass_Variation_mass_" + num2str((i + 9)/100) + "kg_Matlab.fig");
    saveas(gcf, "Time_History_ITAE_theta_1_Mass_Variation_mass_" + num2str((i + 9)/100) + "kg_Png.png");
    close all;
end 
% combined
figure;
for i = 271 : 10 : 331 % plotting for mass of 2.8 Kg to 3.1 Kg
    plot(time(:,i), ITAE_theta_1(:,i), "LineStyle", "-", "LineWidth", 1, "Color", [((255/60) * (i - 271))/255, 0 , 0]);
    hold on;
end 
xlabel("Time(s)"); ylabel("ITAE");
legend("m = 2.8 kg", "m = 2.9 kg", "m = 3.0 kg", "m = 3.1 kg", "m = 3.2 kg", ...
    "m = 3.3 Kg", "m = 3.4 kg");
saveas(gcf, "Time_History_ITAE_theta_1_Mass_Variation_Combined_Matlab.fig");
saveas(gcf, "Time_History_ITAE_theta_1_Mass_Variation_Combined_Png.png");
saveas(gcf, "Time_History_ITAE_theta_1_Mass_Variation_Combined_Eps.eps");
close all;

% For ITAE_theta_2
% Individual
for i = 271 : 10 : 331 % plotting for mass of 2.8 Kg to 3.1 Kg
    figure;
    plot(time(:,i), ITAE_theta_2(:,i), "LineStyle", "-", "LineWidth", 1, "Color", [0, 0 , 0]);
    xlabel("Time(s)"); ylabel("ITAE");
    saveas(gcf, "Time_History_ITAE_theta_2_Mass_Variation_mass_" + num2str((i + 9)/100) + "kg_Matlab.fig");
    saveas(gcf, "Time_History_ITAE_theta_2_Mass_Variation_mass_" + num2str((i + 9)/100) + "kg_Png.png");
    close all;
end 
% combined
figure;
for i = 271 : 10 : 331 % plotting for mass of 2.8 Kg to 3.1 Kg
    plot(time(:,i), ITAE_theta_2(:,i), "LineStyle", "-", "LineWidth", 1, "Color", [((255/60) * (i - 271))/255, 0 , 0]);
    hold on;
end 
xlabel("Time(s)"); ylabel("ITAE");
legend("m = 2.8 kg", "m = 2.9 kg", "m = 3.0 kg", "m = 3.1 kg", "m = 3.2 kg", ...
    "m = 3.3 Kg", "m = 3.4 kg");
saveas(gcf, "Time_History_ITAE_theta_2_Mass_Variation_Combined_Matlab.fig");
saveas(gcf, "Time_History_ITAE_theta_2_Mass_Variation_Combined_Png.png");
saveas(gcf, "Time_History_ITAE_theta_2_Mass_Variation_Combined_Eps.eps");
close all;



% %% Plots for Initial Position variation.
% % For theta_1
% % Individual
% for i = 1 : 158 : 791
%     figure;
%     plot(time(:,i), theta_1(:,i), "LineStyle", "-", "LineWidth", 1, "Color", [0, 0 , 0]);
%     xlabel("Time(s)"); ylabel("Joint Angle -1 (rad)");
%     saveas(gcf, "Time_History_theta_1_Pos_Variation_" + num2str((-pi/2) + ((i - 1) * (pi / 790))) + "rad_Matlab.fig");
%     saveas(gcf, "Time_History_theta_1_Pos_Variation_" + num2str((-pi/2) + ((i - 1) * (pi / 790))) + "rad_Png.png");
%     close all;
% end 
% % combined
% figure;
% for i = 1 : 158 : 791
%     plot(time(:,i), theta_1(:,i), "LineStyle", "-", "LineWidth", 1, "Color", [i/791, 0 , 0]);
%     hold on;
% end 
% xlabel("Time(s)"); ylabel("Joint Angle -1 (rad)");
% legend("Initial Pos : [-pi/2, -pi/2]", "Initial Pos : [-(3 *pi)/10, -(3 *pi)/10]","Initial Pos : [(-pi)/10, (-pi)/10]", ...
%     "Initial Pos : [pi/10, pi/10]","Initial Pos : [(3 * pi)/10, (3 * pi)/10]","Initial Pos : [pi/2, pi/2]");
% saveas(gcf, "Time_History_theta_1_Pos_Variation_Combined_Matlab.fig");
% saveas(gcf, "Time_History_theta_1_Pos_Variation_Combined_Png.png");
% saveas(gcf, "Time_History_theta_1_Pos_Variation_Combined_Eps.eps");
% close all;
% 
% % For theta_2
% % Individual
% for i = 1 : 158 : 791
%     figure;
%     plot(time(:,i), theta_2(:,i), "LineStyle", "-", "LineWidth", 1, "Color", [0, 0, 0]);
%     xlabel("Time(s)"); ylabel("Joint Angle -2 (rad)");
%     saveas(gcf, "Time_History_theta_2_Pos_Variation_" + num2str((-pi/2) + ((i - 1) * (pi / 790))) + "rad_Matlab.fig");
%     saveas(gcf, "Time_History_theta_2_Pos_Variation_" + num2str((-pi/2) + ((i - 1) * (pi / 790))) + "rad_Png.png");
%     close all;
% end 
% % combined
% figure;
% for i = 1 : 158 : 791
%     plot(time(:,i), theta_2(:,i), "LineStyle", "-", "LineWidth", 1, "Color", [i/791, 0 , 0]);
%     hold on;
% end 
% xlabel("Time(s)"); ylabel("Joint Angle -2 (rad)");
% legend("Initial Pos : [-pi/2, -pi/2]", "Initial Pos : [-(3 *pi)/10, -(3 *pi)/10]","Initial Pos : [(-pi)/10, (-pi)/10]", ...
%     "Initial Pos : [pi/10, pi/10]","Initial Pos : [(3 * pi)/10, (3 * pi)/10]","Initial Pos : [pi/2, pi/2]");
% saveas(gcf, "Time_History_theta_2_Pos_Variation_Combined_Matlab.fig");
% saveas(gcf, "Time_History_theta_2_Pos_Variation_Combined_Png.png");
% saveas(gcf, "Time_History_theta_2_Pos_Variation_Combined_Eps.eps");
% close all;
% 
% % For torque_1
% % Individual
% for i = 1 : 158 : 791
%     figure;
%     plot(time(:,i), torque_1(:,i), "LineStyle", "-", "LineWidth", 1, "Color", [0, 0 , 0]);
%     xlabel("Time(s)"); ylabel("Torque(N.m)");
%     saveas(gcf, "Time_History_torque_1_Pos_Variation_" + num2str((-pi/2) + ((i - 1) * (pi / 790))) + "rad_Matlab.fig");
%     saveas(gcf, "Time_History_torque_1_Pos_Variation_" + num2str((-pi/2) + ((i - 1) * (pi / 790))) + "rad_Png.png");
%     close all;
% end 
% 
% % For torque_2
% % Individual
% for i = 1 : 158 : 791
%     figure;
%     plot(time(:,i), torque_2(:,i), "LineStyle", "-", "LineWidth", 1, "Color", [0, 0 , 0]);
%     xlabel("Time(s)"); ylabel("Torque(N.m)");
%     saveas(gcf, "Time_History_torque_2_Pos_Variation_" + num2str((-pi/2) + ((i - 1) * (pi / 790))) + "rad_Matlab.fig");
%     saveas(gcf, "Time_History_torque_2_Pos_Variation_" + num2str((-pi/2) + ((i - 1) * (pi / 790))) + "rad_Png.png");
%     close all;
% end
% 
% % For ISE_theta_1
% % Individual
% for i = 1 : 158 : 791
%     figure;
%     plot(time(:,i), ISE_theta_1(:,i), "LineStyle", "-", "LineWidth", 1, "Color", [0, 0 , 0]);
%     xlabel("Time(s)"); ylabel("ISE");
%     saveas(gcf, "Time_History_ISE_theta_1_Pos_Variation_" + num2str((-pi/2) + ((i - 1) * (pi / 790))) + "rad_Matlab.fig");
%     saveas(gcf, "Time_History_ISE_theta_1_Pos_Variation_" + num2str((-pi/2) + ((i - 1) * (pi / 790))) + "rad_Png.png");
%     close all;
% end 
% % combined
% figure;
% for i = 1 : 158 : 791
%     plot(time(:,i), ISE_theta_1(:,i), "LineStyle", "-", "LineWidth", 1, "Color", [i/791, 0 , 0]);
%     hold on;
% end 
% xlabel("Time(s)"); ylabel("ISE");
% legend("Initial Pos : [-pi/2, -pi/2]", "Initial Pos : [-(3 *pi)/10, -(3 *pi)/10]","Initial Pos : [(-pi)/10, (-pi)/10]", ...
%     "Initial Pos : [pi/10, pi/10]","Initial Pos : [(3 * pi)/10, (3 * pi)/10]","Initial Pos : [pi/2, pi/2]");
% saveas(gcf, "Time_History_ISE_theta_1_Pos_Variation_Combined_Matlab.fig");
% saveas(gcf, "Time_History_ISE_theta_1_Pos_Variation_Combined_Png.png");
% saveas(gcf, "Time_History_ISE_theta_1_Pos_Variation_Combined_Eps.eps");
% close all;
% 
% % For ISE_theta_2
% % Individual
% for i = 1 : 158 : 791
%     figure;
%     plot(time(:,i), ISE_theta_2(:,i), "LineStyle", "-", "LineWidth", 1, "Color", [0, 0 , 0]);
%     xlabel("Time(s)"); ylabel("ISE");
%     saveas(gcf, "Time_History_ISE_theta_2_Pos_Variation_" + num2str((-pi/2) + ((i - 1) * (pi / 790))) + "rad_Matlab.fig");
%     saveas(gcf, "Time_History_ISE_theta_2_Pos_Variation_" + num2str((-pi/2) + ((i - 1) * (pi / 790))) + "rad_Png.png");
%     close all;
% end 
% % combined
% figure;
% for i = 1 : 158 : 791
%     plot(time(:,i), ISE_theta_2(:,i), "LineStyle", "-", "LineWidth", 1, "Color", [i/791, 0 , 0]);
%     hold on;
% end 
% xlabel("Time(s)"); ylabel("ISE");
% legend("Initial Pos : [-pi/2, -pi/2]", "Initial Pos : [-(3 *pi)/10, -(3 *pi)/10]","Initial Pos : [(-pi)/10, (-pi)/10]", ...
%     "Initial Pos : [pi/10, pi/10]","Initial Pos : [(3 * pi)/10, (3 * pi)/10]","Initial Pos : [pi/2, pi/2]");
% saveas(gcf, "Time_History_ISE_theta_2_Pos_Variation_Combined_Matlab.fig");
% saveas(gcf, "Time_History_ISE_theta_2_Pos_Variation_Combined_Png.png");
% saveas(gcf, "Time_History_ISE_theta_2_Pos_Variation_Combined_Eps.eps");
% close all;
% 
% % For ITAE_theta_1
% % Individual
% for i = 1 : 158 : 791
%     figure;
%     plot(time(:,i), ITAE_theta_1(:,i), "LineStyle", "-", "LineWidth", 1, "Color", [0, 0 , 0]);
%     xlabel("Time(s)"); ylabel("ITAE");
%     saveas(gcf, "Time_History_ITAE_theta_1_Pos_Variation_" + num2str((-pi/2) + ((i - 1) * (pi / 790))) + "rad_Matlab.fig");
%     saveas(gcf, "Time_History_ITAE_theta_1_Pos_Variation_" + num2str((-pi/2) + ((i - 1) * (pi / 790))) + "rad_Png.png");
%     close all;
% end 
% % combined
% figure;
% for i = 1 : 158 : 791
%     plot(time(:,i), ITAE_theta_1(:,i), "LineStyle", "-", "LineWidth", 1, "Color", [i/791, 0 , 0]);
%     hold on;
% end 
% xlabel("Time(s)"); ylabel("ITAE");
% legend("Initial Pos : [-pi/2, -pi/2]", "Initial Pos : [-(3 *pi)/10, -(3 *pi)/10]","Initial Pos : [(-pi)/10, (-pi)/10]", ...
%     "Initial Pos : [pi/10, pi/10]","Initial Pos : [(3 * pi)/10, (3 * pi)/10]","Initial Pos : [pi/2, pi/2]");
% saveas(gcf, "Time_History_ITAE_theta_1_Pos_Variation_Combined_Matlab.fig");
% saveas(gcf, "Time_History_ITAE_theta_1_Pos_Variation_Combined_Png.png");
% saveas(gcf, "Time_History_ITAE_theta_1_Pos_Variation_Combined_Eps.eps");
% close all;
% 
% % For ITAE_theta_2
% % Individual
% for i = 1 : 158 : 791
%     figure;
%     plot(time(:,i), ITAE_theta_2(:,i), "LineStyle", "-", "LineWidth", 1, "Color", [0, 0 , 0]);
%     xlabel("Time(s)"); ylabel("ITAE");
%     saveas(gcf, "Time_History_ITAE_theta_2_Pos_Variation_" + num2str((-pi/2) + ((i - 1) * (pi / 790))) + "rad_Matlab.fig");
%     saveas(gcf, "Time_History_ITAE_theta_2_Pos_Variation_" + num2str((-pi/2) + ((i - 1) * (pi / 790))) + "rad_Png.png");
%     close all;
% end 
% % combined
% figure;
% for i = 1 : 158 : 791
%     plot(time(:,i), ITAE_theta_1(:,i), "LineStyle", "-", "LineWidth", 1, "Color", [i/791, 0 , 0]);
%     hold on;
% end 
% xlabel("Time(s)"); ylabel("ITAE");
% legend("Initial Pos : [-pi/2, -pi/2]", "Initial Pos : [-(3 *pi)/10, -(3 *pi)/10]","Initial Pos : [(-pi)/10, (-pi)/10]", ...
%     "Initial Pos : [pi/10, pi/10]","Initial Pos : [(3 * pi)/10, (3 * pi)/10]","Initial Pos : [pi/2, pi/2]");
% saveas(gcf, "Time_History_ITAE_theta_2_Pos_Variation_Combined_Matlab.fig");
% saveas(gcf, "Time_History_ITAE_theta_2_Pos_Variation_Combined_Png.png");
% saveas(gcf, "Time_History_ITAE_theta_2_Pos_Variation_Combined_Eps.eps");
% close all;