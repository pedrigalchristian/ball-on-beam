%% BallOnBeam.m
%
% Simulates the step/trajectory response of a ball balancing on a beam,
% a fourth-order dynamics system, architected by successive loop closure 
% technique.
%
% 
% Author(s): Christian Pedrigal, Alexander W. Torres
% Email: cpedrigal@scu.edu, awtorres@scu.edu
% Professor: Christopher Kitts
% Copyright: SCU @ 2024 

%% Parameters
clc; close all; clear;

t_0 = 0;
t_f = 23;
dt = 0.01;
stepVal = 0.050; % m 

lp_filter = 10; %

I = 0.2; % I = 10 % Ballpark estimation of Moment of Inertia
m = 0.1; % kg % Ballpack estimation of weight
y = 0.055; % Derived from CAD model
c = 0.2; % Damping torque (arbitrary value)
l = 0.403; % Derived from CAD model
rho = 1.293; % kg/m^3 (air density)
Cd = 0.05; % drag coefficient for cube
r = 0.120/2; % m (radius of the fan)
omega_NL = 3000; % RPM
g = 9.81; % m/s^2


E = I + m*y^2;
F = -c;
G = m*g*y;
H = l/2;
K = rho*Cd*r^4/2;

% Plant SISO Transfer Function
num = H;
den = [E, -F, -G];
sys2 = tf(num, den)
poles2 = pole(sys2)

% Controller Transfer Function
% Design Requirements
% PO < 10%
% Tr < 1 second
% Ts < 3 seconds (to within 2%)
% GM > 20 dB, PM > 30 deg (Open Loop)
% Bandwidth > 5 rad/s, DC Gain = 0 (Closed Loop)
load('KpKiKdGains7.mat')

cltf = sys2*C_Design7;

% Plot Root Locus of CLTF
figure(1)
rlocus(cltf); axis([-4 1 -6 6])
title("Root Locus of Closed Loop Transfer Function");
saveas(gcf, "RootLocusCLTF.png")

%% Outer Loop Simulation
% input = x, output theta

m_ball = 0.0027; % kg of a ping pong ball
c_ball = 2e-04; % damping coeff
R_ball = 0.020; % radius of ping pong ball

tau_outersys = c_ball/(m_ball*R_ball*g);
num_outersys = 7/(5*g);
den_outersys = [tau_outersys 1];

outersys = tf(num_outersys, den_outersys);
figure(4);
step(outersys)

% System Requirements
% 5 Percent Overshoot
% 1 second
% GM > 30 dB, PM > 20 deg
% Bandwidth > 5 deg/s, DC Gain = 0;
% Bounds u(t) (0.271 m / 2) = +/ 0.1351 m

% Load files
load("OuterLoopGains.mat", "Kp_outer", "Kd_outer", "Ki_outer", "a_outer", "C_outer")

%% Simulate  Response

simData = cell(2, 1);


% type of Simulation Data
simData{1}.type = 'Step Response';
simData{2}.type = 'Square Wave Response';


% First Simulation is Step Response
% Second Simulation is Square Response
simData{1}.isStep = 1;
simData{2}.isStep = 0;


% Open Simulink model
open("differential_fan_thrust.slx");



for i = [1, 2]
    isStep = simData{i}.isStep;
    sim("differential_fan_thrust.slx");
    
    simData{i}.pos_ref = simRef1;
    simData{i}.theta_des = thetaDesired;
    simData{i}.theta_des_filt = filteredThetaDesired;
    simData{i}.force_output = forceOutput;
    simData{i}.force_output_clamped = clampedForceOutput;
    simData{i}.pos_ctrl = positionOutput;
    simData{i}.time = simTime1;

end

% Save Results
save("SimData.mat", "simData");

% Plot Results
for i = [1, 2]
   
    figure(4 + i); set(gcf, "Position", [10, 10, 600, 800]);
    
    % from Inner Loop
    subplot(3, 1, 1);
    plot(simData{i}.time, simData{i}.pos_ctrl, ...
        simData{i}.time, simData{i}.pos_ref, "--", ...
        "LineWidth", 2);
    legend(["$$x(t)$$", "$$r(t)$$"], "Interpreter","latex");
    title(["Position over Time from " num2str(simData{i}.type)]);
    grid on; xlabel("Time (s)"); xlim tight; ylabel("Position (m)");

    % Inside Inner Loop
    subplot(3, 1, 2);
    yyaxis left; gca().YAxis(1).set("Color", 'b')
    plot(simData{i}.time, simData{i}.force_output, "b", "LineWidth", 1);
    ylabel("Force (N)"); ylim padded;

    yyaxis right; gca().YAxis(2).set("Color", 'r');
    plot(simData{i}.time, simData{i}.force_output_clamped, "r--", ...
        "LineWidth", 1);
    ylabel("Clamped Force (N)"); ylim padded;
    
    legend(["$$u(t)$$", "$$u_{clamped}(t)$$"], "Interpreter","latex");
    title(["Control over Time from " num2str(simData{i}.type)]);
    grid on; xlabel("Time (s)"); xlim tight;

    % Plot Filtered Theta (from Outerloop to InnerLoop)
    subplot(3, 1, 3);
    yyaxis left; gca().YAxis.set("Color", 'b');
    plot(simData{i}.time, simData{i}.theta_des, "b", "LineWidth", 1);
    ylabel("Anglular Position $$(\theta)$$", "Interpreter", "latex");
    ylim padded;
   
    yyaxis right; gca().YAxis(2).set("Color", 'r');
    plot(simData{i}.time, simData{i}.theta_des_filt, "r--", ...
        "LineWidth", 1);
    ylabel("Filtered Anglular Position $$(\theta)$$", ...
            "Interpreter", "latex"); ylim padded;
   
    legend(["$$\theta(t)$$", "$$\theta_{filt}(t)$$"], "Interpreter","latex");
    title(["Angular Position over Time from " num2str(simData{i}.type)]);
    grid on; xlabel("Time (s)"); xlim tight;


    saveas(gcf, simData{i}.type + ".png");

end



%%

% Plot Square Resposne
figure(2); hold on;
plot(simTime, simState, ...
    "LineWidth", 2, ...
    "DisplayName", "$$\theta(t)$$")

plot(simTime, simRef, ...
    "LineWidth", 2, ...
    "DisplayName", "$$r(t)$$")

legend("show", "Interpreter","latex");
title("Simulated PID Control to Square Response");
xlabel("Time (t) [s]"); 
ylabel("Angle $$\theta$$", "Interpreter","latex")
grid on;
hold off;
saveas(gcf, "SquareResponse.png")


%% Visual Simulation
% 
%  Plots a live animation of the Ball on Beam system responding to a
%  trajectory already simulated on Simulink.
%
% theta = linspace(0, 2*pi, 1200);
% 
% i = 1;
% 
% theta =  deg2rad(simData{i}.theta_des);
% l1 = 5;
% l2 = 20;
% 
% x1 =  - l1*sin(theta);
% y1 = l1*cos(theta);
% 
% x2 = x1 - l2/2*cos(theta);
% y2 = y1 - l2/2*sin(theta);
% 
% x3 = x1 + l2/2*cos(theta);
% y3 = y1 + l2/2*sin(theta);
% 
% baseForce = 100;
% leftVector = baseForce - simControl./2;
% rightVector = baseForce + simControl./2;
% 
% visualFactor = 0.02;
% leftVectorArrow = [x2, y2] + visualFactor*leftVector.*[sin(theta), cos(theta)];
% rightVectorArrow = [x3, y3] + visualFactor*rightVector.*[sin(theta), cos(theta)];
% 
% 
% figure(10)
% plot(simData{i}.time, leftVectorArrow(:, 1), ...
%     simData{i}.time, leftVectorArrow(:, 2), ...
%     "LineWidth", 2)
% 
% 
% for i = 1:2:length(theta)
%     figure(3);
%     plot([0, x1(i)], [0, y1(i)], ...
%         [0, x2(i)], [0, y2(i)], ...
%         [0, x3(i)], [0, y3(i)],...
%         [x2(i), x3(i)], [y2(i), y3(i)], ...
%         [x2(i), leftVectorArrow(i, 1)], [y2(i), leftVectorArrow(i, 2)], ...
%         [x3(i), rightVectorArrow(i, 1)], [y3(i), rightVectorArrow(i, 2)], ...
%         "-ob", "LineWidth", 3);
%     axis([-20 20 -0 10]); axis square;
%     title(theta(i)/pi*180)
%     legend("Time: " + num2str(simTime(i)))
%     pause(1e-7);
% end

