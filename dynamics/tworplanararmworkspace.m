% =========================================================================
% Workspace Computation of a 2R Planar Arm
% =========================================================================
clear; clc; close all;
%The workspace of a 2R (two-link) planar robotic arm forms an annular region (a ring) centered at the origin. 
% Its boundaries are defined by the link lengths L1 and L_2:Outer Radius (R_max: L1 + L2 (fully extended arm)
% Inner Radius (R_min): L1 - L2(fully folded arm)
% 1. Define Robot Parameters
L1 = 2.0; % Length of Link 1 (meters)
L2 = 1.5; % Length of Link 2 (meters)

% 2. Sampling Joint Angles
% Number of random configurations to test
num_samples = 150000; 

% Joint angle limits (assuming full rotation: -pi to pi)
theta1 = 2 * pi * rand(num_samples, 1) - pi;
theta2 = 2 * pi * rand(num_samples, 1) - pi;

% Uncomment below if you want limited joint ranges instead:
% theta1 = linspace(-pi/2, pi/2, sqrt(num_samples))';
% theta2 = linspace(-pi, pi, sqrt(num_samples))';
% [theta1, theta2] = meshgrid(theta1, theta2);
% theta1 = theta1(:); theta2 = theta2(:);

% 3. Forward Kinematics
% Calculate end-effector (x, y) positions for all joint angle pairs
x = L1 * cos(theta1) + L2 * cos(theta1 + theta2);
y = L1 * sin(theta1) + L2 * sin(theta1 + theta2);

% 4. Visualization
figure('Color', 'white', 'Position', [100, 100, 700, 600]);

% Plot reachable workspace points using a scatter plot with transparency
scatter(x, y, 1, [0 0.447 0.741], 'filled', 'MarkerFaceAlpha', 0.15);
hold on;

% 5. Plot Theoretical Boundaries for Comparison
theta_circle = linspace(0, 2*pi, 1000);
r_outer = L1 + L2;
r_inner = abs(L1 - L2);

% Outer boundary circle
plot(r_outer * cos(theta_circle), r_outer * sin(theta_circle), 'r--', 'LineWidth', 2);

% Inner boundary circle (if inner radius > 0)
if r_inner > 0
    plot(r_inner * cos(theta_circle), r_inner * sin(theta_circle), 'r--', 'LineWidth', 2);
end

% Plot base origin
plot(0, 0, 'ko', 'MarkerFaceColor', 'k', 'MarkerSize', 8);

% Graph formatting
grid on;
axis equal;
xlabel('X Position (m)', 'FontSize', 11, 'FontWeight', 'bold');
ylabel('Y Position (m)', 'FontSize', 11, 'FontWeight', 'bold');
title(sprintf('2R Planar Arm Workspace (L1 = %.1f, L2 = %.1f)', L1, L2), ...
    'FontSize', 13, 'FontWeight', 'bold');
legend('Reachable Workspace', 'Theoretical Boundary', 'Base (0,0)', ...
    'Location', 'northeastoutside');
box on;