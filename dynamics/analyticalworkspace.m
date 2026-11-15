% =========================================================================
% Analytical Workspace Boundary Computation of a 2R Planar Arm
% =========================================================================
clear; clc; close all;

% Robot Parameters
L1 = 2.0; 
L2 = 1.5; 

% Parametric angle for drawing circles
phi = linspace(0, 2*pi, 1000);

% Analytical radii
R_outer = L1 + L2;
R_inner = abs(L1 - L2);

% Calculate boundary coordinates
x_outer = R_outer * cos(phi);
y_outer = R_outer * sin(phi);

x_inner = R_inner * cos(phi);
y_inner = R_inner * sin(phi);

% Visualization
figure('Color', 'white', 'Position', [100, 100, 700, 600]);

% Fill the reachable workspace annulus
fill([x_outer, fliplr(x_inner)], [y_outer, fliplr(y_inner)], ...
    [0.85 0.92 0.98], 'EdgeColor', 'none');
hold on;

% Plot boundary lines
plot(x_outer, y_outer, 'r-', 'LineWidth', 2);
if R_inner > 0
    plot(x_inner, y_inner, 'b-', 'LineWidth', 2);
end

% Plot base origin
plot(0, 0, 'ko', 'MarkerFaceColor', 'k', 'MarkerSize', 8);

% Graph formatting
grid on;
axis equal;
xlabel('X Position (m)', 'FontSize', 11, 'FontWeight', 'bold');
ylabel('Y Position (m)', 'FontSize', 11, 'FontWeight', 'bold');
title(sprintf('Analytical 2R Workspace (L_1 = %.1f, L_2 = %.1f)', L1, L2), ...
    'FontSize', 13, 'FontWeight', 'bold');
legend('Reachable Workspace', 'Outer Boundary', 'Inner Boundary', 'Base', ...
    'Location', 'northeastoutside');
box on;