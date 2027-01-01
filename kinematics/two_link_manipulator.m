%% Project 3: Two-Link Planar Robotic Manipulator
% Forward kinematics with homogeneous transformations + animation.
% Requires MATLAB R2018b or newer.
clear; clc; close all;

%% 1. Robot parameters
L1 = 1.0;                    % length of link 1 (m)
L2 = 0.8;                    % length of link 2 (m)
startAngles = [0, 0];        % [theta1, theta2] in degrees
endAngles   = [30, 45];      % theta2 is measured relative to link 1

%% 2. Forward kinematics at the target pose
[~, T02] = forwardKinematics(endAngles, L1, L2);
disp('Homogeneous transform from base to end-effector:');
disp(T02);
fprintf('End-effector (matrix):   x = %.4f m, y = %.4f m\n', T02(1,3), T02(2,3));

% Check against the trigonometric formula
t1 = endAngles(1);  t12 = sum(endAngles);
x = L1*cosd(t1) + L2*cosd(t12);
y = L1*sind(t1) + L2*sind(t12);
fprintf('End-effector (formula):  x = %.4f m, y = %.4f m\n', x, y);
fprintf('Orientation: %.1f degrees\n', t12);

%% 3. Set up the figure
reach = L1 + L2;
figure('Name', 'Two-Link Manipulator');
hold on; grid on; axis equal;
xlim([-reach reach] * 1.2); ylim([-reach reach] * 1.2);
xlabel('x (m)'); ylabel('y (m)');

% Workspace boundary
a = linspace(0, 2*pi, 200);
plot(reach*cos(a), reach*sin(a), 'k:');
plot(abs(L1-L2)*cos(a), abs(L1-L2)*sin(a), 'k:');

hPath = animatedline('Color', 'm', 'LineWidth', 1.5);
hL1 = plot([0 0], [0 0], 'b', 'LineWidth', 6);
hL2 = plot([0 0], [0 0], 'r', 'LineWidth', 5);
hJ  = plot([0 0], [0 0], 'ko', 'MarkerFaceColor', 'k', 'MarkerSize', 8);
hEE = plot(0, 0, 'go', 'MarkerFaceColor', 'g', 'MarkerSize', 10);
hTitle = title('');

%% 4. Animate: start pose -> target pose
N = 150;
for k = 1:N
    s = (k - 1) / (N - 1);
    s = 3*s^2 - 2*s^3;                       % smooth start and stop
    q = startAngles + s * (endAngles - startAngles);

    [T01, T02] = forwardKinematics(q, L1, L2);
    p1 = T01(1:2, 3);                        % elbow position
    p2 = T02(1:2, 3);                        % end-effector position

    set(hL1, 'XData', [0 p1(1)],     'YData', [0 p1(2)]);
    set(hL2, 'XData', [p1(1) p2(1)], 'YData', [p1(2) p2(2)]);
    set(hJ,  'XData', [0 p1(1)],     'YData', [0 p1(2)]);
    set(hEE, 'XData', p2(1),         'YData', p2(2));
    addpoints(hPath, p2(1), p2(2));
    set(hTitle, 'String', sprintf( ...
        '\\theta_1 = %.1f^\\circ, \\theta_2 = %.1f^\\circ, end = (%.3f, %.3f)', ...
        q(1), q(2), p2(1), p2(2)));

    drawnow;
    pause(0.02);
    if ~isvalid(hTitle), break; end          % stop if window is closed
end

%% Local functions
function [T01, T02] = forwardKinematics(q, L1, L2)
    T01 = linkTransform(q(1), L1);           % base -> elbow
    T12 = linkTransform(q(2), L2);           % elbow -> end-effector
    T02 = T01 * T12;
end

function T = linkTransform(theta, L)
    % Rotate by theta, then move L along the new x-axis
    R  = [cosd(theta) -sind(theta) 0; sind(theta) cosd(theta) 0; 0 0 1];
    Tx = [1 0 L; 0 1 0; 0 0 1];
    T  = R * Tx;
end
