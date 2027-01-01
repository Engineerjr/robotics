clc;
clear;
close all;

% Original point
P = [2; 3];

% Rotation angle
theta = deg2rad(45);

% Rotation matrix
R = [cos(theta), -sin(theta);
     sin(theta),  cos(theta)];

% Transform point
P_new = R * P;

% Display
disp('Rotation Matrix:');
disp(R);

disp('Transformed Point:');
disp(P_new);

% Plot
figure;
plot(P(1), P(2), 'bo', 'MarkerSize', 10);
hold on;

plot(P_new(1), P_new(2), 'ro', 'MarkerSize', 10);

grid on;
axis equal;
xlabel('X');
ylabel('Y');

legend('Original Point', 'Transformed Point');
title('2D Coordinate Transformation');