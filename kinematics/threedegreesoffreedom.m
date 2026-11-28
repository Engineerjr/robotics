
clc;
clear;
close all;

%% Link lengths
L1 = 2;
L2 = 1.5;
L3 = 1;

%% Create figure
figure('Color','w');
axis equal;
grid on;
view(45,30);

xlabel('X (m)');
ylabel('Y (m)');
zlabel('Z (m)');

xlim([-4 4]);
ylim([-4 4]);
zlim([0 5]);

title('3-DOF Robotic Manipulator');

%% Animation
for t = 0:0.05:2*pi

    % Joint angles
    theta1 = 0.5*sin(t);
    theta2 = 0.6*cos(t);
    theta3 = 0.5*sin(2*t);

    %% Forward kinematics

    % Base position
    P0 = [0; 0; 0];

    % First link
    P1 = [0;
          0;
          L1];

    % Second link
    P2 = [L2*cos(theta2)*cos(theta1);
          L2*cos(theta2)*sin(theta1);
          L1 + L2*sin(theta2)];

    % Third link
    P3 = [P2(1) + L3*cos(theta1)*cos(theta2+theta3);
          P2(2) + L3*sin(theta1)*cos(theta2+theta3);
          P2(3) + L3*sin(theta2+theta3)];

    %% Plot robot
    clf;

    plot3([P0(1) P1(1)], ...
          [P0(2) P1(2)], ...
          [P0(3) P1(3)], ...
          'k','LineWidth',5);

    hold on;

    plot3([P1(1) P2(1)], ...
          [P1(2) P2(2)], ...
          [P1(3) P2(3)], ...
          'b','LineWidth',5);

    plot3([P2(1) P3(1)], ...
          [P2(2) P3(2)], ...
          [P2(3) P3(3)], ...
          'r','LineWidth',5);

    %% Plot joints
    plot3(P0(1),P0(2),P0(3),'ko','MarkerSize',10,'MarkerFaceColor','k');
    plot3(P1(1),P1(2),P1(3),'bo','MarkerSize',10,'MarkerFaceColor','b');
    plot3(P2(1),P2(2),P2(3),'go','MarkerSize',10,'MarkerFaceColor','g');
    plot3(P3(1),P3(2),P3(3),'ro','MarkerSize',10,'MarkerFaceColor','r');

    %% Display
    axis equal;
    grid on;
    xlabel('X (m)');
    ylabel('Y (m)');
    zlabel('Z (m)');

    xlim([-4 4]);
    ylim([-4 4]);
    zlim([0 5]);

    title('3-DOF Robotic Manipulator Animation');

    view(45,30);

    drawnow;
    pause(0.03);

end
