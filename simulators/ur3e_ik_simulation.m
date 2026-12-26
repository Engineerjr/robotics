%% UR3e inverse kinematics simulation: tool follows a circle
clear; clc; close all;

%% 1. Load the robot and create the IK solver
robot = loadrobot("universalUR3e", "DataFormat", "row");
eeName = "tool0";
ik = inverseKinematics("RigidBodyTree", robot);
weights = [1 1 1 1 1 1];           % [orientation(3) position(3)]

%% 2. Desired Cartesian path (horizontal circle)
qStart = deg2rad([0 -90 90 -90 -90 0]);   % starting posture
T0 = getTransform(robot, qStart, eeName); % its orientation is kept fixed
p0 = tform2trvec(T0);

radius = 0.07;                     % metres
fps = 30;
n = 240;                           % 8 seconds
s = linspace(0, 1, n)';
theta = 2*pi*(10*s.^3 - 15*s.^4 + 6*s.^5);   % smooth start and stop

u = -[p0(1) p0(2) 0] / norm(p0(1:2));   % direction towards the base axis
v = cross([0 0 1], u);
pDes = p0 + radius*(1 - cos(theta)).*u + radius*sin(theta).*v;

%% 3. Solve IK along the path
qTraj = zeros(n, 6);
pAct = zeros(n, 3);
qPrev = qStart;                    % previous solution is the next initial guess

for k = 1:n
    Td = T0;
    Td(1:3, 4) = pDes(k, :)';
    qPrev = ik(eeName, Td, weights, qPrev);
    qTraj(k, :) = qPrev;
    pAct(k, :) = tform2trvec(getTransform(robot, qPrev, eeName));
end

err = vecnorm(pAct - pDes, 2, 2);
fprintf("Maximum position error: %.3f mm\n", 1000*max(err));

%% 4. Set up the figure and video
fig = figure("Name", "UR3e inverse kinematics", "Color", "w", ...
             "Position", [100 100 900 700], "Resize", "off");
ax = axes(fig);
show(robot, qTraj(1, :), "Parent", ax, "PreservePlot", false, "Frames", "off");
hold(ax, "on");
axis(ax, [-0.6 0.6 -0.6 0.6 -0.2 0.8]);
view(ax, 135, 30);
plot3(ax, pDes(:,1), pDes(:,2), pDes(:,3), "b--", "LineWidth", 1);  % desired
path = animatedline(ax, "Color", "r", "LineWidth", 2);              % actual

profiles = VideoWriter.getProfiles();
if any(strcmp({profiles.Name}, 'MPEG-4'))
    video = VideoWriter("ur3e_ik_simulation", "MPEG-4");
else
    video = VideoWriter("ur3e_ik_simulation", "Motion JPEG AVI");
end
video.FrameRate = fps;
open(video);

%% 5. Animate and record
for k = 1:n
    if ~isvalid(fig), break; end
    show(robot, qTraj(k, :), "Parent", ax, ...
         "PreservePlot", false, "FastUpdate", true, "Frames", "off");
    addpoints(path, pAct(k, 1), pAct(k, 2), pAct(k, 3));
    title(ax, sprintf("Position error = %.3f mm", 1000*err(k)));
    drawnow;
    writeVideo(video, getframe(fig));
end

close(video);
fprintf("Video saved to: %s\n", fullfile(video.Path, video.Filename));

%% 6. Plot joint angles and tracking error
t = (0:n-1)' / fps;

figure("Name", "IK results");
subplot(2, 1, 1);
plot(t, rad2deg(qTraj), "LineWidth", 1.5); grid on;
xlabel("Time [s]"); ylabel("Joint angle [deg]");
legend("q1", "q2", "q3", "q4", "q5", "q6", "Location", "eastoutside");

subplot(2, 1, 2);
plot(t, 1000*err, "LineWidth", 1.5); grid on;
xlabel("Time [s]"); ylabel("Position error [mm]");
