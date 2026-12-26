%% UR3e forward kinematics simulation with video export
clear; clc; close all;

%% 1. Load the robot
robot = loadrobot("universalUR3e", "DataFormat", "row");
eeName = "tool0";

%% 2. Joint waypoints in degrees (one row per pose, edit these)
waypoints = [  0  -90    0  -90    0    0
              30  -60   80 -110  -90    0
             -45  -75  100 -115  -90   45
              60 -100   70  -60  -90   90
               0  -90    0  -90    0    0];

%% 3. Smooth joint trajectory (quintic)
fps = 30;
stepsPerMove = 60;                 % 2 seconds per move at 30 fps
s = linspace(0, 1, stepsPerMove)';
blend = 10*s.^3 - 15*s.^4 + 6*s.^5;

qTraj = waypoints(1, :);
for i = 1:size(waypoints, 1) - 1
    segment = waypoints(i, :) + blend .* (waypoints(i+1, :) - waypoints(i, :));
    qTraj = [qTraj; segment(2:end, :)]; %#ok<AGROW>
end
n = size(qTraj, 1);

%% 4. Forward kinematics at every step
pos = zeros(n, 3);
for k = 1:n
    T = getTransform(robot, deg2rad(qTraj(k, :)), eeName);
    pos(k, :) = tform2trvec(T);
end

%% 5. Set up the figure
fig = figure("Name", "UR3e forward kinematics", "Color", "w", ...
             "Position", [100 100 900 700], "Resize", "off");
ax = axes(fig);
show(robot, deg2rad(qTraj(1, :)), "Parent", ax, "PreservePlot", false, "Frames", "off");
hold(ax, "on");
axis(ax, [-0.6 0.6 -0.6 0.6 -0.2 0.8]);
view(ax, 135, 25);
path = animatedline(ax, "Color", "r", "LineWidth", 2);

%% 6. Open the video file
profiles = VideoWriter.getProfiles();
if any(strcmp({profiles.Name}, 'MPEG-4'))
    video = VideoWriter("ur3e_simulation", "MPEG-4");             % .mp4
else
    video = VideoWriter("ur3e_simulation", "Motion JPEG AVI");    % .avi (Linux)
end
video.FrameRate = fps;
video.Quality = 95;
open(video);

%% 7. Animate and record
for k = 1:n
    if ~isvalid(fig), break; end   % stop if the window is closed
    show(robot, deg2rad(qTraj(k, :)), "Parent", ax, ...
         "PreservePlot", false, "FastUpdate", true, "Frames", "off");
    addpoints(path, pos(k, 1), pos(k, 2), pos(k, 3));
    title(ax, sprintf("x = %.3f  y = %.3f  z = %.3f m", pos(k, :)));
    drawnow;
    writeVideo(video, getframe(fig));
end

close(video);
fprintf("Video saved to: %s\n", fullfile(video.Path, video.Filename));
