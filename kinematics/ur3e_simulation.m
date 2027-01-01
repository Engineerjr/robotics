%% UR3e simulation with the real robot 3D model
% Requires Robotics System Toolbox.
clear; clc; close all;

%% 1. Load the UR3e model (with visual meshes)
robot = loadrobot('universalUR3e', 'DataFormat', 'row');

%% 2. Poses in degrees (joint 1..6)
qStart = [0, -90,    0,  -90, 0, 0];   % upright
qPhoto = [0, -38, -106, -126, 0, 0];   % estimated from the photo
qMove  = [60, -60, -80, -100, 60, 90]; % a second pose to move to

%% 3. Forward kinematics: DH chain compared with the model
d     = [0.15185, 0,        0,       0.13105, 0.08535, 0.0921];
a     = [0,      -0.24355, -0.2132,  0,       0,       0     ];
alpha = [pi/2,    0,        0,       pi/2,   -pi/2,    0     ];
T = eye(4);
for i = 1:6
    th = deg2rad(qPhoto(i));
    T = T * [cos(th), -sin(th)*cos(alpha(i)),  sin(th)*sin(alpha(i)), a(i)*cos(th);
             sin(th),  cos(th)*cos(alpha(i)), -cos(th)*sin(alpha(i)), a(i)*sin(th);
             0,        sin(alpha(i)),          cos(alpha(i)),         d(i);
             0,        0,                      0,                     1];
end
Tm = getTransform(robot, deg2rad(qPhoto), 'tool0');
fprintf('DH tool position (mm):    %8.1f %8.1f %8.1f\n', 1000*T(1:3,4));
fprintf('Model tool position (mm): %8.1f %8.1f %8.1f\n', 1000*Tm(1:3,4));
disp('Note: the model base may be turned 180 deg about Z (X, Y change sign).');

%% 4. Figure, viewed from the same side as the photo
fig = figure('Name', 'UR3e Simulation', 'Color', 'w', ...
             'Position', [100 50 850 800]);
ax = axes('Parent', fig); hold(ax, 'on');
show(robot, deg2rad(qStart), 'Parent', ax, 'Frames', 'off', ...
     'PreservePlot', false, 'FastUpdate', true);
set(findobj(ax, 'Type', 'patch'), 'FaceAlpha', 0.75);  % see frames inside
axis(ax, 'equal'); axis(ax, [-0.5 0.5 -0.5 0.5 0 0.75]);
grid(ax, 'on');
n = Tm(1:3, 3);                  % flange faces the camera in the photo
view(ax, [n(1) n(2) 0.08]);
camlight(ax, 'headlight');

% Coordinate frames that follow the links
bodies = {'shoulder_link', 'upper_arm_link', 'forearm_link', ...
          'wrist_1_link', 'wrist_2_link', 'wrist_3_link', 'tool0'};
colors = {'r', [0 0.7 0], 'b'};
frames = gobjects(1, numel(bodies));
for i = 1:numel(bodies)
    frames(i) = hgtransform('Parent', ax);
    E = 0.08 * eye(3);
    for j = 1:3
        line([0 E(1,j)], [0 E(2,j)], [0 E(3,j)], 'Parent', frames(i), ...
             'Color', colors{j}, 'LineWidth', 2);
    end
end
path = animatedline('Parent', ax, 'Color', 'm', 'LineWidth', 1.5);

%% 5. Animate and record: upright -> photo pose -> move -> photo pose
profiles = VideoWriter.getProfiles();
if any(strcmp({profiles.Name}, 'MPEG-4'))
    video = VideoWriter('ur3e_animation.mp4', 'MPEG-4');
else                                            % e.g. Linux
    video = VideoWriter('ur3e_animation.avi', 'Motion JPEG AVI');
end
video.FrameRate = 30;
video.Quality = 95;
open(video);

waypoints = [qStart; qPhoto; qMove; qPhoto];
N = 80;
for seg = 1:size(waypoints, 1) - 1
    for k = 1:N
        s = (k - 1) / (N - 1);
        s = 3*s^2 - 2*s^3;                      % smooth start and stop
        q = deg2rad(waypoints(seg,:) + ...
                    s * (waypoints(seg+1,:) - waypoints(seg,:)));

        if ~isvalid(fig), return; end           % window was closed
        show(robot, q, 'Parent', ax, 'Frames', 'off', ...
             'PreservePlot', false, 'FastUpdate', true);
        for i = 1:numel(bodies)
            set(frames(i), 'Matrix', getTransform(robot, q, bodies{i}));
        end
        tip = getTransform(robot, q, 'tool0');
        addpoints(path, tip(1,4), tip(2,4), tip(3,4));
        title(ax, sprintf('Tool (mm): %.0f, %.0f, %.0f', 1000*tip(1:3,4)));
        drawnow;
        writeVideo(video, getframe(fig));       % save this frame
    end
    lastFrame = getframe(fig);                  % hold the pose for 1 s
    for h = 1:video.FrameRate
        writeVideo(video, lastFrame);
    end
end
close(video);
fprintf('Video saved: %s\n', fullfile(video.Path, video.Filename));
