%% UR5e pick and place with human-proximity slowdown, saved as video
% Requires Robotics System Toolbox, R2021a or later.
% Simulation only: not a safety validation of a real robot cell.
clear; close all; clc;

robot = loadrobot("universalUR5e", DataFormat="row");
ik    = inverseKinematics(RigidBodyTree=robot);
w     = [1 1 1 1 1 1];                 % orientation and position weights
dt    = 0.04;                          % 25 frames per second
lift  = 0.20;                          % approach height (m)

%% Targets, defined relative to the home pose
qHome = deg2rad([0 -90 90 -90 -90 0]);
TH    = getTransform(robot, qHome, "tool0");
R     = TH(1:3,1:3);                   % tool pointing down
rz    = @(a) [cosd(a) -sind(a) 0; sind(a) cosd(a) 0; 0 0 1];
pick  = rz(0)*TH(1:3,4);   pick(3)  = 0.05;
place = rz(60)*TH(1:3,4);  place(3) = 0.05;
up    = [0; 0; lift];

%% Plan
qPickUp  = solveIK(ik, pick+up,  R, w, qHome);
qPlaceUp = solveIK(ik, place+up, R, w, qPickUp);

A = moveJ(qHome, qPickUp, dt);
B = moveL(ik, pick+up, pick, R, w, qPickUp, dt);
C = moveL(ik, pick, pick+up, R, w, B(end,:), dt);
D = moveJ(C(end,:), qPlaceUp, dt);
E = moveL(ik, place+up, place, R, w, qPlaceUp, dt);
F = moveL(ik, place, place+up, R, w, E(end,:), dt);
G = moveJ(F(end,:), qHome, dt);
prog = {A B C D E F G};

%% Scene
fig = figure(Color="w", Position=[100 100 960 720], Resize="off");
ax = axes(fig);
show(robot, qHome, Parent=ax, Visuals="on", Frames="off", ...
     PreservePlot=false, FastUpdate=true);
hold(ax,"on"); axis(ax,"equal");
axis(ax,[-1.6 1.6 -1.6 1.6 0 1.2]); view(ax,45,25);
plot3(ax, pick(1),  pick(2),  0, "gs", MarkerSize=18, LineWidth=2);
plot3(ax, place(1), place(2), 0, "bs", MarkerSize=18, LineWidth=2);
hPart  = plot3(ax, pick(1), pick(2), pick(3), "s", MarkerSize=14, ...
               MarkerFaceColor=[0.9 0.5 0.1]);
hHuman = plot3(ax, [0 0], [0 0], [0 1.1], "m", LineWidth=12);
away   = TH(1:2,4)/norm(TH(1:2,4));    % person approaches from this side

%% Video file (AVI where MPEG-4 is not supported)
profiles = VideoWriter.getProfiles;
if any(strcmp({profiles.Name}, 'MPEG-4'))
    vid = VideoWriter("ur5e_simulation", "MPEG-4");
else
    vid = VideoWriter("ur5e_simulation", "Motion JPEG AVI");
end
vid.FrameRate = round(1/dt);
open(vid);

%% Run and record
t = 0; holding = false;
for k = 1:numel(prog)
    Q = prog{k}; n = size(Q,1); idx = 1;
    while true
        dist  = 1.5 - 1.0*max(0, sin(pi*(t-4)/8))*(t>4 && t<12);
        human = dist*away;
        s     = min(max((dist - 0.6)/0.4, 0), 1);   % speed scale

        idx = min(idx + s, n);
        q = interp1(1:n, Q, idx);
        show(robot, q, Parent=ax, Visuals="on", Frames="off", ...
             PreservePlot=false, FastUpdate=true);

        set(hHuman, XData=human(1)*[1 1], YData=human(2)*[1 1]);
        if holding
            T = getTransform(robot, q, "tool0");
            set(hPart, XData=T(1,4), YData=T(2,4), ZData=T(3,4));
        end
        title(ax, sprintf("t = %.1f s   speed %3.0f %%", t, 100*s));
        drawnow;
        writeVideo(vid, getframe(fig));

        t = t + dt;
        if idx >= n, break; end
    end
    if k == 2, holding = true;  end    % gripper closes
    if k == 5, holding = false; end    % gripper opens
end

close(vid);
fprintf("Saved %s\n", fullfile(vid.Path, vid.Filename));

%% ---------------- Local functions ----------------
function q = solveIK(ik, p, R, w, seed)
T = [R p; 0 0 0 1];
[q, info] = ik("tool0", T, w, seed);
if ~strcmp(info.Status, 'success')
    warning("IK result is approximate for [%.2f %.2f %.2f].", p);
end
end

function s = profile(T, dt)
u = linspace(0, 1, ceil(T/dt)+1)';
s = 10*u.^3 - 15*u.^4 + 6*u.^5;
end

function Q = moveJ(q0, q1, dt)
T = max(1.875*max(abs(q1-q0))/deg2rad(60), dt);    % 60 deg/s peak
Q = q0 + profile(T, dt)*(q1-q0);
end

function Q = moveL(ik, p0, p1, R, w, q, dt)
s = profile(max(1.875*norm(p1-p0)/0.25, dt), dt);  % 0.25 m/s peak
Q = zeros(numel(s), 6);
for k = 1:numel(s)
    q = solveIK(ik, p0 + s(k)*(p1-p0), R, w, q);
    Q(k,:) = q;
end
end