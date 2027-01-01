%% Project 4: UR3e Forward Kinematics
% Six-joint chain using standard Denavit-Hartenberg (DH) parameters.
% Nominal UR3e values from Universal Robots. Requires R2018b or newer.
clear; clc; close all;

%% 1. DH parameters (metres, radians)
d     = [0.15185, 0,        0,       0.13105, 0.08535, 0.0921];
a     = [0,      -0.24355, -0.2132,  0,       0,       0     ];
alpha = [pi/2,    0,        0,       pi/2,   -pi/2,    0     ];

%% 2. Joint angles and tool offset (edit these)
q_deg = [30, -60, 70, -100, -90, 45];   % joint angles 1..6 in degrees
T_tool = eye(4);                        % flange -> tool centre point
% T_tool(3,4) = 0.10;                   % example: tool 100 mm long

%% 3. Forward kinematics
T = zeros(4, 4, 7);
T(:,:,1) = eye(4);                      % frame {0}: base
for i = 1:6
    Ai = dhMatrix(deg2rad(q_deg(i)), d(i), a(i), alpha(i));
    T(:,:,i+1) = T(:,:,i) * Ai;         % frame {i} in base coordinates
    fprintf('A%d =\n', i); disp(Ai);
end
T_tcp = T(:,:,7) * T_tool;

%% 4. Tool pose
p  = T_tcp(1:3, 4);
R  = T_tcp(1:3, 1:3);
rv = rotationVector(R);                 % format used by UR (rx, ry, rz)
roll  = atan2d(R(3,2), R(3,3));         % R = Rz(yaw)*Ry(pitch)*Rx(roll)
pitch = atan2d(-R(3,1), hypot(R(1,1), R(2,1)));
yaw   = atan2d(R(2,1), R(1,1));

disp('Base -> tool transform:'); disp(T_tcp);
fprintf('Position (mm):           %9.2f %9.2f %9.2f\n', 1000*p);
fprintf('Rotation vector (rad):   %9.4f %9.4f %9.4f\n', rv);
fprintf('Roll, pitch, yaw (deg):  %9.2f %9.2f %9.2f\n', roll, pitch, yaw);

%% 5. Visualize links and coordinate frames
figure('Name', 'UR3e Forward Kinematics', 'Position', [100 100 900 700]);
hold on; grid on; axis equal; view(40, 25);
xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');

% Skeleton joining the DH frame origins (not the exact robot shape)
origins = squeeze(T(1:3, 4, :));
plot3(origins(1,:), origins(2,:), origins(3,:), '-o', ...
      'Color', [0.4 0.4 0.4], 'LineWidth', 5, 'MarkerFaceColor', 'k');

for i = 1:7
    drawFrame(T(:,:,i), 0.07, sprintf('\\{%d\\}', i - 1));
end
if ~isequal(T_tool, eye(4))
    drawFrame(T_tcp, 0.07, '\{TCP\}');
    plot3([origins(1,7) p(1)], [origins(2,7) p(2)], ...
          [origins(3,7) p(3)], 'm', 'LineWidth', 3);
end
title('Frames: X red, Y green, Z blue');
rotate3d on;

%% Local functions
function A = dhMatrix(theta, d, a, alpha)
    % A = Rz(theta) * Tz(d) * Tx(a) * Rx(alpha)
    ct = cos(theta); st = sin(theta);
    ca = cos(alpha); sa = sin(alpha);
    A = [ct, -st*ca,  st*sa, a*ct;
         st,  ct*ca, -ct*sa, a*st;
         0,   sa,     ca,    d;
         0,   0,      0,     1];
end

function rv = rotationVector(R)
    % Axis-angle form: direction = rotation axis, length = angle
    ang = acos(max(-1, min(1, (trace(R) - 1) / 2)));
    v = [R(3,2)-R(2,3); R(1,3)-R(3,1); R(2,1)-R(1,2)];
    if ang < 1e-9
        rv = [0; 0; 0];
    elseif pi - ang < 1e-6              % special case near 180 degrees
        B = (R + eye(3)) / 2;
        [~, k] = max(diag(B));
        rv = ang * B(:,k) / sqrt(B(k,k));
    else
        rv = ang * v / (2*sin(ang));
    end
end

function drawFrame(T, len, label)
    o = T(1:3, 4);
    colors = {'r', [0 0.7 0], 'b'};
    for j = 1:3
        v = len * T(1:3, j);
        quiver3(o(1), o(2), o(3), v(1), v(2), v(3), 0, ...
                'Color', colors{j}, 'LineWidth', 2, 'MaxHeadSize', 0.5);
    end
    tp = o + 0.4 * len * sum(T(1:3, 1:3), 2);
    text(tp(1), tp(2), tp(3), label, 'FontWeight', 'bold');
end
