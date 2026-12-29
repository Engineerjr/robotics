function five_bar
% Planar 5-bar parallel robot: IK, FK, Jacobian, workspace,
% singularities and trajectory simulation. No toolboxes needed.
close all; clc
p.d = 0.10; p.l1 = 0.15; p.l2 = 0.18;       % [m]
p.A  = [-p.d/2, p.d/2; 0, 0];               % motor positions (columns)
p.wm = [1; -1];                             % working mode: elbows outward
p.home = [0; 0.25];

check_math(p);
workspace_plot(p);
singularity_plot(p);
simulate(p);
end

%% Kinematics
function B = elbows(th, p)
B = p.A + p.l1*[cos(th)'; sin(th)'];
end

function th = ik(P, p)
r = P - p.A;                                % implicit expansion
rho = sqrt(sum(r.^2, 1))';
c = (p.l1^2 + rho.^2 - p.l2^2) ./ (2*p.l1*rho);
if any(abs(c) > 1), th = [NaN; NaN]; return, end
th = atan2(r(2,:), r(1,:))' + p.wm .* acos(c);
end

function P = fk(th, p)                      % "+" assembly mode
B = elbows(th, p);
v = B(:,2) - B(:,1);
q = norm(v);
if q > 2*p.l2 || q < 1e-9, P = [NaN; NaN]; return, end
P = mean(B, 2) + sqrt(p.l2^2 - q^2/4) * [-v(2); v(1)]/q;
end

function [J, Jx, Jq] = jacobian(P, th, p)   % Pdot = J*thdot
Jx = (P - elbows(th, p))';
dB = p.l1*[-sin(th)'; cos(th)'];
Jq = diag(sum(Jx .* dB', 2));
if nargout == 1 || abs(det(Jx)) > 1e-12
    J = Jx \ Jq;
else
    J = nan(2);
end
end

%% Verification
function check_math(p)
eFK = 0; eJ = 0; h = 1e-6; I = eye(2);
for k = 1:500
    P = p.home + 0.1*(rand(2,1) - 0.5);
    th = ik(P, p);
    eFK = max(eFK, norm(fk(th, p) - P));
    Jn = zeros(2);
    for j = 1:2
        Jn(:,j) = (fk(th + h*I(:,j), p) - fk(th - h*I(:,j), p)) / (2*h);
    end
    eJ = max(eJ, max(max(abs(Jn - jacobian(P, th, p)))));
end
fprintf('IK->FK max error: %.2e m\n', eFK);
fprintf('Jacobian vs finite difference: %.2e\n', eJ);
end

%% Workspace
function workspace_plot(p)
n = 401; R = p.l1 + p.l2;
x = linspace(-R, R, n);
[X, Y] = meshgrid(x, x);
reach = true(n);
for i = 1:2
    rho = hypot(X - p.A(1,i), Y - p.A(2,i));
    reach = reach & rho <= p.l1 + p.l2 & rho >= abs(p.l1 - p.l2);
end

par = nan(n); cnd = nan(n);
for k = find(reach)'
    P = [X(k); Y(k)];
    th = ik(P, p);
    if any(isnan(th)), continue, end
    [~, Jx, Jq] = jacobian(P, th, p);
    par(k) = det(Jx)/p.l2^2;
    if abs(par(k)) > 1e-9
        s = svd(Jx \ Jq);
        cnd(k) = s(2)/s(1);
    end
end

% Usable region: flood fill from home without crossing a singularity
[~, col] = min(abs(x - p.home(1)));
[~, row] = min(abs(x - p.home(2)));
ok = par > 1e-3;
usable = false(n); usable(row, col) = true;
cross = [0 1 0; 1 1 1; 0 1 0];
while true
    grown = conv2(double(usable), cross, 'same') > 0 & ok;
    if isequal(grown, usable), break, end
    usable = grown;
end
cellA = (x(2) - x(1))^2;
fprintf('Reachable area: %.4f m^2\n', nnz(reach)*cellA);
fprintf('Usable area:    %.4f m^2\n', nnz(usable)*cellA);

figure('Name', 'Workspace', 'Position', [100 100 1100 450]);
subplot(1,2,1); hold on
imagesc(x, x, double(reach) + double(usable));
colormap(gca, [1 1 1; 0.81 0.89 0.95; 0.44 0.66 0.86]); caxis([0 2])
contour(X, Y, par, [0 0], 'r', 'LineWidth', 1.5);
draw(p.home, ik(p.home, p), p, 'k');
axis equal tight; set(gca, 'YDir', 'normal')
title('Reachable (light), usable (dark), type 2 singularity (red)')

subplot(1,2,2)
c = cnd; c(~usable) = NaN;
h = imagesc(x, x, c); set(h, 'AlphaData', double(~isnan(c)));
axis equal tight; set(gca, 'YDir', 'normal'); colorbar
title('Dexterity 1/cond(J)')
end

function draw(P, th, p, col)
B = elbows(th, p);
pts = [p.A(:,1), B(:,1), P, B(:,2), p.A(:,2)];
plot(pts(1,:), pts(2,:), 'o-', 'Color', col, 'LineWidth', 1.5, ...
     'MarkerFaceColor', col);
end

%% Singular configurations
function singularity_plot(p)
figure('Name', 'Singularities', 'Position', [120 120 1200 380]);

subplot(1,3,1); hold on                     % type 1: leg 1 stretched
P = p.A(:,1) + (p.l1 + p.l2)*[cosd(70); sind(70)];
draw(P, ik(P, p), p, 'b'); axis equal
title('Type 1: leg 1 stretched')

subplot(1,3,2); hold on                     % type 2: distal collinear
t = acos(-(2*p.l2 - p.d)/(2*p.l1));
th = [t; pi - t];
draw(mean(elbows(th, p), 2), th, p, 'b'); axis equal
title('Type 2: distal links collinear')

subplot(1,3,3); hold on                     % type 2: elbows coincide
t = acos(p.d/(2*p.l1));
th = [t; pi - t];
B = elbows(th, p);
draw(B(:,1) + [0; p.l2], th, p, 'b');
a = linspace(0, 2*pi, 200);
plot(B(1,1) + p.l2*cos(a), B(2,1) + p.l2*sin(a), 'r--');
axis equal
title('Type 2: elbows coincide')
end

%% Trajectories
function s = quintic(u)
s = 10*u.^3 - 15*u.^4 + 6*u.^5;
end

function simulate(p)
T = 2; N = 200; t = linspace(0, T, N); dt = t(2) - t(1);
s = quintic(t/T);

circle = p.home + 0.05*[cos(2*pi*s); sin(2*pi*s)];
C = p.home + 0.04*[-1 1 1 -1 -1; -1 -1 1 1 -1];
square = [];
for i = 1:4
    square = [square, C(:,i) + (C(:,i+1) - C(:,i))*s]; %#ok<AGROW>
end
straight = [-0.10; 0.22] + [0.20; 0]*s;

paths = {circle, square, straight};
names = {'circle', 'square', 'line'};

figure('Name', 'Trajectories', 'Position', [140 80 1100 800]);
for k = 1:3
    P = paths{k}; M = size(P, 2);
    th = zeros(2, M); actual = zeros(2, M);
    for i = 1:M
        th(:,i) = ik(P(:,i), p);
        assert(~any(isnan(th(:,i))), '%s: unreachable point', names{k});
        actual(:,i) = fk(th(:,i), p);
    end
    th = unwrap(th, [], 2);
    v = [gradient(P(1,:), dt); gradient(P(2,:), dt)];
    w = zeros(2, M);
    for i = 1:M
        [J, Jx] = jacobian(P(:,i), th(:,i), p);
        assert(det(Jx)/p.l2^2 > 0.05, '%s: near singularity', names{k});
        w(:,i) = J \ v(:,i);
    end
    fprintf('%-6s: max error %.1e m, peak joint speed %.2f rad/s\n', ...
        names{k}, max(sqrt(sum((actual - P).^2, 1))), max(abs(w(:))));

    time = (0:M-1)*dt;
    subplot(3,3,3*k-2); hold on
    plot(P(1,:), P(2,:), 'k--'); plot(actual(1,:), actual(2,:), 'r');
    draw(P(:,1), th(:,1), p, [0.5 0.5 0.5]); axis equal
    title([names{k} ': path'])
    subplot(3,3,3*k-1); plot(time, rad2deg(th)); title('Motor angles [deg]')
    legend('motor 1', 'motor 2')
    subplot(3,3,3*k); plot(time, w); title('Motor speeds [rad/s]')
    xlabel('time [s]')
end

% Animation of the circle, saved as GIF
gifFile = 'five_bar_circle.gif';
fig = figure('Name', 'Animation', 'Color', 'w');
for i = 1:3:N
    clf; hold on
    plot(circle(1,1:i), circle(2,1:i), 'r', 'LineWidth', 1.5);
    draw(circle(:,i), ik(circle(:,i), p), p, 'k');
    axis equal; axis([-0.25 0.25 -0.1 0.4]); drawnow

    frame = getframe(fig);
    [imind, cmap] = rgb2ind(frame.cdata, 256);
    if i == 1
        imwrite(imind, cmap, gifFile, 'gif', 'LoopCount', Inf, 'DelayTime', 0.04);
    else
        imwrite(imind, cmap, gifFile, 'gif', 'WriteMode', 'append', 'DelayTime', 0.04);
    end
end
fprintf('Animation saved to %s\n', fullfile(pwd, gifFile));
end
