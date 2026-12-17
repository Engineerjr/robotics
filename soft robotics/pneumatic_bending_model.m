%% PneuNet Pneumatic Bending Actuator - Constant Curvature Model
% Maps chamber pressure -> curvature -> bending angle -> tip position.
%
% Model idea:
%   1) Pressure P creates a bending moment:   M = eta * P * A_c * d
%   2) The silicone body resists with a (slightly) stiffening spring:
%          M = EI * kappa * (1 + beta * kappa^2)
%   3) Constant curvature assumption: the backbone is a circular arc
%          theta = kappa * L
%          x(s) = (1 - cos(kappa*s)) / kappa     (lateral)
%          z(s) = sin(kappa*s) / kappa           (along initial axis)
%
% Tune the parameters below to match your own actuator / experiments.
% Tested for MATLAB R2016b or newer (local functions inside a script).

clear; clc; close all;

%% 1. Parameters (SI units)
p.L    = 0.10;      % actuator length [m]
p.E    = 0.55e6;    % Young's modulus of silicone (Dragon Skin ~0.5 MPa) [Pa]
p.w    = 0.020;     % cross-section width [m]
p.h    = 0.010;     % cross-section height [m]
p.Ac   = 0.020*0.008; % effective chamber area loaded by pressure [m^2]
p.d    = 0.005;     % moment arm of pressure force about neutral axis [m]
p.eta  = 0.30;      % efficiency factor (wall gaps, expansion losses, etc.)
p.beta = 0.002;     % strain-stiffening coefficient [m^2]

p.I  = p.w * p.h^3 / 12;   % second moment of area [m^4]
p.EI = p.E * p.I;          % bending stiffness [N*m^2]

%% 2. Pressure sweep
P_kPa = linspace(0, 60, 61);     % 0 to 60 kPa
P     = P_kPa * 1e3;             % [Pa]

kappa = zeros(size(P));
theta = zeros(size(P));
tip   = zeros(2, numel(P));      % [x; z]

for i = 1:numel(P)
    kappa(i) = pressure_to_curvature(P(i), p);
    theta(i) = kappa(i) * p.L;
    [x, z]   = arc_shape(kappa(i), p.L, 1);   % only the tip point
    tip(:, i) = [x; z];
end

%% 3. Plots
figure('Name', 'PneuNet model', 'Position', [100 100 1200 750]);

% (a) Pressure vs bending angle
subplot(2,2,1);
plot(P_kPa, rad2deg(theta), 'b-', 'LineWidth', 2);
grid on; xlabel('Pressure [kPa]'); ylabel('Bending angle \theta [deg]');
title('Pressure vs. bending angle');

% (b) Pressure vs curvature
subplot(2,2,2);
plot(P_kPa, kappa, 'r-', 'LineWidth', 2);
grid on; xlabel('Pressure [kPa]'); ylabel('Curvature \kappa [1/m]');
title('Pressure vs. curvature');

% (c) Tip trajectory
subplot(2,2,3);
plot(tip(1,:)*1e3, tip(2,:)*1e3, 'k-', 'LineWidth', 2); hold on;
scatter(tip(1,1:10:end)*1e3, tip(2,1:10:end)*1e3, 40, P_kPa(1:10:end), 'filled');
cb = colorbar; cb.Label.String = 'Pressure [kPa]';
axis equal; grid on;
xlabel('x [mm]'); ylabel('z [mm]');
title('Tip trajectory');

% (d) Actuator shapes at several pressures
subplot(2,2,4); hold on;
P_show = [0 15 30 45 60];
cols   = parula(numel(P_show));
for j = 1:numel(P_show)
    k = pressure_to_curvature(P_show(j)*1e3, p);
    [x, z] = arc_shape(k, p.L, 100);
    plot(x*1e3, z*1e3, 'Color', cols(j,:), 'LineWidth', 2.5, ...
        'DisplayName', sprintf('%d kPa', P_show(j)));
end
axis equal; grid on; legend('Location', 'best');
xlabel('x [mm]'); ylabel('z [mm]');
title('Backbone shape at different pressures');

%% 4. Animation (inflate then deflate)
figure('Name', 'Animation', 'Position', [150 150 500 600], 'Resize', 'off');
ax = axes; hold(ax, 'on'); grid(ax, 'on'); axis(ax, 'equal');
axis(ax, [-0.12 0.12 -0.02 0.12]*1e3);
xlabel('x [mm]'); ylabel('z [mm]');

h_arm  = plot(ax, 0, 0, 'b-', 'LineWidth', 5);
h_tip  = plot(ax, 0, 0, 'ro', 'MarkerFaceColor', 'r');
h_path = plot(ax, NaN, NaN, 'k--');
h_txt  = text(ax, -100, 105, '', 'FontSize', 12);

P_cycle = [linspace(0, 60e3, 60), linspace(60e3, 0, 60)];
trace = zeros(2, 0);

% --- Saving options ---
save_video = true;                         % set false to skip saving
save_gif   = true;                         % also save an animated GIF
video_name = 'pneunet_animation';          % file name without extension
fps        = 30;

if save_video
    try
        vw = VideoWriter(video_name, 'MPEG-4');          % .mp4
    catch
        vw = VideoWriter(video_name, 'Motion JPEG AVI'); % fallback (.avi)
    end
    vw.FrameRate = fps;
    open(vw);
end
gif_name = [video_name '.gif'];

for i = 1:numel(P_cycle)
    k = pressure_to_curvature(P_cycle(i), p);
    [x, z] = arc_shape(k, p.L, 60);
    trace(:, end+1) = [x(end); z(end)]; %#ok<SAGROW>

    set(h_arm,  'XData', x*1e3, 'YData', z*1e3);
    set(h_tip,  'XData', x(end)*1e3, 'YData', z(end)*1e3);
    set(h_path, 'XData', trace(1,:)*1e3, 'YData', trace(2,:)*1e3);
    set(h_txt,  'String', sprintf('P = %.1f kPa   \\theta = %.1f deg', ...
        P_cycle(i)/1e3, rad2deg(k*p.L)));
    drawnow;

    % --- Capture frame ---
    if save_video || save_gif
        img = frame2im(getframe(gcf));

        % H.264 needs even width/height and every frame the same size.
        % Fix the size from the first frame, then crop/pad all frames to it.
        if i == 1
            H0 = 2*floor(size(img,1)/2);
            W0 = 2*floor(size(img,2)/2);
        end
        canvas = uint8(255*ones(H0, W0, 3));
        h = min(H0, size(img,1));
        w = min(W0, size(img,2));
        canvas(1:h, 1:w, :) = img(1:h, 1:w, :);
        img = canvas;

        if save_video
            writeVideo(vw, im2frame(img));
        end
        if save_gif
            [A, map] = rgb2ind(img, 256);
            if i == 1
                imwrite(A, map, gif_name, 'gif', 'LoopCount', Inf, ...
                    'DelayTime', 1/fps);
            else
                imwrite(A, map, gif_name, 'gif', 'WriteMode', 'append', ...
                    'DelayTime', 1/fps);
            end
        end
    end
    pause(0.02);
end

if save_video
    close(vw);
    fprintf('Video saved as %s\n', vw.Filename);
end
if save_gif
    fprintf('GIF saved as %s\n', gif_name);
end

%% ---------------- Local functions ----------------

function kappa = pressure_to_curvature(P, p)
% Solve  EI*kappa*(1 + beta*kappa^2) = eta*P*Ac*d   for kappa.
% Cubic: EI*beta*k^3 + EI*k - M = 0 has exactly one real root (monotonic).
    M = p.eta * P * p.Ac * p.d;
    if M <= 0
        kappa = 0;
        return;
    end
    r = roots([p.EI*p.beta, 0, p.EI, -M]);
    r = real(r(abs(imag(r)) < 1e-9));
    kappa = max(r);
end

function [x, z] = arc_shape(kappa, L, n)
% Points along a circular-arc backbone of length L (n points from 0 to L).
% If n == 1 only the tip point is returned.
    if n == 1
        s = L;
    else
        s = linspace(0, L, n);
    end
    if abs(kappa) < 1e-9          % straight actuator
        x = zeros(size(s));
        z = s;
    else
        x = (1 - cos(kappa*s)) / kappa;
        z = sin(kappa*s) / kappa;
    end
end