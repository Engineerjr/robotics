function transform_3d_visualizer
% Interactive 3D coordinate transformation visualizer.
% Order: rotate about X, then Y, then Z (fixed world axes), then translate.
%   M = T * Rz * Ry * Rx

% Box with unequal sides (one point per column), so orientation is clear
V = [0 2 2 0 0 2 2 0;
     0 0 1 1 0 0 1 1;
     0 0 0 0 1.5 1.5 1.5 1.5];
F = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
A = 2.8 * eye(3);                     % body axis tips
colors = {'r', [0 0.6 0], 'b'};
axisName = {'X', 'Y', 'Z'};

fig = figure('Name', '3D Transformation Visualizer', ...
             'NumberTitle', 'off', 'Position', [100 100 1100 650]);
ax = axes('Parent', fig, 'Position', [0.06 0.08 0.58 0.86]);
hold(ax, 'on'); grid(ax, 'on'); axis(ax, 'equal');
axis(ax, [-8 8 -8 8 -8 8]); view(ax, 35, 25);
xlabel(ax, 'X'); ylabel(ax, 'Y'); zlabel(ax, 'Z');

% World axes (dashed)
for i = 1:3
    e = zeros(3, 2); e(i, :) = [-8 8];
    plot3(ax, e(1,:), e(2,:), e(3,:), '--', 'Color', colors{i});
end

% Original (grey) and transformed (orange) box
patch(ax, 'Vertices', V', 'Faces', F, 'FaceColor', [0.6 0.6 0.6], ...
      'FaceAlpha', 0.25);
hBox = patch(ax, 'Vertices', V', 'Faces', F, ...
             'FaceColor', [1 0.6 0.1], 'FaceAlpha', 0.75);

% Body axes that move with the box
hAxis = gobjects(1, 3);
hTag  = gobjects(1, 3);
for i = 1:3
    hAxis(i) = plot3(ax, [0 0], [0 0], [0 0], ...
                     'Color', colors{i}, 'LineWidth', 3);
    hTag(i) = text(ax, 0, 0, 0, [axisName{i} ''''], ...
                   'Color', colors{i}, 'FontWeight', 'bold');
end

% Sliders: three rotations (degrees), three translations
names  = {'Rot X', 'Rot Y', 'Rot Z', 'Move X', 'Move Y', 'Move Z'};
limits = [180 180 180 5 5 5];
s      = gobjects(1, 6);
lbl    = gobjects(1, 6);
for k = 1:6
    y = 0.92 - 0.075 * (k - 1);
    lbl(k) = uicontrol(fig, 'Style', 'text', 'Units', 'normalized', ...
        'Position', [0.67 y 0.11 0.04], 'HorizontalAlignment', 'left');
    s(k) = uicontrol(fig, 'Style', 'slider', 'Units', 'normalized', ...
        'Position', [0.78 y 0.2 0.04], 'Min', -limits(k), ...
        'Max', limits(k), 'Value', 0);
    addlistener(s(k), 'Value', 'PostSet', @(~, ~) update());
end

uicontrol(fig, 'Style', 'pushbutton', 'String', 'Reset', ...
    'Units', 'normalized', 'Position', [0.67 0.44 0.31 0.05], ...
    'Callback', @(~, ~) reset());
info = uicontrol(fig, 'Style', 'text', 'Units', 'normalized', ...
    'Position', [0.67 0.08 0.31 0.33], 'FontName', 'FixedWidth', ...
    'FontSize', 11, 'HorizontalAlignment', 'left');

update();

    function update()
        p = arrayfun(@(h) h.Value, s);
        Rx = [1 0 0; 0 cosd(p(1)) -sind(p(1)); 0 sind(p(1)) cosd(p(1))];
        Ry = [cosd(p(2)) 0 sind(p(2)); 0 1 0; -sind(p(2)) 0 cosd(p(2))];
        Rz = [cosd(p(3)) -sind(p(3)) 0; sind(p(3)) cosd(p(3)) 0; 0 0 1];
        R = Rz * Ry * Rx;
        t = p(4:6).';
        M = [R, t(:); 0 0 0 1];       % 4x4 homogeneous matrix

        Q = M * [V; ones(1, size(V, 2))];
        set(hBox, 'Vertices', Q(1:3, :)');

        origin = M(1:3, 4);
        for j = 1:3
            tip = R * A(:, j) + origin;
            set(hAxis(j), 'XData', [origin(1) tip(1)], ...
                          'YData', [origin(2) tip(2)], ...
                          'ZData', [origin(3) tip(3)]);
            set(hTag(j), 'Position', tip');
        end

        for j = 1:6
            set(lbl(j), 'String', sprintf('%s: %.1f', names{j}, p(j)));
        end
        set(info, 'String', [{'M = T*Rz*Ry*Rx'; ''}; ...
            cellstr(num2str(M, '%8.3f'))]);
    end

    function reset()
        set(s, 'Value', 0);
        update();
    end
end
