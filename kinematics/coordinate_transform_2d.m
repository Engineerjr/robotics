%% Project 1: 2D Coordinate Transformation
% Rotation, translation and combined transformations using
% homogeneous coordinates. Requires MATLAB R2018b or newer.
clear; clc; close all;

%% 1. Input data
% Each column is one point [x; y]. An asymmetric "L" shape makes
% the rotation easy to see.
P = [1 4 4 2 2 1;
     1 1 2 2 5 5];

theta = 45;        % rotation angle in degrees (counter-clockwise)
tx = 3;            % translation along x
ty = 2;            % translation along y

%% 2. Transformation matrices (3x3 homogeneous)
R = rotationMatrix(theta);
T = translationMatrix(tx, ty);

%% 3. Apply transformations
P_rot   = applyTransform(R, P);        % rotation only
P_trans = applyTransform(T, P);        % translation only
P_RT    = applyTransform(T * R, P);    % rotate FIRST, then translate
P_TR    = applyTransform(R * T, P);    % translate FIRST, then rotate

% Rotation about the centroid (mean of the vertices):
% move to origin, rotate, move back
c = mean(P, 2);
M_c = translationMatrix(c(1), c(2)) * R * translationMatrix(-c(1), -c(2));
P_cent = applyTransform(M_c, P);

%% 4. Display results
disp('Rotation matrix R:');    disp(R);
disp('Translation matrix T:'); disp(T);

names   = {'Original', 'Rotated', 'Translated', ...
           'Rotate then Translate', 'Translate then Rotate', ...
           'Rotate about Centroid'};
results = {P, P_rot, P_trans, P_RT, P_TR, P_cent};

for k = 1:numel(results)
    fprintf('\n%s:\n', names{k});
    fprintf('   (%7.3f, %7.3f)\n', results{k});
end

% Check: the inverse transform should recover the original points
P_back = applyTransform(inv(T * R), P_RT);
fprintf('\nMaximum error after inverse transform: %.2e\n', ...
        max(abs(P_back(:) - P(:))));

%% 5. Visualization
% Common axis limits so all plots can be compared fairly
allPts = [results{:}, [0; 0]];
xl = [min(allPts(1,:)) - 1, max(allPts(1,:)) + 1];
yl = [min(allPts(2,:)) - 1, max(allPts(2,:)) + 1];

figure('Name', '2D Coordinate Transformations', ...
       'Position', [100 100 1200 700]);

for k = 2:numel(results)
    subplot(2, 3, k - 1);
    plotBeforeAfter(P, results{k}, names{k}, xl, yl);
end

% Sixth panel: compare the order of operations
subplot(2, 3, 6);
plotShape(P,    'b-o', 'Original');   hold on;
plotShape(P_RT, 'r-s', 'R then T');
plotShape(P_TR, 'g-^', 'T then R');
formatAxes('Order Matters', xl, yl);

sgtitle(sprintf('\\theta = %g^\\circ,  t_x = %g,  t_y = %g', theta, tx, ty));

%% Local functions
function R = rotationMatrix(thetaDeg)
    R = [cosd(thetaDeg), -sind(thetaDeg), 0;
         sind(thetaDeg),  cosd(thetaDeg), 0;
         0,               0,              1];
end

function T = translationMatrix(tx, ty)
    T = [1 0 tx;
         0 1 ty;
         0 0 1];
end

function Q = applyTransform(M, P)
    Ph = [P; ones(1, size(P, 2))];   % to homogeneous coordinates
    Qh = M * Ph;
    Q  = Qh(1:2, :);                 % back to Cartesian
end

function plotShape(P, style, label)
    Pc = [P, P(:, 1)];               % close the polygon
    plot(Pc(1,:), Pc(2,:), style, 'LineWidth', 1.5, ...
         'DisplayName', label);
end

function plotBeforeAfter(P, Q, name, xl, yl)
    plotShape(P, 'b--o', 'Before');  hold on;
    plotShape(Q, 'r-s',  'After');
    for i = 1:size(P, 2)             % label matching points
        text(P(1,i), P(2,i), sprintf('  %d', i), 'Color', 'b');
        text(Q(1,i), Q(2,i), sprintf('  %d', i), 'Color', 'r');
    end
    formatAxes(name, xl, yl);
end

function formatAxes(name, xl, yl)
    xline(0, 'k:', 'HandleVisibility', 'off');
    yline(0, 'k:', 'HandleVisibility', 'off');
    grid on; axis equal;
    xlim(xl); ylim(yl);
    xlabel('x'); ylabel('y');
    title(name);
    legend('Location', 'best');
end
