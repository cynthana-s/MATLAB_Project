clc; clear; close all;

%% === Road Setup ===
carLen   = 4.7; % meters
carWidth = 8;   % wider for visualization
rearAxleRatio = 0.25;
laneWidth = carWidth * 2;

% Define road centerline
roadCenters = [0 50; 150 50; 300 75; 310 75; 400 0; 300 -50; 290 -50; 0 -50];

% Smooth interpolation
n = 1000;
x = interp1(1:size(roadCenters,1), roadCenters(:,1), linspace(1, size(roadCenters,1), n), 'pchip');
y = interp1(1:size(roadCenters,1), roadCenters(:,2), linspace(1, size(roadCenters,1), n), 'pchip');

%% === Normals to Define Track Width ===
dx = gradient(x); dy = gradient(y);
norms = sqrt(dx.^2 + dy.^2);
nx = -dy ./ norms;
ny = dx ./ norms;

x_outer = x + laneWidth * nx;
y_outer = y + laneWidth * ny;
x_inner = x - laneWidth * nx;
y_inner = y - laneWidth * ny;

%% === Shift Everything to Positive Quadrant ===
min_x = min([x_outer(:); x_inner(:)]);
min_y = min([y_outer(:); y_inner(:)]);
offset_x = abs(min_x) + 20;
offset_y = abs(min_y) + 20;

x_outer_shifted = x_outer + offset_x;
y_outer_shifted = y_outer + offset_y;
x_inner_shifted = x_inner + offset_x;
y_inner_shifted = y_inner + offset_y;
x_shifted = x + offset_x;
y_shifted = y + offset_y;

%% === Define Binary Occupancy Map ===
W = ceil(max([x_outer_shifted(:); x_inner_shifted(:)])) + 10;
H = ceil(max([y_outer_shifted(:); y_inner_shifted(:)])) + 10;

map = binaryOccupancyMap(W, H, 1);  % width, height

% Create road mask using poly2mask
x_poly = [x_outer_shifted fliplr(x_inner_shifted)];
y_poly = [y_outer_shifted fliplr(y_inner_shifted)];
roadMask = poly2mask(x_poly, y_poly, H, W);

%% === Add Obstacles ===
obstacleMask = false(H, W);
obsW_vert = 3; obsH_vert = 40;

% Format: [trackIndex, isOuter]
obstacleConfig = [
    40, 1;     % Start - outer
    80, 0;     % Start - inner
    180, 0;    % Start - inner
    300, 1;    % Mid - outer
    500, 0;    % Mid - inner
    825, 0;    % End - inner
    880, 1;    % End - outer
    940, 0;    % End - inner
    970, 1     % End - outer
];

figure(1);
fill([x_outer_shifted fliplr(x_inner_shifted)], [y_outer_shifted fliplr(y_inner_shifted)], [1 1 1]*0.95);
hold on;
plot(x_shifted, y_shifted, 'k--', 'LineWidth', 1.5);
plot(x_outer_shifted, y_outer_shifted, 'r', 'LineWidth', 1);
plot(x_inner_shifted, y_inner_shifted, 'b', 'LineWidth', 1);

for i = 1:size(obstacleConfig, 1)
    idx = obstacleConfig(i, 1);
    useOuter = obstacleConfig(i, 2);
    if useOuter
        cx = x_outer_shifted(idx);
        cy = y_outer_shifted(idx);
        attachDir = -1;
    else
        cx = x_inner_shifted(idx);
        cy = y_inner_shifted(idx);
        attachDir = 1;
    end

    cx = cx + nx(idx) * attachDir * 2;
    cy = cy + ny(idx) * attachDir * 2;

    ox = [cx - obsW_vert/2, cx + obsW_vert/2, cx + obsW_vert/2, cx - obsW_vert/2];
    oy = [cy - obsH_vert/2, cy - obsH_vert/2, cy + obsH_vert/2, cy + obsH_vert/2];

    ox = round(ox); oy = round(oy);
    obstacleMask = obstacleMask | poly2mask(ox, oy, H, W);
    fill(ox, oy, 'k', 'EdgeColor', 'k');
end

% === Horizontal Obstacle Inside Curve from Outer Boundary ===
idx = 580;
cx = x_outer_shifted(idx);
cy = y_outer_shifted(idx);
attachDir = -1;  % Extend inward from outer

cx = cx + nx(idx) * attachDir * 2;
cy = cy + ny(idx) * attachDir * 2;

obsW_horiz = 40;
obsH_horiz = 3;

ox = [cx - obsW_horiz/2, cx + obsW_horiz/2, cx + obsW_horiz/2, cx - obsW_horiz/2];
oy = [cy - obsH_horiz/2, cy - obsH_horiz/2, cy + obsH_horiz/2, cy + obsH_horiz/2];

ox = round(ox); oy = round(oy);
obstacleMask = obstacleMask | poly2mask(ox, oy, H, W);
fill(ox, oy, 'k', 'EdgeColor', 'k');

%% === Final Map Update ===
roadMask(obstacleMask) = 0;
grid = ones(H, W);
grid(roadMask) = 0;
setOccupancy(map, grid);

%% === Final Map Plot ===
figure;
show(map);
title('Binary Occupancy Map with Obstacles');
xlabel('X [meters]'); ylabel('Y [meters]');

%% === Save the map ===
save("paath.mat", "map");
