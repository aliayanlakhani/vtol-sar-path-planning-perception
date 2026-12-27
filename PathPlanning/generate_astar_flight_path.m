function [path, T, waypoints] = generate_astar_flight_path(start_pos, goal_pos, obstacle_grid, V_cruise)
%GENERATE_ASTAR_FLIGHT_PATH Computes a flyable 3D A* trajectory and speed profile
%for Drone_closed_loop using updated October 2026 kinematics and 3D plant.
%
% OUTPUT:
%   path:      N x 4 matrix [X, Y, Z, V] in world frame (Z up) at ~1 m spacing
%   T:         Recommended simulation stop time [s]
%   waypoints: Valid raw A* waypoints (M x 3)
%
% KINEMATIC & FLIGHT CONSTRAINTS APPLIED (2026-10 Controller specifications):
%   - Acceleration limit: aMax <= 3.0 m/s^2 (nominal 1.0 m/s^2 for smooth flight)
%   - Deceleration limit: dMax <= 3.0 m/s^2 (nominal 1.0 m/s^2)
%   - Bank angle limit:   phiMax = 35 deg for speed planning (bank reference <= 45 deg)
%   - Yaw rate limit:     psidotMax = 90 deg/s (1.57 rad/s)
%   - Min Turn Radius:    Rmin(V) = max(V^2 / (g * tand(35)), V / deg2rad(90))

if nargin < 1 || isempty(start_pos), start_pos = [1; 1; 2.0]; end
if nargin < 2 || isempty(goal_pos),  goal_pos  = [9; 9; 5.0]; end
if nargin < 4 || isempty(V_cruise),  V_cruise  = 8.0;         end   % nominal agile cruise speed [m/s]

% Constraints
g = 9.81;
a_acc = 1.0;          % nominal smooth acceleration [m/s^2]
a_dec = 1.0;          % nominal smooth deceleration [m/s^2]
phi_curve = 35.0;     % curve bank threshold [deg]
yaw_rate_max = deg2rad(90); % 90 deg/s

% 1. Run 3D A* Search
fprintf('Computing 3D A* path from [%.1f, %.1f, %.1f] to [%.1f, %.1f, %.1f]...\n', ...
    start_pos(1), start_pos(2), start_pos(3), goal_pos(1), goal_pos(2), goal_pos(3));

if nargin < 3 || isempty(obstacle_grid)
    % Default: load or generate grid matching initFcn_3D
    AStar_GridSize = 10;
    obstacle_grid = zeros(AStar_GridSize, AStar_GridSize, AStar_GridSize);
    % Populate some floating obstacles if none provided
    rng(42, 'twister');
    for k = 1:20
        rx = randi([2, AStar_GridSize-1]);
        ry = randi([2, AStar_GridSize-1]);
        rz = randi([2, AStar_GridSize-1]);
        obstacle_grid(ry, rx, rz) = 1;
    end
    obstacle_grid(round(start_pos(2)), round(start_pos(1)), round(start_pos(3))) = 0;
    obstacle_grid(round(goal_pos(2)), round(goal_pos(1)), round(goal_pos(3))) = 0;
end

% Call A* Planner
[~, path_matrix, path_count, ~] = A_Star_Planner_3D_Function(start_pos, goal_pos, obstacle_grid, 0);

if path_count < 2
    error('A* Planner failed to find a valid obstacle-free path.');
end

% Extract valid waypoints
raw_pts = path_matrix(:, 1:path_count)'; % M x 3 [X Y Z]

% 2. Smooth Waypoints using Spline with arc-length parameterization
dist_segs = sqrt(sum(diff(raw_pts, 1, 1).^2, 2));
total_dist = sum(dist_segs);
s_raw = [0; cumsum(dist_segs)];

% Resample to dense curve for curvature evaluation (~0.25 m)
s_dense = (0:0.25:total_dist)';
if s_dense(end) < total_dist
    s_dense = [s_dense; total_dist];
end
P_dense = interp1(s_raw, raw_pts, s_dense, 'spline');

% 3. Calculate Curvature along Path
% First and second derivatives w.r.t arc-length s
dP = gradient(P_dense')';      % tangent vector
ddP = gradient(dP')';          % curvature vector
ds = mean(diff(s_dense));
dP = dP / ds;
ddP = ddP / (ds^2);

cross_prod = cross(dP, ddP, 2);
kappa = sqrt(sum(cross_prod.^2, 2)) ./ (max(sqrt(sum(dP.^2, 2)), 1e-6).^3);

% 4. Compute Speed Profile V(s) based on Curvature & Kinematic Limits
% Max speed in curve: V_curve = min(sqrt(g * tand(phi) / kappa), yaw_rate_max / kappa)
V_limit = V_cruise * ones(size(s_dense));
for i = 1:numel(s_dense)
    if kappa(i) > 1e-4
        V_bank = sqrt(g * tand(phi_curve) / kappa(i));
        V_yaw  = yaw_rate_max / kappa(i);
        V_limit(i) = min([V_cruise, V_bank, V_yaw]);
    end
end

% Forward pass (acceleration limit): V(i) <= sqrt(V(i-1)^2 + 2 * a_acc * ds)
V_prof = zeros(size(s_dense));
V_prof(1) = min(V_limit(1), 1.0); % initial speed
for i = 2:numel(s_dense)
    ds_i = s_dense(i) - s_dense(i-1);
    V_prof(i) = min(V_limit(i), sqrt(V_prof(i-1)^2 + 2 * a_acc * ds_i));
end

% Backward pass (deceleration limit to exact stop at end V = 0)
V_prof(end) = 0.0;
for i = numel(s_dense)-1:-1:1
    ds_i = s_dense(i+1) - s_dense(i);
    V_prof(i) = min(V_prof(i), sqrt(V_prof(i+1)^2 + 2 * a_dec * ds_i));
end

% 5. Resample to ~1 m Spacing as Required by Controller
s_1m = (0:1.0:total_dist)';
if s_1m(end) < total_dist
    s_1m = [s_1m; total_dist];
end

P_1m = interp1(s_dense, P_dense, s_1m, 'linear');
V_1m = interp1(s_dense, V_prof, s_1m, 'linear');
V_1m(end) = 0.0; % ensure final point is exactly 0 for position hold

path = [P_1m, V_1m];
waypoints = raw_pts;

% Simulation stop time: integral of dt = ds / V + buffer
dt_approx = diff(s_dense) ./ max(V_prof(1:end-1), 0.5);
T_fly = sum(dt_approx);
T = ceil(T_fly + 15); % Add 15s settling buffer for position hold

fprintf('A* Trajectory generated successfully: %d points, length = %.1f m, duration = ~%.1f s.\n', ...
    size(path, 1), total_dist, T);
end
