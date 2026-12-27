function [path, T, waypoints, obstacle_grid, obs_info] = astar_3d_planner(cfg)
%ASTAR_3D_PLANNER 3D A* Path Planner with Dynamic Obstacles & Flight Profile Generator
% Designed for the 2026-10 Real Drone Multibody Model (Drone_closed_loop.slx).
%
% Inputs (optional struct cfg):
%   cfg.grid_size       [NX, NY, NZ] (default [30, 30, 15])
%   cfg.grid_res        cell size in meters (default 1.0 m)
%   cfg.start           [x; y; z] in world meters (default [2; 2; 10])
%   cfg.goal            [x; y; z] in world meters (default [28; 28; 10])
%   cfg.num_obstacles   number of floating obstacle cubes (default 20)
%   cfg.obstacle_size   cube edge in meters (default 2.0 m)
%   cfg.seed            random seed ('shuffle' or int, default 'shuffle')
%   cfg.V_cruise        cruise speed in m/s (default 2.5 m/s for agile hover navigation)
%   cfg.aMax            max acceleration in m/s^2 (default 1.5)
%   cfg.dMax            max deceleration in m/s^2 (default 1.5)
%   cfg.bankMax         max bank angle in deg (default 30 deg)
%   cfg.yawRateMax      max yaw rate in deg/s (default 60 deg/s)
%
% Outputs:
%   path:           N x 4 [X, Y, Z, V] resampled to ~1 m spacing in world frame
%   T:              Recommended simulation duration [s]
%   waypoints:      Raw 3D A* path waypoints (M x 3)
%   obstacle_grid:  Binary occupancy grid (NY x NX x NZ)
%   obs_info:       Obstacle centers and radii for visualization

if nargin < 1, cfg = struct(); end

% Default configurations
NX = get_field(cfg, 'grid_size', 30);
if numel(NX) == 1, NX = [NX, NX, 15]; end
NY = NX(2); NZ = NX(3); NX = NX(1);

res = get_field(cfg, 'grid_res', 1.0);
start_pos = get_field(cfg, 'start', [2; 2; 10.0]);
goal_pos  = get_field(cfg, 'goal',  [NX*res - 2; NY*res - 2; 10.0]);
num_obs   = get_field(cfg, 'num_obstacles', 22);
obs_size  = get_field(cfg, 'obstacle_size', 2.0);
seed_val  = get_field(cfg, 'seed', 'shuffle');
% Physical flight controller limits (2026-10 colleague specifications):
%   - Max speed: 30 m/s
%   - Max accel: 1.0 m/s^2
%   - Max deceleration: 0.5 m/s^2 (full flight)
%   - Min Turn radius: R >= V^2 / (g * tan(30 deg)) -> max bank 30 deg
%   - Turn rate (hover): 45 deg/s
%   - Hover <= 12 m/s, transition 12..24 m/s, full flight >= 24 m/s
V_cruise  = min(get_field(cfg, 'V_cruise', 4.0), 30.0);
aMax      = min(get_field(cfg, 'aMax', 1.0), 1.0);
dMax      = min(get_field(cfg, 'dMax', 0.5), 0.5);
bankMax   = min(get_field(cfg, 'bankMax', 30.0), 30.0);
yawRate_deg = min(get_field(cfg, 'yawRateMax', 45.0), 45.0);
yawRateMax= deg2rad(yawRate_deg);
g = 9.81;

% 1. Seed Random Generator for Obstacles
if ischar(seed_val) && strcmp(seed_val, 'shuffle')
    rng('shuffle');
else
    rng(seed_val);
end

% 2. Generate Random Floating Obstacles within Bounds
obstacle_grid = zeros(NY, NX, NZ);
obs_centers = [];

% Coordinate transforms (World <-> Grid)
origin_x = get_field(cfg, 'origin_x', 0.0);
origin_y = get_field(cfg, 'origin_y', -floor(NY / 2) * res);
origin_z = get_field(cfg, 'origin_z', 0.0);

w2g_x = @(x) max(1, min(NX, round((x - origin_x) / res) + 1));
w2g_y = @(y) max(1, min(NY, round((y - origin_y) / res) + 1));
w2g_z = @(z) max(1, min(NZ, round((z - origin_z) / res) + 1));

g2w_x = @(ix) origin_x + (double(ix) - 1) * res;
g2w_y = @(iy) origin_y + (double(iy) - 1) * res;
g2w_z = @(iz) origin_z + (double(iz) - 1) * res;

% Convert start & goal to grid coordinates
s_ix = w2g_x(start_pos(1));
s_iy = w2g_y(start_pos(2));
s_iz = w2g_z(start_pos(3));

g_ix = w2g_x(goal_pos(1));
g_iy = w2g_y(goal_pos(2));
g_iz = w2g_z(goal_pos(3));

% Obstacle generation: Custom or Random
pad_margin = ceil(obs_size / res);
half_box = max(1, round((obs_size / res) / 2));

if isfield(cfg, 'custom_obstacles') && ~isempty(cfg.custom_obstacles)
    c_obs = cfg.custom_obstacles;
    obs_size = c_obs.size;
    half_box = max(1, round((obs_size / res) / 2));
    for k = 1:size(c_obs.centers, 1)
        ox = w2g_x(c_obs.centers(k, 1));
        oy = w2g_y(c_obs.centers(k, 2));
        oz = w2g_z(c_obs.centers(k, 3));
        x_range = max(1, ox - half_box) : min(NX, ox + half_box);
        y_range = max(1, oy - half_box) : min(NY, oy + half_box);
        z_range = max(1, oz - half_box) : min(NZ, oz + half_box);
        obstacle_grid(y_range, x_range, z_range) = 1;
    end
    obs_centers = c_obs.centers;
    placed = size(obs_centers, 1);
else
    attempts = 0;
    placed = 0;
    while placed < num_obs && attempts < 500
        attempts = attempts + 1;
        ox = randi([pad_margin + 2, NX - pad_margin - 2]);
        oy = randi([pad_margin + 2, NY - pad_margin - 2]);
        oz = randi([3, NZ - 2]);
        
        % Clear zone around start and goal
        dist_start = norm([ox - s_ix, oy - s_iy, oz - s_iz]);
        dist_goal  = norm([ox - g_ix, oy - g_iy, oz - g_iz]);
        
        if dist_start < 4 || dist_goal < 4
            continue;
        end
        
        % Mark cube in grid
        x_range = max(1, ox - half_box) : min(NX, ox + half_box);
        y_range = max(1, oy - half_box) : min(NY, oy + half_box);
        z_range = max(1, oz - half_box) : min(NZ, oz + half_box);
        
        obstacle_grid(y_range, x_range, z_range) = 1;
        obs_centers = [obs_centers; g2w_x(ox), g2w_y(oy), g2w_z(oz)]; %#ok<AGROW>
        placed = placed + 1;
    end
end

% Ensure start and goal cells are strictly 0
obstacle_grid(s_iy, s_ix, s_iz) = 0;
obstacle_grid(g_iy, g_ix, g_iz) = 0;

obs_info.centers = obs_centers;
obs_info.size = obs_size;
obs_info.bounds = [origin_x, origin_x + (NX-1)*res; origin_y, origin_y + (NY-1)*res; origin_z, origin_z + (NZ-1)*res];

fprintf('Generated %d random 3D obstacles within [%.0f x %.0f x %.0f] m bounds.\n', ...
    placed, NX*res, NY*res, NZ*res);

% 3. Fast Vectorized Soft C-Space Proximity Cost Map
kernel = ones(3, 3, 3);
pad_map = convn(double(obstacle_grid), kernel, 'same');
proximity_cost = 5.0 * (pad_map > 0 & obstacle_grid == 0);

% 4. Fast 3D A* Search with Priority List
g_cost = inf(NY, NX, NZ);
f_cost = inf(NY, NX, NZ);
closed_set = false(NY, NX, NZ);

parent_x = zeros(NY, NX, NZ, 'int16');
parent_y = zeros(NY, NX, NZ, 'int16');
parent_z = zeros(NY, NX, NZ, 'int16');

start_lin = sub2ind([NY, NX, NZ], s_iy, s_ix, s_iz);
g_cost(s_iy, s_ix, s_iz) = 0;
h_init = norm([s_ix - g_ix, s_iy - g_iy, s_iz - g_iz]);
f_cost(s_iy, s_ix, s_iz) = h_init;

% Open list stored as compact vector of linear indices
open_list = int32(start_lin);
open_f    = h_init;
in_open   = false(NY, NX, NZ);
in_open(s_iy, s_ix, s_iz) = true;

% 26-connectivity neighbor offsets
[dx, dy, dz] = meshgrid(-1:1, -1:1, -1:1);
dx = dx(:); dy = dy(:); dz = dz(:);
zeros_idx = (dx == 0 & dy == 0 & dz == 0);
dx(zeros_idx) = []; dy(zeros_idx) = []; dz(zeros_idx) = [];
step_costs = sqrt(dx.^2 + dy.^2 + dz.^2);

found_path = false;
iter = 0;
max_iter = 100000;

while ~isempty(open_list) && iter < max_iter
    iter = iter + 1;
    
    % Pick node with minimum f_cost from open_list
    [~, best_pos] = min(open_f);
    curr_lin = open_list(best_pos);
    
    % Pop from open list
    open_list(best_pos) = [];
    open_f(best_pos) = [];
    
    [curr_y, curr_x, curr_z] = ind2sub([NY, NX, NZ], curr_lin);
    if closed_set(curr_y, curr_x, curr_z)
        continue;
    end
    closed_set(curr_y, curr_x, curr_z) = true;
    
    % Goal check
    if curr_x == g_ix && curr_y == g_iy && curr_z == g_iz
        found_path = true;
        break;
    end
    
    curr_g = g_cost(curr_y, curr_x, curr_z);
    
    for i = 1:numel(dx)
        nx_ = curr_x + dx(i);
        ny_ = curr_y + dy(i);
        nz_ = curr_z + dz(i);
        
        if nx_ < 1 || nx_ > NX || ny_ < 1 || ny_ > NY || nz_ < 1 || nz_ > NZ
            continue;
        end
        if closed_set(ny_, nx_, nz_) || obstacle_grid(ny_, nx_, nz_) == 1
            continue;
        end
        
        tentative_g = curr_g + step_costs(i) + proximity_cost(ny_, nx_, nz_);
        
        if tentative_g < g_cost(ny_, nx_, nz_)
            parent_x(ny_, nx_, nz_) = curr_x;
            parent_y(ny_, nx_, nz_) = curr_y;
            parent_z(ny_, nx_, nz_) = curr_z;
            
            g_cost(ny_, nx_, nz_) = tentative_g;
            h = norm([nx_ - g_ix, ny_ - g_iy, nz_ - g_iz]);
            f_val = tentative_g + h;
            f_cost(ny_, nx_, nz_) = f_val;
            
            open_list(end + 1) = int32(sub2ind([NY, NX, NZ], ny_, nx_, nz_)); %#ok<AGROW>
            open_f(end + 1) = f_val; %#ok<AGROW>
        end
    end
end

if ~found_path
    error('A* search could not find a collision-free path. Try reducing obstacles or rerunning.');
end

% 5. Reconstruct Path from Goal to Start
raw_pts = [g2w_x(g_ix), g2w_y(g_iy), g2w_z(g_iz)];
cx = g_ix; cy = g_iy; cz = g_iz;

while ~(cx == s_ix && cy == s_iy && cz == s_iz)
    px = double(parent_x(cy, cx, cz));
    py = double(parent_y(cy, cx, cz));
    pz = double(parent_z(cy, cx, cz));
    if px == 0 && py == 0 && pz == 0, break; end
    raw_pts = [g2w_x(px), g2w_y(py), g2w_z(pz); raw_pts]; %#ok<AGROW>
    cx = px; cy = py; cz = pz;
end

waypoints = raw_pts;
fprintf('A* found raw path with %d waypoints.\n', size(waypoints, 1));

% 6. Path Smoothing using Arc-Length Spline
dist_segs = sqrt(sum(diff(waypoints, 1, 1).^2, 2));
s_cum = [0; cumsum(dist_segs)];
total_L = s_cum(end);

% Dense interpolation (~0.2 m)
s_dense = (0:0.2:total_L)';
if s_dense(end) < total_L, s_dense = [s_dense; total_L]; end
P_dense = interp1(s_cum, waypoints, s_dense, 'spline');

% 7. Curvature & Kinematic Speed Limiting
dP = gradient(P_dense')';
ddP = gradient(dP')';
ds = mean(diff(s_dense));
dP = dP / ds;
ddP = ddP / (ds^2);

cross_p = cross(dP, ddP, 2);
kappa = sqrt(sum(cross_p.^2, 2)) ./ max(sqrt(sum(dP.^2, 2)).^3, 1e-6);

% Speed envelope: V_curve = min(sqrt(g * tan(phiMax) / kappa), yawRateMax / kappa)
V_limit = V_cruise * ones(size(s_dense));
for i = 1:numel(s_dense)
    if kappa(i) > 1e-4
        V_bank = sqrt(g * tand(bankMax) / kappa(i));
        V_yaw  = yawRateMax / kappa(i);
        V_limit(i) = min([V_cruise, V_bank, V_yaw]);
    end
end

% Forward acceleration pass: V(i) <= sqrt(V(i-1)^2 + 2*aMax*ds)
V_prof = zeros(size(s_dense));
V_prof(1) = min(V_limit(1), 1.0);
for i = 2:numel(s_dense)
    ds_i = s_dense(i) - s_dense(i-1);
    V_prof(i) = min(V_limit(i), sqrt(V_prof(i-1)^2 + 2 * aMax * ds_i));
end

% Backward deceleration pass to exact stop V = 0: V(i) <= sqrt(V(i+1)^2 + 2*dMax*ds)
V_prof(end) = 0.0;
for i = numel(s_dense)-1:-1:1
    ds_i = s_dense(i+1) - s_dense(i);
    V_prof(i) = min(V_prof(i), sqrt(V_prof(i+1)^2 + 2 * dMax * ds_i));
end

% 8. Resample to ~1 m Spacing as Required by the Controller
s_1m = (0:1.0:total_L)';
if s_1m(end) < total_L, s_1m = [s_1m; total_L]; end

P_1m = interp1(s_dense, P_dense, s_1m, 'linear');
V_1m = interp1(s_dense, V_prof, s_1m, 'linear');
V_1m(end) = 0.0;

path = [P_1m, V_1m];

% Estimated simulation duration + 10s settling buffer
dt_approx = diff(s_dense) ./ max(V_prof(1:end-1), 0.5);
T = ceil(sum(dt_approx) + 10);

fprintf('Smooth trajectory ready: %d points, length = %.1f m, duration = %d s.\n', ...
    size(path, 1), total_L, T);
end

function val = get_field(s, f, default_val)
if isfield(s, f) && ~isempty(s.(f)), val = s.(f); else, val = default_val; end
end
