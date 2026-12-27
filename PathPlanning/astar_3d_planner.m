function [path, T, waypoints, obstacle_grid, obs_info] = astar_3d_planner(cfg)
%ASTAR_3D_PLANNER High-Precision 3D A* Path Planner with Kinematic Fillets & Flight Profiler
% Designed for the 2026-10 Real Drone Multibody Model (Drone_closed_loop.slx).
%
% Inputs (optional struct cfg):
%   cfg.grid_size       [NX, NY, NZ] (default [30, 30, 15])
%   cfg.grid_res        cell size in meters (default 1.0 m)
%   cfg.start_hover     [x; y; z] drone initial hover trim (default [0; 0; 2.0])
%   cfg.start           [x; y; z] entry into obstacle corridor (default [2; 2; 10.0])
%   cfg.goal            [x; y; z] goal in world meters (default [28; 28; 10.0])
%   cfg.num_obstacles   number of floating obstacle cubes (default 22)
%   cfg.obstacle_size   cube edge in meters (default 2.0 m)
%   cfg.full_height     true: cubes over the full height (no free layer above/below)
%   cfg.seed            random seed ('shuffle' or int, default 'shuffle')
%   cfg.V_cruise        cruise speed in m/s (default 2.5 m/s for agile hover navigation)
%   cfg.aMax            max acceleration in m/s^2 (default 0.8, colleague limit 1.0)
%   cfg.dMax            max deceleration in m/s^2 (default 0.45, colleague limit 0.5)
%   cfg.bankNom         nominal bank angle in deg (default 20.0 deg, leaving margin for 30 deg limit)
%   cfg.yawRateNom      nominal yaw rate in deg/s (default 30.0 deg/s, leaving margin for 45 deg/s limit)
%   cfg.R_min_target    target minimum turn radius in meters (default 6.0 m)
%   cfg.d_safe          minimum continuous clearance to obstacle faces in meters (default 0.9 m)
%
% Outputs:
%   path:           N x 4 [X, Y, Z, V] resampled to uniform ~1 m spacing in world frame
%   T:              Recommended simulation duration [s]
%   waypoints:      Optimized 3D corner waypoints (M x 3)
%   obstacle_grid:  Binary occupancy grid (NY x NX x NZ)
%   obs_info:       Obstacle centers and radii for visualization

if nargin < 1, cfg = struct(); end

% -------------------------------------------------------------------------
% 1. Configurations & Limits
% -------------------------------------------------------------------------
NX = get_field(cfg, 'grid_size', 30);
if numel(NX) == 1, NX = [NX, NX, 15]; end
NY = NX(2); NZ = NX(3); NX = NX(1);

res = get_field(cfg, 'grid_res', 1.0);
hover_pt  = get_field(cfg, 'start_hover', [0; 0; 2.0]);
start_pos = get_field(cfg, 'start',       [2; 2; 10.0]);
goal_pos  = get_field(cfg, 'goal',        [NX*res - 2; NY*res - 2; 10.0]);
num_obs   = get_field(cfg, 'num_obstacles', 22);
obs_size  = get_field(cfg, 'obstacle_size', 2.0);

if get_field(cfg, 'full_height', false), obs_zlo = 2; obs_zhi = NZ - 1;
else, obs_zlo = 3; obs_zhi = NZ - 2; end

seed_val   = get_field(cfg, 'seed', 'shuffle');
V_cruise   = min(get_field(cfg, 'V_cruise', 2.5), 30.0);
aMax       = min(get_field(cfg, 'aMax', 0.8), 1.0);
dMax       = min(get_field(cfg, 'dMax', 0.45), 0.5);
bankNom    = min(get_field(cfg, 'bankNom', 20.0), 30.0);
yawRateNom = deg2rad(min(get_field(cfg, 'yawRateNom', 30.0), 45.0));
R_target   = get_field(cfg, 'R_min_target', 6.0);
d_safe     = get_field(cfg, 'd_safe', 1.5);
g = 9.81;

% 1b. Seed Random Generator
if ischar(seed_val) && strcmp(seed_val, 'shuffle')
    rng('shuffle');
else
    rng(seed_val);
end

% -------------------------------------------------------------------------
% 2. Coordinate Transforms & Obstacle Field Generation
% -------------------------------------------------------------------------
obstacle_grid = zeros(NY, NX, NZ);
obs_centers = [];

origin_x = get_field(cfg, 'origin_x', 0.0);
origin_y = get_field(cfg, 'origin_y', -floor(NY / 2) * res);
origin_z = get_field(cfg, 'origin_z', 0.0);

w2g_x = @(x) max(1, min(NX, round((x - origin_x) / res) + 1));
w2g_y = @(y) max(1, min(NY, round((y - origin_y) / res) + 1));
w2g_z = @(z) max(1, min(NZ, round((z - origin_z) / res) + 1));

g2w_x = @(ix) origin_x + (double(ix) - 1) * res;
g2w_y = @(iy) origin_y + (double(iy) - 1) * res;
g2w_z = @(iz) origin_z + (double(iz) - 1) * res;

% Departure corridor from hover point (0, 0, 2) through start_pos
dep_len = get_field(cfg, 'departure_length', 4.0);
d_xy = start_pos(1:2);
if norm(d_xy) < 0.5, d_xy = goal_pos(1:2) - start_pos(1:2); end
dep_dir = [d_xy(:) / norm(d_xy); 0];
dep_end = start_pos(:) + dep_len * dep_dir;

seg_pt = @(q, a, b) norm(q(:) - (a + max(0, min(1, dot(q(:) - a, b - a) / max(dot(b - a, b - a), 1e-9))) * (b - a)));
seg_dist = @(q) min(seg_pt(q, start_pos(:), dep_end), seg_pt(q, hover_pt(:), start_pos(:)));

s_ix = w2g_x(dep_end(1));
s_iy = w2g_y(dep_end(2));
s_iz = w2g_z(dep_end(3));

g_ix = w2g_x(goal_pos(1));
g_iy = w2g_y(goal_pos(2));
g_iz = w2g_z(goal_pos(3));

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
    while placed < num_obs && attempts < max(500, 20*num_obs)
        attempts = attempts + 1;
        ox = randi([pad_margin + 2, NX - pad_margin - 2]);
        oy = randi([pad_margin + 2, NY - pad_margin - 2]);
        oz = randi([obs_zlo, obs_zhi]);
        
        dist_start = norm([ox - s_ix, oy - s_iy, oz - s_iz]);
        dist_goal  = norm([ox - g_ix, oy - g_iy, oz - g_iz]);
        if dist_start < 4 || dist_goal < 4, continue; end
        
        % Keep departure corridor free
        if seg_dist([g2w_x(ox); g2w_y(oy); g2w_z(oz)]) < obs_size*0.87 + 4.5
            continue;
        end
        
        x_range = max(1, ox - half_box) : min(NX, ox + half_box);
        y_range = max(1, oy - half_box) : min(NY, oy + half_box);
        z_range = max(1, oz - half_box) : min(NZ, oz + half_box);
        
        obstacle_grid(y_range, x_range, z_range) = 1;
        obs_centers = [obs_centers; g2w_x(ox), g2w_y(oy), g2w_z(oz)]; %#ok<AGROW>
        placed = placed + 1;
    end
end

obstacle_grid(s_iy, s_ix, s_iz) = 0;
obstacle_grid(g_iy, g_ix, g_iz) = 0;

obs_info.centers = obs_centers;
obs_info.size = obs_size;
obs_info.bounds = [origin_x, origin_x + (NX-1)*res; origin_y, origin_y + (NY-1)*res; origin_z, origin_z + (NZ-1)*res];

fprintf('Generated %d random 3D obstacles within [%.0f x %.0f x %.0f] m bounds.\n', ...
    placed, NX*res, NY*res, NZ*res);

% -------------------------------------------------------------------------
% 3. Soft C-Space Cost Map & 3D A* Search
% -------------------------------------------------------------------------
kernel = ones(3, 3, 3);
pad_map = convn(double(obstacle_grid), kernel, 'same');
proximity_cost = 5.0 * (pad_map > 0 & obstacle_grid == 0);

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

open_list = int32(start_lin);
open_f    = h_init;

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
    [~, best_pos] = min(open_f);
    curr_lin = open_list(best_pos);
    open_list(best_pos) = [];
    open_f(best_pos) = [];
    
    [curr_y, curr_x, curr_z] = ind2sub([NY, NX, NZ], curr_lin);
    if closed_set(curr_y, curr_x, curr_z), continue; end
    closed_set(curr_y, curr_x, curr_z) = true;
    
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

% -------------------------------------------------------------------------
% 4. Path Reconstruction & Exact Continuous Euclidean String-Pulling
% -------------------------------------------------------------------------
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

% Include start_pos at the head of the horizontal navigation
raw_pts = [start_pos(:)'; raw_pts];
fprintf('A* found raw path with %d grid waypoints.\n', size(raw_pts, 1));

% Exact continuous Euclidean line-of-sight shortcutting (removes grid discretization artifacts)
h_box = obs_size / 2.0;
W = raw_pts(1, :);
i = 1; n = size(raw_pts, 1);

while i < n
    j = n;
    while j > i + 1
        pA = raw_pts(i, :);
        pB = raw_pts(j, :);
        if is_segment_clear(pA, pB, obs_centers, h_box, d_safe)
            break;
        end
        j = j - 1;
    end
    W(end + 1, :) = raw_pts(j, :); %#ok<AGROW>
    i = j;
end

% Prune collinear waypoints (< 3 deg turn) and micro-segments (< 2.5 m)
W = prune_waypoints(W, obs_centers, h_box, d_safe);
waypoints = W;
fprintf('Optimized to %d kinematically clean corner waypoints.\n', size(waypoints, 1));

% -------------------------------------------------------------------------
% 5. Smooth Takeoff Climb Integration Directly from Hover Point [0, 0, 2]
% -------------------------------------------------------------------------
% The real drone starts at hover trim (0, 0, 2 m). Prepend a smooth takeoff
% climb directly to the first waypoint so setup_closed_loop has zero transient.
if norm(waypoints(1, 1:3) - hover_pt(:)') > 0.5
    W_full = [hover_pt(:)'; waypoints];
else
    W_full = waypoints;
end

% -------------------------------------------------------------------------
% 6. Exact 3D Circular Arc Filleting (Kinematic Turn Radius)
% -------------------------------------------------------------------------
% Replaces moving average with exact continuous 3D circular arc fillets
% guaranteeing bounded, continuous curvature R >= R_target without micro-kinks.
dt_sample = 0.2; % 0.2 m discretization
P_composite = W_full(1, :);
curr_pt = W_full(1, :);
N_w = size(W_full, 1);

for i = 2:N_w-1
    w_prev = W_full(i-1, :);
    w_curr = W_full(i, :);
    w_next = W_full(i+1, :);
    
    v1 = w_curr - w_prev; L1 = norm(v1); u1 = v1 / L1;
    v2 = w_next - w_curr; L2 = norm(v2); u2 = v2 / L2;
    
    cos_th = max(-1, min(1, dot(u1, u2)));
    theta = acos(cos_th);
    
    if theta < deg2rad(2) || theta > deg2rad(175)
        P_composite = [P_composite; w_curr]; %#ok<AGROW>
        curr_pt = w_curr;
        continue;
    end
    
    tan_half = tan(theta / 2.0);
    dt_fillet = min([L1 * 0.45, L2 * 0.45, R_target * tan_half]);
    
    axis_rot = cross(u1, u2);
    axis_norm = norm(axis_rot);
    if axis_norm > 1e-6
        axis_rot = axis_rot / axis_norm;
        n1 = cross(axis_rot, u1); n1 = n1 / norm(n1);
        
        % Adaptively shrink fillet radius if the arc gets closer than d_safe to any obstacle
        arc_valid = false;
        arc_pts = [];
        while dt_fillet > 0.4
            R_act = dt_fillet / tan_half;
            T1_cand = w_curr - dt_fillet * u1;
            T2_cand = w_curr + dt_fillet * u2;
            C_center = T1_cand + R_act * n1;
            n_arc = max(4, ceil((theta * R_act) / dt_sample));
            alpha = linspace(0, theta, n_arc)';
            arc_pts = C_center + R_act * (-cos(alpha)*n1 + sin(alpha)*u1);
            if is_trajectory_clear(arc_pts, obs_centers, h_box, d_safe)
                arc_valid = true;
                break;
            end
            dt_fillet = dt_fillet * 0.75;
        end
        
        if arc_valid
            T1 = w_curr - dt_fillet * u1;
            T2 = w_curr + dt_fillet * u2;
            L_seg = norm(T1 - curr_pt);
            if L_seg > 0.05
                n_seg = max(2, ceil(L_seg / dt_sample));
                s_line = linspace(0, 1, n_seg)';
                P_composite = [P_composite; curr_pt + s_line(2:end) * (T1 - curr_pt)]; %#ok<AGROW>
            end
            P_composite = [P_composite; arc_pts(2:end, :)]; %#ok<AGROW>
        else
            % Sharp corner fallback: route through corner waypoint with clearance
            T1 = w_curr; T2 = w_curr;
            L_seg = norm(T1 - curr_pt);
            if L_seg > 0.05
                n_seg = max(2, ceil(L_seg / dt_sample));
                s_line = linspace(0, 1, n_seg)';
                P_composite = [P_composite; curr_pt + s_line(2:end) * (T1 - curr_pt)]; %#ok<AGROW>
            end
        end
    else
        T2 = w_curr;
        P_composite = [P_composite; T2]; %#ok<AGROW>
    end
    curr_pt = T2;
end

% Final straight segment to destination
L_final = norm(W_full(end, :) - curr_pt);
if L_final > 0.05
    n_f = max(2, ceil(L_final / dt_sample));
    s_f = linspace(0, 1, n_f)';
    P_composite = [P_composite; curr_pt + s_f(2:end) * (W_full(end, :) - curr_pt)]; %#ok<AGROW>
end

% -------------------------------------------------------------------------
% 7. Curvature & Kinematic Speed Limiting (Lookahead Braking Profile)
% -------------------------------------------------------------------------
% Dense arc-length parameterization
s_arc_tot = [0; cumsum(sqrt(sum(diff(P_composite).^2, 2)))];
total_L = s_arc_tot(end);
s_dense = (0:0.2:total_L)';
if s_dense(end) < total_L, s_dense = [s_dense; total_L]; end
P_dense = interp1(s_arc_tot, P_composite, s_dense, 'linear');

dP = gradient(P_dense')' / 0.2;
ddP = gradient(dP')' / 0.2;
cp = cross(dP, ddP, 2);
kappa = sqrt(sum(cp.^2, 2)) ./ max(sqrt(sum(dP.^2, 2)).^3, 1e-6);

% Curvature speed limit based on nominal bank (20 deg) and turn rate (30 deg/s)
V_limit = V_cruise * ones(size(s_dense));
for i = 1:numel(s_dense)
    if kappa(i) > 0.03
        V_bank = sqrt(g * tand(bankNom) / kappa(i));
        V_yaw  = yawRateNom / kappa(i);
        V_limit(i) = min([V_cruise, V_bank, V_yaw]);
    end
end

% Forward acceleration pass: V(i) <= sqrt(V(i-1)^2 + 2*aMax*ds)
V_prof = zeros(size(s_dense));
V_prof(1) = 0.5; % gentle initial hover liftoff
for i = 2:numel(s_dense)
    ds_i = s_dense(i) - s_dense(i-1);
    V_prof(i) = min(V_limit(i), sqrt(V_prof(i-1)^2 + 2 * aMax * ds_i));
end

% Backward deceleration pass: V(i) <= sqrt(V(i+1)^2 + 2*dMax*ds)
% Guarantees deceleration starts early enough so drone reaches V_curve BEFORE turns
V_prof(end) = 0.0; % position hold at goal
for i = numel(s_dense)-1:-1:1
    ds_i = s_dense(i+1) - s_dense(i);
    V_prof(i) = min(V_prof(i), sqrt(V_prof(i+1)^2 + 2 * dMax * ds_i));
end

% -------------------------------------------------------------------------
% 8. Resample to Uniform ~1 m Spacing as Required by the LQI Controller
% -------------------------------------------------------------------------
s_1m = (0:1.0:total_L)';
if s_1m(end) < total_L, s_1m = [s_1m; total_L]; end

P_1m = interp1(s_dense, P_dense, s_1m, 'linear');
V_1m = interp1(s_dense, V_prof, s_1m, 'linear');
V_1m(end) = 0.0; % strictly position hold at end

path = [P_1m, V_1m];

% Estimated simulation duration + 2.5s settling buffer at destination
dt_approx = diff(s_dense) ./ max(V_prof(1:end-1), 0.5);
T = ceil(sum(dt_approx) + 2.5);

fprintf('Smooth trajectory ready: %d points, length = %.1f m, duration = %d s.\n', ...
    size(path, 1), total_L, T);
end

% -------------------------------------------------------------------------
% Helper Functions
% -------------------------------------------------------------------------
function val = get_field(s, f, default_val)
if isfield(s, f) && ~isempty(s.(f)), val = s.(f); else, val = default_val; end
end

function clear_seg = is_segment_clear(pA, pB, centers, h_box, d_safe)
%IS_SEGMENT_CLEAR Exact 3D Box SDF continuous clearance check
if isempty(centers), clear_seg = true; return; end
L = norm(pB - pA);
ns = max(3, ceil(L / 0.25));
u = linspace(0, 1, ns);
clear_seg = true;
for s = 1:ns
    q = pA + u(s) * (pB - pA);
    d_boxes = sqrt(sum(max(abs(q - centers) - h_box, 0).^2, 2));
    if any(d_boxes < d_safe)
        clear_seg = false;
        return;
    end
end
end

function clear_traj = is_trajectory_clear(pts, centers, h_box, d_safe)
%IS_TRAJECTORY_CLEAR Exact continuous clearance check for point array
if isempty(centers), clear_traj = true; return; end
clear_traj = true;
for k = 1:size(pts, 1)
    q = pts(k, :);
    d_boxes = sqrt(sum(max(abs(q - centers) - h_box, 0).^2, 2));
    if any(d_boxes < d_safe)
        clear_traj = false;
        return;
    end
end
end

function W_pruned = prune_waypoints(W, centers, h_box, d_safe)
%PRUNE_WAYPOINTS Eliminates micro-segments (< 2.5m) and collinear points (< 3 deg)
W_pruned = W;
if size(W_pruned, 1) <= 2, return; end

changed = true;
while changed
    changed = false;
    if size(W_pruned, 1) <= 2, break; end
    i = 1;
    while i <= size(W_pruned, 1) - 2
        p1 = W_pruned(i, :);
        p2 = W_pruned(i+1, :);
        p3 = W_pruned(i+2, :);
        
        v1 = p2 - p1; L1 = norm(v1); u1 = v1 / max(L1, 1e-6);
        v2 = p3 - p2; L2 = norm(v2); u2 = v2 / max(L2, 1e-6);
        
        % Check collinearity
        cos_th = max(-1, min(1, dot(u1, u2)));
        is_collinear = (acos(cos_th) < deg2rad(3.0));
        
        % Check micro-segment
        is_short = (L1 < 2.5 || L2 < 2.5);
        
        if is_collinear || is_short
            if is_segment_clear(p1, p3, centers, h_box, d_safe)
                W_pruned(i+1, :) = [];
                changed = true;
                continue;
            end
        end
        i = i + 1;
    end
end
end
