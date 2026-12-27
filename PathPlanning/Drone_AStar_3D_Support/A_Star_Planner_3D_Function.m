function [cmd_xyzyaw, path_matrix, path_count, active_path_length] = A_Star_Planner(start_xyz, goal_xyz, obstacle_grid, t)
%#codegen
% ------------------------------------------------------------------------
% 3D A* path planner (world/grid mapping 1:1, grid is (NY x NX x NZ)).
%
% OUTPUTS
%   cmd_xyzyaw  = [X; Y; Z; Yaw] live drone command (m, m, m, rad)
%   path_matrix = 3 x 100 fixed-size waypoint matrix [X;Y;Z] per column,
%                 columns 1:path_count valid, tail padded w/ final waypoint
%   path_count  = number of valid waypoints
%   active_path_length = same as path_count (trail-bead scaling signal)
%
% The path is computed once on the first call (t = 0) and cached in
% persistent state; afterwards only the spline interpolation is evaluated.
% ------------------------------------------------------------------------

persistent path_x path_y path_z path_length path_calculated last_yaw proximity_cost last_t;

NY = 10; NX = 10; NZ = 10;   % fixed grid dims (matches InitFcn AStar_GridSize=10)
liftoff_duration = 2.0;      % vertical takeoff time [s]
flight_duration  = 6.0;      % spline traversal time [s]
YAW_RATE_MAX     = 2.5;      % max natural yaw rate [rad/s] (~143 deg/s):
                             % fast enough to keep the nose on the flight
                             % direction (no crabbing), still smooth on corners

if isempty(path_calculated) || (t <= 0.001)
    path_x = zeros(1, 100);
    path_y = zeros(1, 100);
    path_z = zeros(1, 100);
    path_length = 1;
    path_calculated = false;
    last_yaw = 0.0;
    proximity_cost = zeros(NY, NX, NZ);
    last_t = 0.0;
end

start_idx_x = max(1, min(NX, round(start_xyz(1))));
start_idx_y = max(1, min(NY, round(start_xyz(2))));
start_idx_z = max(1, min(NZ, round(start_xyz(3))));
goal_idx_x  = max(1, min(NX, round(goal_xyz(1))));
goal_idx_y  = max(1, min(NY, round(goal_xyz(2))));
goal_idx_z  = max(1, min(NZ, round(goal_xyz(3))));

%----------------------------------------------------------------------
% PHASE A -- once: soft C-space + 3D A* search
%----------------------------------------------------------------------
if ~path_calculated

    % soft padding thickness around obstacle cells
    VIRTUAL_WALL_THICKNESS = 2;

    % --- build progressive proximity cost map (3D) ---
    for z = 1:NZ
        for y = 1:NY
            for x = 1:NX
                if obstacle_grid(y, x, z) == 1
                    for kz = -VIRTUAL_WALL_THICKNESS:VIRTUAL_WALL_THICKNESS
                        for ky = -VIRTUAL_WALL_THICKNESS:VIRTUAL_WALL_THICKNESS
                            for kx = -VIRTUAL_WALL_THICKNESS:VIRTUAL_WALL_THICKNESS
                                nz = z + kz; ny = y + ky; nx = x + kx;
                                if (nx >= 1 && nx <= NX && ny >= 1 && ny <= NY && nz >= 1 && nz <= NZ)
                                    if obstacle_grid(ny, nx, nz) == 0
                                        % never penalize the start/goal cells
                                        if ~((nx == start_idx_x && ny == start_idx_y && nz == start_idx_z) || ...
                                             (nx == goal_idx_x  && ny == goal_idx_y  && nz == goal_idx_z))
                                            cell_dist = max(abs(kx), max(abs(ky), abs(kz)));
                                            if cell_dist == 1
                                                cost_penalty = 150.0;
                                            else
                                                cost_penalty = 40.0;
                                            end
                                            if cost_penalty > proximity_cost(ny, nx, nz)
                                                proximity_cost(ny, nx, nz) = cost_penalty;
                                            end
                                        end
                                    end
                                end
                            end
                        end
                    end
                end
            end
        end
    end

    % --- A* bookkeeping (fixed size, codegen-safe) ---
    g_score     = ones(NY, NX, NZ) * 99999.0;
    f_score     = ones(NY, NX, NZ) * 99999.0;
    parent_x    = zeros(NY, NX, NZ);
    parent_y    = zeros(NY, NX, NZ);
    parent_z    = zeros(NY, NX, NZ);
    closed_set  = zeros(NY, NX, NZ);
    open_set    = zeros(NY, NX, NZ);

    g_score(start_idx_y, start_idx_x, start_idx_z) = 0.0;
    f_score(start_idx_y, start_idx_x, start_idx_z) = sqrt((start_idx_x - goal_idx_x)^2 + ...
                                                          (start_idx_y - goal_idx_y)^2 + ...
                                                          (start_idx_z - goal_idx_z)^2);
    open_set(start_idx_y, start_idx_x, start_idx_z) = 1;

    found = false;
    % 5000 > the 1000 grid cells, so the search never quits early on a
    % crowded map (the old 2000 cap could abort mid-search in dense fields).
    max_search_loops = 5000;
    loop_cnt = 0;

    % 26-directional kinematics with weighted costs (orth/planar/spatial)
    % 6 orthogonal (cost 1.0)
    dx_orth = [ 1, -1,  0,  0,  0,  0];
    dy_orth = [ 0,  0,  1, -1,  0,  0];
    dz_orth = [ 0,  0,  0,  0,  1, -1];
    c_orth  = ones(1, 6) * 1.0;
    % 12 planar diagonals (cost sqrt(2))
    dx_plan = [ 1, -1,  1, -1,  1, -1,  1, -1,  0,  0,  0,  0];
    dy_plan = [ 1,  1, -1, -1,  0,  0,  0,  0,  1, -1,  1, -1];
    dz_plan = [ 0,  0,  0,  0,  1,  1, -1, -1,  1,  1, -1, -1];
    c_plan  = ones(1, 12) * 1.4142;
    % 8 spatial diagonals (cost sqrt(3))
    dx_spat = [ 1, -1,  1, -1,  1, -1,  1, -1];
    dy_spat = [ 1,  1, -1, -1,  1,  1, -1, -1];
    dz_spat = [ 1,  1,  1,  1, -1, -1, -1, -1];
    c_spat  = ones(1, 8) * 1.7321;

    dx = [dx_orth, dx_plan, dx_spat];
    dy = [dy_orth, dy_plan, dy_spat];
    dz = [dz_orth, dz_plan, dz_spat];
    move_costs = [c_orth, c_plan, c_spat];

    while (sum(open_set(:)) > 0) && (~found) && (loop_cnt < max_search_loops)
        loop_cnt = loop_cnt + 1;

        % pick open node with smallest f
        min_f = 99999.0;
        cx = 1; cy = 1; cz = 1;
        for z = 1:NZ
            for y = 1:NY
                for x = 1:NX
                    if (open_set(y, x, z) == 1) && (f_score(y, x, z) < min_f)
                        min_f = f_score(y, x, z);
                        cx = x; cy = y; cz = z;
                    end
                end
            end
        end

        if (cx == goal_idx_x) && (cy == goal_idx_y) && (cz == goal_idx_z)
            found = true;
            break;
        end

        open_set(cy, cx, cz)   = 0;
        closed_set(cy, cx, cz) = 1;

        for i = 1:26
            nx = cx + dx(i);
            ny = cy + dy(i);
            nz = cz + dz(i);

            if (nx >= 1 && nx <= NX && ny >= 1 && ny <= NY && nz >= 1 && nz <= NZ)
                if (closed_set(ny, nx, nz) == 0) && (obstacle_grid(ny, nx, nz) == 0)

                    % --- 3D corner-cutting guard: diagonal steps require all
                    %     orthogonal face cells along the move to be free ---
                    non_zero = (dx(i) ~= 0) + (dy(i) ~= 0) + (dz(i) ~= 0);
                    blocked  = false;
                    if non_zero > 1
                        if (dx(i) ~= 0) && (obstacle_grid(cy, cx + dx(i), cz) == 1)
                            blocked = true;
                        end
                        if (dy(i) ~= 0) && (obstacle_grid(cy + dy(i), cx, cz) == 1)
                            blocked = true;
                        end
                        if (dz(i) ~= 0) && (obstacle_grid(cy, cx, cz + dz(i)) == 1)
                            blocked = true;
                        end
                    end

                    if ~blocked
                        tentative_g = g_score(cy, cx, cz) + move_costs(i) + proximity_cost(ny, nx, nz);
                        if tentative_g < g_score(ny, nx, nz)
                            parent_x(ny, nx, nz) = cx;
                            parent_y(ny, nx, nz) = cy;
                            parent_z(ny, nx, nz) = cz;
                            g_score(ny, nx, nz) = tentative_g;
                            h_dist = sqrt((nx - goal_idx_x)^2 + (ny - goal_idx_y)^2 + (nz - goal_idx_z)^2);
                            f_score(ny, nx, nz)  = tentative_g + h_dist;
                            open_set(ny, nx, nz) = 1;
                        end
                    end
                end
            end
        end
    end

    % --- path reconstruction (goal -> start, then reverse) ---
    if found
        tx = goal_idx_x; ty = goal_idx_y; tz = goal_idx_z;
        temp_x = zeros(1, 100);
        temp_y = zeros(1, 100);
        temp_z = zeros(1, 100);
        count  = 1;
        while ((tx ~= start_idx_x) || (ty ~= start_idx_y) || (tz ~= start_idx_z)) && (count < 100)
            temp_x(count) = tx;
            temp_y(count) = ty;
            temp_z(count) = tz;
            count = count + 1;
            px_node = parent_x(ty, tx, tz);
            py_node = parent_y(ty, tx, tz);
            pz_node = parent_z(ty, tx, tz);
            tx = px_node; ty = py_node; tz = pz_node;
            if (tx == 0) || (ty == 0) || (tz == 0)
                break;
            end
        end
        temp_x(count) = start_idx_x;
        temp_y(count) = start_idx_y;
        temp_z(count) = start_idx_z;

        % reverse into the raw (grid-resolution) path first
        raw_len = count;
        raw_x = zeros(1, 100);
        raw_y = zeros(1, 100);
        raw_z = zeros(1, 100);
        idx = 1;
        for j = raw_len:-1:1
            raw_x(idx) = temp_x(j);
            raw_y(idx) = temp_y(j);
            raw_z(idx) = temp_z(j);
            idx = idx + 1;
        end

        % --- line-of-sight shortening ("string pulling") ---------------
        % Collapse the 26-connected zig-zag: from each kept waypoint, jump
        % to the farthest later waypoint still reachable by a straight line
        % that stays out of occupied cells (sampled along the segment).
        % This removes the sharp 45/90-deg corners that forced the drone to
        % snap its heading, while never crossing an obstacle cell.
        sp_x = zeros(1, 100);
        sp_y = zeros(1, 100);
        sp_z = zeros(1, 100);
        sp_len = 1;
        sp_x(1) = raw_x(1); sp_y(1) = raw_y(1); sp_z(1) = raw_z(1);
        anchor = 1;
        while anchor < raw_len
            next_pt = anchor + 1;          % guaranteed-valid fallback (neighbour step)
            for probe = raw_len:-1:(anchor + 2)
                % sample the straight segment anchor -> probe
                ax = raw_x(anchor); ay = raw_y(anchor); az = raw_z(anchor);
                bx = raw_x(probe);  by = raw_y(probe);  bz = raw_z(probe);
                seg_len = sqrt((bx-ax)^2 + (by-ay)^2 + (bz-az)^2);
                n_samp = max(2, ceil(seg_len * 4) + 1);   % ~4 samples/cell
                clear_seg = true;
                for s = 1:n_samp
                    u = (s - 1) / (n_samp - 1);
                    qx = round(ax + u * (bx - ax));
                    qy = round(ay + u * (by - ay));
                    qz = round(az + u * (bz - az));
                    qx = max(1, min(NX, qx));
                    qy = max(1, min(NY, qy));
                    qz = max(1, min(NZ, qz));
                    if obstacle_grid(qy, qx, qz) == 1
                        clear_seg = false;
                        break;
                    end
                end
                if clear_seg
                    next_pt = probe;
                    break;
                end
            end
            sp_len = sp_len + 1;
            sp_x(sp_len) = raw_x(next_pt);
            sp_y(sp_len) = raw_y(next_pt);
            sp_z(sp_len) = raw_z(next_pt);
            anchor = next_pt;
        end

        path_length = sp_len;
        for j = 1:sp_len
            path_x(j) = sp_x(j);
            path_y(j) = sp_y(j);
            path_z(j) = sp_z(j);
        end
    else
        % no route found: hold at start
        path_x(1) = start_idx_x;
        path_y(1) = start_idx_y;
        path_z(1) = start_idx_z;
        path_length = 1;
    end
    path_calculated = true;
end

%----------------------------------------------------------------------
% PHASE B -- publish a DENSE waypoint matrix for the red trail beads.
% The smoothed path has only a few corner points, which would make the
% 10 trail beads (fixed at columns 1,5,10,...,50) pile up on the goal.
% So here the smoothed path is resampled by arc length into DENSE_N evenly
% spaced points spread across the matrix columns, giving a continuous red
% breadcrumb trail along the whole route again. The drone itself still
% flies the smooth path (Phase C uses path_x/path_y/path_z directly).
%----------------------------------------------------------------------
path_matrix = zeros(3, 100);
DENSE_N = 100;   % fill all 100 columns so beads at col 1..50 spread evenly

if path_length >= 2
    % cumulative arc length along the corner points
    seg_cum = zeros(1, 100);
    for j = 2:path_length
        dseg = sqrt((path_x(j)-path_x(j-1))^2 + ...
                    (path_y(j)-path_y(j-1))^2 + ...
                    (path_z(j)-path_z(j-1))^2);
        seg_cum(j) = seg_cum(j-1) + dseg;
    end
    total_L = seg_cum(path_length);
    if total_L < 1e-6, total_L = 1e-6; end

    for d = 1:DENSE_N
        % target arc length for this dense sample (0 .. total_L)
        sd = (d - 1) / (DENSE_N - 1) * total_L;
        % find the corner segment that contains sd
        seg_i = 1;
        for j = 2:path_length
            if seg_cum(j) >= sd
                seg_i = j;
                break;
            end
            seg_i = j;
        end
        a = max(2, seg_i);
        seg_len = seg_cum(a) - seg_cum(a-1);
        if seg_len < 1e-9
            w2 = 0.0;
        else
            w2 = (sd - seg_cum(a-1)) / seg_len;
        end
        w2 = min(1.0, max(0.0, w2));
        path_matrix(1, d) = path_x(a-1) * (1 - w2) + path_x(a) * w2;
        path_matrix(2, d) = path_y(a-1) * (1 - w2) + path_y(a) * w2;
        path_matrix(3, d) = path_z(a-1) * (1 - w2) + path_z(a) * w2;
    end
else
    % degenerate single-point path: park every column on that point
    for d = 1:DENSE_N
        path_matrix(1, d) = path_x(1);
        path_matrix(2, d) = path_y(1);
        path_matrix(3, d) = path_z(1);
    end
end

path_count = double(DENSE_N);
active_path_length = double(DENSE_N);

%----------------------------------------------------------------------
% PHASE C -- live flight command: vertical takeoff, then 3D spline + yaw
%----------------------------------------------------------------------
if t < liftoff_duration
    % During takeoff, pre-rotate the nose toward the first flight segment so
    % the drone lifts off already facing its travel direction (prevents a
    % big yaw lag/jerk the instant forward flight starts).
    if path_length >= 2
        seg_dx = path_x(2) - path_x(1);
        seg_dy = path_y(2) - path_y(1);
        if (seg_dx*seg_dx + seg_dy*seg_dy) > 1e-9
            first_yaw = atan2(seg_dy, seg_dx);
            yaw_err0 = first_yaw - last_yaw;
            while yaw_err0 > pi,  yaw_err0 = yaw_err0 - 2*pi; end
            while yaw_err0 < -pi, yaw_err0 = yaw_err0 + 2*pi; end
            dt0 = t - last_t;
            if dt0 <= 0 || dt0 > 1.0, dt0 = 0.02; end
            step0 = YAW_RATE_MAX * dt0;
            if yaw_err0 >  step0, yaw_err0 =  step0; end
            if yaw_err0 < -step0, yaw_err0 = -step0; end
            last_yaw = last_yaw + yaw_err0;
        end
    end
    z_blend = (t / liftoff_duration);
    z_current = start_xyz(3) + (path_z(1) - start_xyz(3)) * z_blend;
    last_t = t;                 % keep dt continuous into the flight phase
    cmd_xyzyaw = [double(start_xyz(1)); double(start_xyz(2)); double(z_current); double(last_yaw)];
    return;
end

t_flight = t - liftoff_duration;
progress = min(1.0, max(0.0, t_flight / flight_duration));

virtual_index = 1 + progress * (path_length - 1);
idx_floor = max(1, floor(virtual_index));
idx_ceil  = min(path_length, ceil(virtual_index));
w = virtual_index - idx_floor;

interp_x = path_x(idx_floor) * (1 - w) + path_x(idx_ceil) * w;
interp_y = path_y(idx_floor) * (1 - w) + path_y(idx_ceil) * w;
interp_z = path_z(idx_floor) * (1 - w) + path_z(idx_ceil) * w;

% Heading: the nose must point where the drone is ACTUALLY travelling, so
% target yaw = the local direction of motion (path tangent at the current
% point), with only a short lead (0.15 segment) for anticipation. A far
% look-ahead made the nose chase a distant waypoint and crab 50-70 deg off
% the flight direction; using the tangent keeps the nose aligned with the
% velocity so the drone flies "forward" naturally.
lead = 0.15;                                   % small anticipation lead
p0_i = min(double(path_length), virtual_index);
p1_i = min(double(path_length), virtual_index + lead);
if p1_i <= p0_i
    p0_i = max(1.0, virtual_index - lead);     % near the goal: use trailing tangent
    p1_i = min(double(path_length), virtual_index);
end
f0 = max(1, floor(p0_i)); c0 = min(path_length, ceil(p0_i)); w0 = p0_i - f0;
f1 = max(1, floor(p1_i)); c1 = min(path_length, ceil(p1_i)); w1 = p1_i - f1;
ax0 = path_x(f0) * (1 - w0) + path_x(c0) * w0;
ay0 = path_y(f0) * (1 - w0) + path_y(c0) * w0;
ax1 = path_x(f1) * (1 - w1) + path_x(c1) * w1;
ay1 = path_y(f1) * (1 - w1) + path_y(c1) * w1;

delta_x = ax1 - ax0;
delta_y = ay1 - ay0;

% desired heading (hold the previous one if the tangent is degenerate)
target_yaw = last_yaw;
if (delta_x * delta_x + delta_y * delta_y) > 1e-9
    target_yaw = atan2(delta_y, delta_x);
end

% wrap the shortest angular error into (-pi, pi]
yaw_err = target_yaw - last_yaw;
while yaw_err > pi,  yaw_err = yaw_err - 2*pi; end
while yaw_err < -pi, yaw_err = yaw_err + 2*pi; end

% rate-limit the yaw step using the elapsed sample time. The limit is high
% enough that the nose keeps up with normal turns (no crabbing) but still
% caps the angular speed so sharp corners are rounded instead of snapped.
dt = t - last_t;
if dt <= 0 || dt > 1.0
    dt = 0.02;            % safe fallback for the first/irregular steps
end
max_step = YAW_RATE_MAX * dt;
if yaw_err >  max_step, yaw_err =  max_step; end
if yaw_err < -max_step, yaw_err = -max_step; end

last_yaw = last_yaw + yaw_err;
last_t   = t;

cmd_xyzyaw = [double(interp_x); double(interp_y); double(interp_z); double(last_yaw)];

end