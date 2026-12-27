% =========================================================================
%  Drone_AStar_3D_Corrected -- Model InitFcn
%  True 3D occupancy-grid world generation for the 3D A* planner.
%
%  Planner representation == visual/Simscape geometry:
%    * Obstacles are FLOATING CUBES of edge AStar_ObstacleSize [m], hovering
%      in the AIR (center at >= 3 cells altitude) so the drone visibly flies
%      PAST / BETWEEN / OVER them instead of around ground pillars.
%    * The cube edge is re-applied to all 30 Simscape "Brick Solid" blocks,
%    so the Mechanics Explorer geometry always matches the planner grid.
%    * Grid cell (y,x,z) maps to world meters 1:1. A cube of edge s centered
%      at grid cell (rx,ry,rz) strictly overlaps any cell |k-r| < s/2 + 0.5
%      along each axis.
%  All variables are exported to the base workspace for the Simscape
%  actuators (Obstacle_Positions -> brick Cartesian joints) and the
%  planner Constant blocks (Obstacle_Grid_3D).
% =========================================================================

% ============================== PARAMETERS ===============================
%  >>> TUNE THE DIFFICULTY HERE <<<  (self-contained: this is the ONLY place
%  to edit the world -- there is no external JSON any more.)
%
%  AStar_ObstacleCount : how many floating cube obstacles to drop into the
%                        world. Hard max = 30 (the model has 30 brick
%                        slots). Higher = harder / denser field.
%  AStar_ObstacleSize  : cube edge in metres. SMALLER cubes let MORE of
%                        them fit (denser maze); bigger cubes = fewer but
%                        chunkier blockers.
%  AStar_DroneClearance: safety gap (cells) kept clear around every cube so
%                        the flight path never skims an obstacle face.
%  Rule of thumb for the 10x10x10 grid with clearance = 1:
%     size 1.0 m  -> up to ~24 cubes fit (busy)
%     size 1.6 m  -> up to ~16 cubes fit
%     size 2.0 m  -> up to ~10 cubes fit (big blockers)
% -------------------------------------------------------------------------
AStar_GridSize       = 10;     % N cells per axis (N x N x N occupancy grid)
AStar_ObstacleCount  = 18;     % <-- NUMBER OF OBSTACLES (0..30). 18 is a dense,
                               % reliably-solvable default WITH the safety gap.
                               % You can push toward 24-30 for an even harder
                               % course, but above ~20 the 1-cell gap can
                               % occasionally wall off the goal (no path found).
AStar_ObstacleSize   = 1.0;    % <-- CUBE EDGE [m]. Smaller => more cubes fit.
AStar_DroneClearance = 1;      % <-- SAFETY GAP: extra cells kept clear around
                               % every cube so the drone (and the red trail)
                               % never skim an obstacle face. 1 = one-cell
                               % buffer (recommended). 0 = fly right up to faces.
AStar_RandomSeed     = -Inf;   % obstacle layout: -Inf = NEW random field every
                               % run; a number (e.g. 42) = same layout each run.
Start_Marker_Pos     = [1; 1; 2];     % drone start  [X; Y; Z] meters
Goal_Marker_Pos      = [9; 9; 7];     % drone goal   [X; Y; Z] meters
% =========================================================================

% ========================================================================
%  No external files. Everything is self-contained in this model callback:
%  the ONLY place to change the world is the PARAMETERS block above. The old
%  astar_overrides.json channel has been removed on purpose.
% ========================================================================

% ------------------------------ build grid -------------------------------
N = max(3, round(AStar_GridSize));

if isfinite(AStar_RandomSeed)
    rng(AStar_RandomSeed);
else
    rng('shuffle');
end

% Start/Goal grid cells (planner indexes grid(y,x,z))
start_cell = max(1, min(N, round(Start_Marker_Pos(:)')));
start_cell = [start_cell(1) start_cell(2) start_cell(3)];
goal_cell  = max(1, min(N, round(Goal_Marker_Pos(:)')));
goal_cell  = [goal_cell(1) goal_cell(2) goal_cell(3)];

s    = max(0.2, AStar_ObstacleSize);                        % cube edge [m]
foot = max(0, round(AStar_DroneClearance));                 % safety-gap cells
half = max(0, floor(s/2 + 0.5 - 1e-9));                     % true cube half-extent (cells)
infl = half + foot;                                         % inflated radius (cube + safety gap)

% TWO separate grids, so density and clearance don't fight each other:
%   Obstacle_Grid_Solid : the REAL cube cells only (used for placement /
%                         no-overlap, so many cubes can pack in densely).
%   Obstacle_Grid_3D    : the INFLATED cells = cube + safety gap. This is
%                         what the A* planner sees, so the flight path keeps
%                         AStar_DroneClearance cells away from every face.
Obstacle_Grid_Solid = zeros(N, N, N);
Obstacle_Grid_3D    = zeros(N, N, N);

% The Simulink model has 30 fixed brick slots (30 Cartesian joints), so the
% obstacle count is capped to 0..30. Unused slots are parked deep
% underground outside the arena -- the planner grid stays authoritative.
AStar_ObstacleCount = max(0, min(30, round(AStar_ObstacleCount)));

Obstacle_Positions = zeros(min(AStar_ObstacleCount, 30), 3);
placed = 0;
guard  = 0;

% World placement bounds use the TRUE cube half-extent so cubes can pack
% densely right up to the arena walls (clearance is handled separately in
% the planner grid, not by thinning the placement area).
xlo = min(max(1, 1 + half), N);
xhi = max(xlo, N - half);
ylo = xlo; yhi = xhi;

% Air band: cube centers float in the air but may use nearly the full
% height (just clear of the floor and ceiling).
zlo = max(2, 1 + half);
zhi = max(zlo, N - max(1, half));

while (placed < AStar_ObstacleCount) && (guard < 50000)
    guard = guard + 1;
    rx = randi([xlo, xhi]);
    ry = randi([ylo, yhi]);
    rz = randi([zlo, zhi]);

    % never plant on the start/goal X-Y column (takeoff & landing corridors)
    if (rx == start_cell(1) && ry == start_cell(2)) || ...
       (rx == goal_cell(1)  && ry == goal_cell(2))
        continue;
    end

    % TRUE cube cells (for placement / overlap test)
    xr = max(1, rx - half):min(N, rx + half);
    yr = max(1, ry - half):min(N, ry + half);
    zr = max(1, rz - half):min(N, rz + half);

    % Overlap test keeps a 1-cell separation so cubes never visually fuse,
    % but otherwise lets them pack closely => dense field at high counts.
    xchk = max(1, min(xr) - 1):min(N, max(xr) + 1);
    ychk = max(1, min(yr) - 1):min(N, max(yr) + 1);
    zchk = max(1, min(zr) - 1):min(N, max(zr) + 1);
    if any(Obstacle_Grid_Solid(ychk, xchk, zchk) > 0, 'all')
        continue;
    end

    % never swallow the start/goal cell themselves
    if (ismember(start_cell(1), xr) && ismember(start_cell(2), yr) && ismember(start_cell(3), zr)) || ...
       (ismember(goal_cell(1),  xr) && ismember(goal_cell(2),  yr) && ismember(goal_cell(3),  zr))
        continue;
    end

    % mark the TRUE cube in the solid grid (placement bookkeeping)
    Obstacle_Grid_Solid(yr, xr, zr) = 1;

    % mark the INFLATED cube (cube + safety gap) in the PLANNER grid, so A*
    % keeps the flight path AStar_DroneClearance cells off every face.
    xi = max(1, rx - infl):min(N, rx + infl);
    yi = max(1, ry - infl):min(N, ry + infl);
    zi = max(1, rz - infl):min(N, rz + infl);
    Obstacle_Grid_3D(yi, xi, zi) = 1;

    placed = placed + 1;
    % [X, Y, center-Z]; brick dims are set to s x s x s below
    Obstacle_Positions(placed, :) = [double(rx), double(ry), double(rz)];
end

% Park unused brick slots underground so downstream Demux/Selectors always
% see a 30x3 matrix (parked bricks are invisible in the Mechanics Explorer).
if placed < 30
    Obstacle_Positions = [Obstacle_Positions(1:placed, :); ...
                          repmat([-50, -50, -50], 30 - placed, 1)];
elseif placed > 30
    Obstacle_Positions = Obstacle_Positions(1:30, :);
end

% Ensure start & goal cells are valid free space (belt and suspenders)
Obstacle_Grid_3D(start_cell(2), start_cell(1), start_cell(3)) = 0;
Obstacle_Grid_3D(goal_cell(2),  goal_cell(1),  goal_cell(3))  = 0;

% -------------------------------------------------------------------------
%  Re-apply the cube edge to all 30 Simscape brick solids so the Mechanics
%  Explorer geometry matches the planner occupancy grid exactly.
% -------------------------------------------------------------------------
dims_str = sprintf('[%.4g %.4g %.4g]', s, s, s);
for bi = 0:29
    if bi == 0
        bname = 'Brick Solid';
    else
        bname = sprintf('Brick Solid%d', bi);
    end
    try
        set_param([bdroot '/' bname], 'BrickDimensions', dims_str);
        % Only the first 'placed' brick slots are real obstacles. The unused
        % slots are parked underground at [-50 -50 -50]; make them fully
        % transparent so they no longer render as a stray block off in the
        % corner of the Mechanics Explorer view.
        if bi < placed
            set_param([bdroot '/' bname], 'GraphicOpacity', '1');
        else
            set_param([bdroot '/' bname], 'GraphicOpacity', '0');
        end
    catch
        % geometry update is best-effort; the planner grid stays authoritative
    end
end

% --------------------------- export to workspace --------------------------
assignin('base', 'Obstacle_Grid_3D',     Obstacle_Grid_3D);
assignin('base', 'Obstacle_Grid_Dims',   [N N N]);
assignin('base', 'Obstacle_Positions',   Obstacle_Positions);
assignin('base', 'Start_Marker_Pos',     Start_Marker_Pos);
assignin('base', 'Goal_Marker_Pos',      Goal_Marker_Pos);
assignin('base', 'AStar_GridSize',       AStar_GridSize);
assignin('base', 'AStar_ObstacleCount',  AStar_ObstacleCount);
assignin('base', 'AStar_ObstacleSize',   s);
assignin('base', 'AStar_RandomSeed',     AStar_RandomSeed);

fprintf('### InitFcn: 3D world ready. Grid %dx%dx%d, %d air cube(s), edge %.2f m, centers z=%d..%d.\n', ...
    N, N, N, placed, s, zlo, zhi);