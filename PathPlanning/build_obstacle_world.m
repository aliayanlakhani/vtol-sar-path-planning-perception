function obsmdl = build_obstacle_world(obs_info, baseMdl)
%BUILD_OBSTACLE_WORLD Inject the A* world (ground plane, obstacle cubes,
% planned-path trail, start/goal markers) into a COPY of the closed-loop
% drone model, so Mechanics Explorer shows the REAL drone flying the A* path
% past the obstacles. The original model is never modified.
%
%   obsmdl = build_obstacle_world(obs_info)
%   obsmdl = build_obstacle_world(obs_info, baseMdl)
%
% obs_info.centers : M x 3 obstacle centres [m] (world frame, Z up)
% obs_info.size    : cube edge length [m]
% obs_info.path    : N x 3+ planned path [m]   (optional, cyan trail)
% obs_info.start   : 1 x 3 start position [m]  (optional, green marker)
% obs_info.goal    : 1 x 3 goal position [m]   (optional, red marker)
%
% All lengths are in METERS -- the same unit the plant uses -- so the scene
% has exactly the scale of the real drone and its flight.

if nargin < 2 || isempty(baseMdl), baseMdl = 'Drone_closed_loop'; end
obsmdl = [baseMdl '_obs'];

ws = warning('off', 'all');                  % benign Simscape block-iterator warnings
restoreWarn = onCleanup(@() warning(ws));    %#ok<NASGU>

% ---- fresh copies of the base model AND its referenced plant -------------
% 'Plant' is a Subsystem Reference to model/Drone_plant.slx. Editing it in
% place would modify the controls team's file, so the plant is copied too and
% the copy of the closed-loop model is pointed at that private plant copy.
plantMdl    = 'Drone_plant';
plantObsMdl = [plantMdl '_obs'];
for mm = {obsmdl, plantObsMdl}
    if bdIsLoaded(mm{1}), close_system(mm{1}, 0); end
end
tmpfile      = fullfile(tempdir, [obsmdl '.slx']);
tmpPlantFile = fullfile(tempdir, [plantObsMdl '.slx']);
for ff = {tmpfile, tmpPlantFile}
    if exist(ff{1}, 'file'), delete(ff{1}); end
end
addpath(tempdir);

% plant copy (discard any unsaved in-memory edits to the original first)
if bdIsLoaded(plantMdl) && strcmp(get_param(plantMdl, 'Dirty'), 'on')
    close_system(plantMdl, 0);
end
load_system(plantMdl);
save_system(plantMdl, tmpPlantFile);         % writes the copy, original unchanged
load_system(tmpPlantFile);

% closed-loop copy, re-pointed at the plant copy
baseWasLoaded = bdIsLoaded(baseMdl);
load_system(baseMdl);
save_system(baseMdl, tmpfile);
if ~baseWasLoaded, close_system(baseMdl, 0); end
if ~bdIsLoaded(obsmdl), load_system(tmpfile); end
set_param([obsmdl '/Plant'], 'ReferencedSubsystem', plantObsMdl);

plantPath  = [obsmdl '/Plant'];

% ---- declutter the view (visual only, dynamics unchanged) ----------------
% Hide the large coloured reference grids of 'ground' and the debug markers
% (battery / cargo / motor / camera / inertia-frame markers) on the drone.
vis = find_system(plantPath, 'LookUnderMasks', 'all', 'FollowLinks', 'on', ...
    'BlockType', 'SimscapeMultibodyBlock');
for k = 1:numel(vis)
    b = vis{k};
    try, gt = get_param(b, 'GraphicType'); catch, continue; end
    isGroundGrid = startsWith(b, [plantPath '/ground/']);
    if isGroundGrid || ~strcmp(gt, 'FromGeometry')
        try, set_param(b, 'GraphicType', 'None'); end %#ok<TRYNC>
    end
end
groundPath = [plantPath '/ground'];
obsPath    = [plantPath '/astar_obstacles'];

if ~isempty(find_system(plantPath, 'SearchDepth', 1, 'LookUnderMasks', 'all', ...
        'Name', 'astar_obstacles'))
    delete_block(obsPath);
end

% ---- scenery subsystem with one frame port -------------------------------
add_block('built-in/Subsystem', obsPath, 'Position', [-600 400 -520 460]);
def = find_system(obsPath, 'SearchDepth', 1, 'LookUnderMasks', 'all', 'Type', 'block');
for k = 1:numel(def)
    if ~strcmp(def{k}, obsPath), delete_block(def{k}); end
end
inPort = [obsPath '/B'];
add_block('nesl_utility/Connection Port', inPort, 'Side', 'Left', 'Position', [20 50 40 70]);
inPH   = get_param(inPort, 'PortHandles');
inConn = [inPH.LConn, inPH.RConn];
row = 0;

    function add_brick(tag, dims, pos, rgb, opacity)
        % World-fixed brick [m]: world frame -> Rigid Transform -> Brick Solid
        row = row + 1;
        bs = sprintf('%s/%s', obsPath, tag);
        rt = sprintf('%s/RT_%s', obsPath, tag);
        add_block('sm_lib/Body Elements/Brick Solid', bs, ...
            'BrickDimensions', sprintf('[%.6g %.6g %.6g]', dims), ...
            'BrickDimensionsUnits', 'm', ...
            'GraphicDiffuseColor', sprintf('[%.3g %.3g %.3g]', rgb), ...
            'GraphicOpacity', sprintf('%.3g', opacity), ...
            'Position', [300, 50 + 70*row, 360, 110 + 70*row]);
        add_block('sm_lib/Frames and Transforms/Rigid Transform', rt, ...
            'TranslationMethod', 'Cartesian', ...
            'TranslationCartesianOffset', sprintf('[%.6g %.6g %.6g]', pos), ...
            'TranslationCartesianOffsetUnits', 'm', ...
            'Position', [150, 50 + 70*row, 210, 110 + 70*row]);
        rtPH = get_param(rt, 'PortHandles');
        bsPH = get_param(bs, 'PortHandles');
        add_line(obsPath, inConn(1), rtPH.LConn(1), 'autorouting', 'on');
        add_line(obsPath, rtPH.RConn(1), bsPH.RConn(1), 'autorouting', 'on');
    end

C = obs_info.centers;
s = obs_info.size;

% ---- 1) ground plane covering obstacles + path ---------------------------
pts = C;
if isfield(obs_info, 'path') && ~isempty(obs_info.path), pts = [pts; obs_info.path(:, 1:3)]; end
pts = [pts; 0 0 0];                                   % include the drone's take-off point
lo = min(pts(:, 1:2), [], 1) - 3;
hi = max(pts(:, 1:2), [], 1) + 3;
add_brick('GroundPlane', [hi(1)-lo(1), hi(2)-lo(2), 0.05], ...
    [(lo(1)+hi(1))/2, (lo(2)+hi(2))/2, -0.03], [0.45 0.47 0.5], 1.0);

% ---- 2) obstacle cubes ---------------------------------------------------
for i = 1:size(C, 1)
    add_brick(sprintf('Obstacle%d', i), [s s s], C(i, :), [0.85 0.45 0.15], 0.85);
end

% ---- 3) planned A* path: continuous blue tube ----------------------------
% Drawn as a wider, semi-transparent tube so the (thinner) flown path can be
% seen running inside it wherever the controller tracks the plan closely.
if isfield(obs_info, 'path') && ~isempty(obs_info.path)
    add_path_line(obsPath, obs_info.path, 'Planned', [0.15 0.45 1.0], 0.12, 0.5, 0.45);
end

% ---- 3b) flown (controlled) path: continuous yellow line -----------------
if isfield(obs_info, 'flown') && ~isempty(obs_info.flown)
    add_path_line(obsPath, obs_info.flown, 'Flown', [1.0 0.85 0.0], 0.05, 0.4, 1.0);
end

% ---- 4) start (green) and goal (red) markers -----------------------------
if isfield(obs_info, 'start') && ~isempty(obs_info.start)
    add_brick('StartMarker', [0.6 0.6 0.6], obs_info.start(:)', [0.1 0.85 0.2], 0.9);
end
if isfield(obs_info, 'goal') && ~isempty(obs_info.goal)
    add_brick('GoalMarker', [0.6 0.6 0.6], obs_info.goal(:)', [0.9 0.15 0.15], 0.9);
end

% ---- wire into the same world frame that 'ground' uses ------------------
gph = get_param(groundPath, 'PortHandles');
lh  = get_param(gph.RConn(1), 'Line');
srcPort = get_param(lh, 'SrcPortHandle');
oph = get_param(obsPath, 'PortHandles');
oConn = [oph.LConn, oph.RConn];
add_line(plantPath, srcPort, oConn(1), 'autorouting', 'on');

fprintf('Scene injected into %s: ground + %d obstacles (%.1f m) + path lines + start/goal.\n', ...
    obsmdl, size(C, 1), s);
end