function [obsmdl, scenePath] = oc_build_scene(C, W, plannedP)
%OC_BUILD_SCENE Copy the controls team's closed-loop model and its plant
% (never modified on disk) and add the Option C world for Mechanics Explorer:
%   * buildings (boxes) and mountains (cylinders)           -- world fixed
%   * balloons and birds that MOVE along their ground-truth
%     trajectories (Cartesian joints driven by From Workspace signals,
%     same clock as the flight)
%   * goal marker and the trajectory committed by the live planner (blue)
% The coloured reference grids and the debug markers of the drone are hidden
% (visual only, no effect on the dynamics).
baseMdl = 'Drone_closed_loop'; plantMdl = 'Drone_plant';
obsmdl = 'Drone_closed_loop_oc'; plantObs = 'Drone_plant_oc';
ws = warning('off', 'all'); restoreW = onCleanup(@() warning(ws)); %#ok<NASGU>
license('checkout', 'SimMechanics');
for mm = {obsmdl, plantObs}, if bdIsLoaded(mm{1}), close_system(mm{1}, 0); end, end
f1 = fullfile(tempdir, [obsmdl '.slx']); f2 = fullfile(tempdir, [plantObs '.slx']);
for ff = {f1, f2}, if exist(ff{1}, 'file'), delete(ff{1}); end, end
addpath(tempdir);
if bdIsLoaded(plantMdl) && strcmp(get_param(plantMdl, 'Dirty'), 'on'), close_system(plantMdl, 0); end
load_system(plantMdl); save_system(plantMdl, f2); load_system(f2);
wasLoaded = bdIsLoaded(baseMdl); load_system(baseMdl); save_system(baseMdl, f1);
if ~wasLoaded, close_system(baseMdl, 0); end
load_system(f1);
set_param([obsmdl '/Plant'], 'ReferencedSubsystem', plantObs);
plantPath = [obsmdl '/Plant'];

% ---- declutter -----------------------------------------------------------
vis = find_system(plantPath, 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'BlockType', 'SimscapeMultibodyBlock');
for k = 1:numel(vis)
    try, gt = get_param(vis{k}, 'GraphicType'); catch, continue; end
    if startsWith(vis{k}, [plantPath '/ground/']) || ~strcmp(gt, 'FromGeometry')
        try, set_param(vis{k}, 'GraphicType', 'None'); end %#ok<TRYNC>
    end
end

% ---- scene subsystem wired to the world frame ---------------------------
scenePath = [plantPath '/oc_world'];
add_block('built-in/Subsystem', scenePath, 'Position', [-600 520 -520 580]);
def = find_system(scenePath, 'SearchDepth', 1, 'LookUnderMasks', 'all', 'Type', 'block');
for k = 1:numel(def), if ~strcmp(def{k}, scenePath), delete_block(def{k}); end, end
add_block('nesl_utility/Connection Port', [scenePath '/B'], 'Side', 'Left', 'Position', [20 50 40 70]);
inPH = get_param([scenePath '/B'], 'PortHandles'); inConn = [inPH.LConn, inPH.RConn];
gph = get_param([plantPath '/ground'], 'PortHandles');
src = get_param(get_param(gph.RConn(1), 'Line'), 'SrcPortHandle');
oph = get_param(scenePath, 'PortHandles');
oc = [oph.LConn, oph.RConn];
add_line(plantPath, src, oc(1), 'autorouting', 'on');
row = 0;

    function fixed(tag, blk, prm, pos)
        row = row + 1;
        rt = sprintf('%s/RT_%s', scenePath, tag); bs = sprintf('%s/%s', scenePath, tag);
        add_block('sm_lib/Frames and Transforms/Rigid Transform', rt, 'TranslationMethod', 'Cartesian', ...
            'TranslationCartesianOffset', mat2str(pos, 6), 'TranslationCartesianOffsetUnits', 'm', ...
            'Position', [150 40+60*row 200 80+60*row]);
        add_block(blk, bs, prm{:}, 'Position', [300 40+60*row 350 80+60*row]);
        a = get_param(rt, 'PortHandles'); b = get_param(bs, 'PortHandles');
        add_line(scenePath, inConn(1), a.LConn(1)); add_line(scenePath, a.RConn(1), b.RConn(1));
    end

% ground plane
lo = [C.world.xlim(1) C.world.ylim(1)]; hi = [C.world.xlim(2) C.world.ylim(2)];
fixed('GroundPlane', 'sm_lib/Body Elements/Brick Solid', {'BrickDimensions', mat2str([hi-lo 0.1]), ...
    'BrickDimensionsUnits', 'm', 'GraphicDiffuseColor', '[0.42 0.5 0.38]'}, [(lo+hi)/2 -0.06]);
% buildings and mountains
for k = 1:numel(W.static)
    s = W.static(k);
    if strcmp(s.type, 'box')
        fixed(s.name, 'sm_lib/Body Elements/Brick Solid', {'BrickDimensions', mat2str([s.size s.h], 5), ...
            'BrickDimensionsUnits', 'm', 'GraphicDiffuseColor', '[0.62 0.65 0.72]'}, [s.c s.h/2]);
    else
        fixed(s.name, 'sm_lib/Body Elements/Cylindrical Solid', {'CylinderRadius', num2str(s.r, 5), ...
            'CylinderRadiusUnits', 'm', 'CylinderLength', num2str(s.h, 5), 'CylinderLengthUnits', 'm', ...
            'GraphicDiffuseColor', '[0.48 0.4 0.3]'}, [s.c s.h/2]);
    end
end
fixed('Goal', 'sm_lib/Body Elements/Brick Solid', {'BrickDimensions', '[1 1 1]', 'BrickDimensionsUnits', 'm', ...
    'GraphicDiffuseColor', '[0.9 0.15 0.15]'}, W.goal);

% moving obstacles: From Workspace [t x y z] -> 3 PS converters -> Cartesian joint
for i = 1:numel(W.dyn)
    d = W.dyn(i); tag = d.name; var = sprintf('oc_dyn_%d', i);
    assignin('base', var, [d.t d.P]);
    y0 = 40 + 140*i;
    fw = sprintf('%s/%s_traj', scenePath, tag); dm = sprintf('%s/%s_xyz', scenePath, tag);
    add_block('simulink/Sources/From Workspace', fw, 'VariableName', var, 'Interpolate', 'on', ...
        'OutputAfterFinalValue', 'Holding final value', 'Position', [500 y0 560 y0+30]);
    add_block('simulink/Signal Routing/Demux', dm, 'Outputs', '3', 'Position', [600 y0 605 y0+60]);
    add_line(scenePath, [tag '_traj/1'], [tag '_xyz/1']);
    cj = sprintf('%s/%s_joint', scenePath, tag);
    add_block('sm_lib/Joints/Cartesian Joint', cj, 'PxMotionActuationMode', 'InputMotion', ...
        'PyMotionActuationMode', 'InputMotion', 'PzMotionActuationMode', 'InputMotion', ...
        'PxTorqueActuationMode', 'ComputedTorque', 'PyTorqueActuationMode', 'ComputedTorque', ...
        'PzTorqueActuationMode', 'ComputedTorque', 'Position', [760 y0 820 y0+80]);
    cjPH = get_param(cj, 'PortHandles');
    add_line(scenePath, inConn(1), cjPH.LConn(1));
    for a = 1:3
        ps = sprintf('%s/%s_ps%d', scenePath, tag, a);
        add_block('nesl_utility/Simulink-PS Converter', ps, 'Unit', 'm', 'FilteringAndDerivatives', 'filter', ...
            'SimscapeFilterOrder', '2', 'InputFilterTimeConstant', '0.02', 'Position', [660 y0+20*a 690 y0+20*a+15]);
        add_line(scenePath, sprintf('%s_xyz/%d', tag, a), sprintf('%s_ps%d/1', tag, a));
        pph = get_param(ps, 'PortHandles');
        add_line(scenePath, pph.RConn(1), cjPH.LConn(1 + a));
    end
    bd = sprintf('%s/%s_body', scenePath, tag);
    if strcmp(d.type, 'balloon')
        add_block('sm_lib/Body Elements/Spherical Solid', bd, 'SphereRadius', num2str(d.r), 'SphereRadiusUnits', 'm', ...
            'GraphicDiffuseColor', '[0.95 0.3 0.15]', 'Position', [880 y0 930 y0+40]);
    else
        add_block('sm_lib/Body Elements/Ellipsoidal Solid', bd, 'EllipsoidRadii', mat2str([d.r 2.2*d.r 0.4*d.r]), ...
            'EllipsoidRadiiUnits', 'm', 'GraphicDiffuseColor', '[0.15 0.12 0.12]', 'Position', [880 y0 930 y0+40]);
    end
    bph = get_param(bd, 'PortHandles');
    add_line(scenePath, cjPH.RConn(1), bph.RConn(1));

end

% trajectory committed by the live planner (blue tube)
if nargin >= 3 && ~isempty(plannedP)
    oc_add_path_line(scenePath, plannedP, 'Planned', [0.15 0.45 1.0], 0.12, 1.0, 0.45);
end
end