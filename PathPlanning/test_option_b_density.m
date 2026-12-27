% Stress test of Option B: real drone + LQI through denser obstacle fields
% (no viewer). Prints clearance to the cubes and tracking error per case.
root = fileparts(fileparts(mfilename('fullpath')));
addpath(genpath(fullfile(root, 'code'))); addpath(fullfile(root, 'model'));
addpath(fullfile(root, 'libraries')); addpath(fullfile(root, 'geometry'));
addpath(fullfile(root, 'PathPlanning'));
license('checkout', 'SimMechanics'); set_param(0, 'ErrorIfLoadNewModel', 'off');
load_system('Drone_closed_loop');
cases = [22 2 0 101; 100 2 1 103; 200 3 1 104];   % [N size fullHeight seed]
for c = 1:size(cases, 1)
    N = cases(c, 1); sz = cases(c, 2); fh = logical(cases(c, 3));
    cfg = struct('seed', cases(c, 4), 'num_obstacles', N, 'obstacle_size', sz, 'full_height', fh);
    evalc('[path, T, ~, ~, obs] = astar_3d_planner(cfg);');
    [ctrl, ~, flown] = setup_closed_loop(path, T);
    obs.path = flown; obs.start = flown(1, 1:3); obs.goal = flown(end, 1:3);
    mdl = build_obstacle_world(obs, 'Drone_closed_loop');
    in = Simulink.SimulationInput(mdl).setVariable('ctrl', ctrl) ...
        .setVariable('ctrl_x0', evalin('base', 'ctrl_x0')) ...
        .setModelParameter('StopTime', num2str(T), 'SimMechanicsOpenEditorOnUpdate', 'off');
    out = sim(in);
    Y = out.y_meas; if ndims(Y) == 3, Y = reshape(permute(Y, [3 1 2]), size(Y, 3), []); end
    P = Y(:, 10:12); h = obs.size / 2;
    cl = inf; for i = 1:size(obs.centers, 1)
        d = max(abs(P - obs.centers(i, :)) - h, 0); cl = min(cl, min(sqrt(sum(d.^2, 2))));
    end
    clPlan = inf; for i = 1:size(obs.centers, 1)
        d = max(abs(flown(:, 1:3) - obs.centers(i, :)) - h, 0); clPlan = min(clPlan, min(sqrt(sum(d.^2, 2))));
    end
    e = zeros(size(P, 1), 1); for k = 1:size(P, 1), e(k) = min(sqrt(sum((flown(:, 1:3) - P(k, :)).^2, 2))); end
    fprintf('RESULT N=%3d size %.0f fullH %d | plan clearance %.2f m | real drone clearance %.2f m | track RMS %.2f max %.2f | goal %.2f m\n', ...
        N, sz, fh, clPlan, cl, rms(e), max(e), norm(P(end, :) - obs.goal));
end
