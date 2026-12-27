function Rr = oc_fly_real_drone(C, W, R, showViewer)
%OC_FLY_REAL_DRONE Fly the trajectory the live planner committed to on the
% REAL multibody VTOL drone with the controls team's gain-scheduled LQI
% (model/Drone_closed_loop.slx + model/Drone_plant.slx, used unchanged via
% copies), in the same world and on the same clock as the moving obstacles.
%
%   Rr = oc_fly_real_drone(C, W, R)          % fast check, no viewer
%   Rr = oc_fly_real_drone(C, W, R, true)    % + Mechanics Explorer replay
%
% Interface to the controller (exactly what the drone software would send):
% path N x 4 [x y z V] in the world frame, z up, starting at the hover point.
if nargin < 4, showViewer = false; end
root = oc_root();
addpath(genpath(fullfile(root, 'code'))); addpath(fullfile(root, 'model'));
addpath(fullfile(root, 'libraries')); addpath(fullfile(root, 'geometry'));
license('checkout', 'SimMechanics');
set_param(0, 'ErrorIfLoadNewModel', 'off');

% ---- committed trajectory -> controller path [x y z V], 1 m spacing ------
P = R.p; s = [0; cumsum(sqrt(sum(diff(P, 1, 1).^2, 2)))];
[s, iu] = unique(s); P = P(iu, :); Vs = R.speed(iu);
sq = unique([(0:1:s(end))'; s(end)]);
path = [interp1(s, P, sq), interp1(s, Vs, sq)];   % committed position + committed speed
path(1, 1:3) = C.drone.p0; path(:, 4) = max(path(:, 4), 0.5); path(end, 4) = 0;
T = ceil(R.time + 8);

load_system('Drone_closed_loop');
[ctrl, ~, flown] = setup_closed_loop(path, T);
[mdl, scene] = oc_build_scene(C, W, flown);
in = Simulink.SimulationInput(mdl).setVariable('ctrl', ctrl);
if evalin('base', 'exist(''ctrl_x0'',''var'')'), in = in.setVariable('ctrl_x0', evalin('base', 'ctrl_x0')); end
in = in.setModelParameter('StopTime', num2str(T), 'SimMechanicsOpenEditorOnUpdate', 'off');

fprintf('Real multibody flight (fast pass, %d s of flight)...\n', T);
out = sim(in);
if ~isempty(out.ErrorMessage), error('oc_fly_real_drone:sim', '%s', out.ErrorMessage); end
Y = out.y_meas; if ndims(Y) == 3, Y = reshape(permute(Y, [3 1 2]), size(Y, 3), []); end
Rr.t = out.tout(:); Rr.p = Y(:, 10:12);
[Rr.t, iu] = unique(Rr.t); Rr.p = Rr.p(iu, :);
Rr.speed = [0; sqrt(sum(diff(Rr.p, 1, 1).^2, 2)) ./ diff(Rr.t)];
Rr.speed = movmean(Rr.speed, 25);
Rr.cS = oc_static_distance(W, Rr.p, false) - C.drone.radius;
Rr.cD = inf(numel(Rr.t), 1);
for k = 1:numel(Rr.t)
    [Pd, ~, Rd] = oc_dyn_state(W, Rr.t(k));
    if ~isempty(Pd), Rr.cD(k) = min(sqrt(sum((Pd - Rr.p(k, :)).^2, 2)) - Rd) - C.drone.radius; end
end
% tracking of the committed trajectory (same time base)
Pc = interp1(R.t, R.p, min(Rr.t, R.t(end)));
Rr.trackErr = sqrt(sum((Rr.p - Pc).^2, 2));
e = zeros(numel(Rr.t), 1);
for k = 1:numel(Rr.t), e(k) = min(sqrt(sum((flown(:, 1:3) - Rr.p(k, :)).^2, 2))); end
Rr.pathErr = e;
Rr.minStatic = min(Rr.cS); Rr.minDyn = min(Rr.cD);
Rr.arrival = norm(Rr.p(end, :) - W.goal);
Rr.model = mdl; Rr.path = flown;

if showViewer
    oc_add_path_line(scene, Rr.p, 'Flown', [1.0 0.85 0.0], 0.06, 0.6, 1.0);
    fprintf('Mechanics Explorer replay in real time (blue = live plan, yellow = real drone)...\n');
    in2 = in.setModelParameter('SimMechanicsOpenEditorOnUpdate', 'on', 'EnablePacing', 'on', 'PacingRate', '1');
    out2 = sim(in2);
    if ~isempty(out2.ErrorMessage), warning('oc_fly_real_drone:viewer', '%s', out2.ErrorMessage); end
end
end