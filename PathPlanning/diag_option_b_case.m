% Diagnose one Option B case on the real drone (N=200, 3 m, full height, seed 104)
root = fileparts(fileparts(mfilename('fullpath')));
addpath(genpath(fullfile(root, 'code'))); addpath(fullfile(root, 'model'));
addpath(fullfile(root, 'libraries')); addpath(fullfile(root, 'geometry'));
addpath(fullfile(root, 'PathPlanning'));
license('checkout', 'SimMechanics'); set_param(0, 'ErrorIfLoadNewModel', 'off');
load_system('Drone_closed_loop');
cfg = struct('seed', 104, 'num_obstacles', 200, 'obstacle_size', 3, 'full_height', true);
[path, T] = astar_3d_planner(cfg);
[ctrl, ~, flown] = setup_closed_loop(path, T);
in = Simulink.SimulationInput('Drone_closed_loop').setVariable('ctrl', ctrl) ...
    .setVariable('ctrl_x0', evalin('base', 'ctrl_x0')) ...
    .setModelParameter('StopTime', num2str(T));
out = sim(in);
Y = out.y_meas; if ndims(Y) == 3, Y = reshape(permute(Y, [3 1 2]), size(Y, 3), []); end
t = out.tout; P = Y(:, 10:12);
e = zeros(size(P, 1), 1); for k = 1:size(P, 1), e(k) = min(sqrt(sum((flown(:, 1:3) - P(k, :)).^2, 2))); end
k = find(e > 5, 1);
fprintf('DIAG diverges at t=%.1f s, pos %s, att [psi theta phi] %s, speed %.1f\n', t(k), mat2str(P(k, :), 3), mat2str(Y(k, 1:3), 3), norm(Y(k, 4:6)));
[~, j] = min(sum((flown(:, 1:3) - P(max(k - 50, 1), :)).^2, 2));
fprintf('DIAG path there: rows %d..%d\n', j, min(j + 8, size(flown, 1)));
disp(flown(max(j - 2, 1):min(j + 8, end), :));
for tq = round(t(k)) - 6:round(t(k)) + 1
    [~, i] = min(abs(t - tq));
    fprintf('DIAG t=%3d pos %s att %s V %.1f err %.2f\n', tq, mat2str(P(i, :), 3), mat2str(Y(i, 1:3), 3), norm(Y(i, 4:6)), e(i));
end
save(fullfile(tempdir, 'diag104.mat'), 'flown', 'Y', 't', 'path');
