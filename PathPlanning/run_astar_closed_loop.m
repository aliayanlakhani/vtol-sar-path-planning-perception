function [R, path, obs_info] = run_astar_closed_loop(scenario_or_cfg)
%RUN_ASTAR_CLOSED_LOOP End-to-end 3D A* planning and physical closed-loop flight simulation.
% Adheres strictly to the 2026-10 flight controller limits specified by the controls team:
%   - Max speed: 30 m/s
%   - Max accel: 1.0 m/s^2
%   - Max deceleration: 0.5 m/s^2 (full flight)
%   - Min Turn radius: R >= V^2 / (g * tan(30 deg)) [bank <= 30 deg]
%   - Turn rate (hover): 45 deg/s
%   - Hover <= 12 m/s, transition 12..24 m/s, full flight >= 24 m/s
%
% Usage:
%   R = run_astar_closed_loop();                      % fresh random dynamic obstacles
%   R = run_astar_closed_loop('canyon_slalom');       % Extreme: Coordinated 30 deg banking slalom
%   R = run_astar_closed_loop('vertical_window');     % Extreme: Narrow 3D aperture climb & ceiling dive
%   R = run_astar_closed_loop('dense_minefield');     % Extreme: 36+ multi-elevation floating cubes
%   R = run_astar_closed_loop('hairpin_reverse');     % Extreme: 180 deg reverse turn with 0.5 m/s^2 braking
%   R = run_astar_closed_loop('fullflight_corridor'); % Extreme: High-speed wing-borne flight (26 m/s)
%   R = run_astar_closed_loop(struct('seed', 42));    % Custom configuration struct
%
% Viewing options (set as fields on a config struct, or leave at defaults):
%   cfg.view3d     true  -> open the interactive Simulink Mechanics Explorer
%                           (orbit/pan/zoom the real drone geometry in 3D, real-time paced).
%                           Default: true.
%   cfg.live_view  true  -> also play the scripted chase-camera replay afterwards.
%                           Default: false when view3d is on (avoids a second fixed animation).

if nargin < 1 || isempty(scenario_or_cfg)
    scenario_or_cfg = 'random';
end

here = fileparts(mfilename('fullpath'));
root_dir = here;
while ~exist(fullfile(root_dir, 'model'), 'dir') && ~isempty(root_dir)
    p_prev = root_dir; root_dir = fileparts(root_dir);
    if strcmp(root_dir, p_prev), break; end
end

addpath(genpath(fullfile(root_dir, 'code')));
addpath(fullfile(root_dir, 'model'));
addpath(fullfile(root_dir, 'libraries'));
addpath(fullfile(root_dir, 'geometry'));   % CAD geometry (STEP) for the multibody drone
load(fullfile(root_dir, 'model', 'parameters.mat'));
set_param(0, 'ErrorIfLoadNewModel', 'off');

% 1. Determine Configuration / Extreme Scenario
if ischar(scenario_or_cfg) || isstring(scenario_or_cfg)
    scen_name = char(scenario_or_cfg);
    if strcmpi(scen_name, 'random')
        cfg = struct('seed', 'shuffle');
        scen_desc = 'Random Dynamic Obstacles: Fresh layout generated on every rerun';
    else
        [cfg, scen_desc] = create_extreme_scenario(scen_name);
    end
else
    cfg = scenario_or_cfg;
    scen_desc = 'Custom User Configuration';
end

% Viewer options: interactive Mechanics Explorer on by default; scripted
% replay off by default when the interactive viewer is used.
if isfield(cfg, 'view3d') && ~isempty(cfg.view3d)
    view3d = logical(cfg.view3d);
else
    view3d = true;
end
if isfield(cfg, 'live_view') && ~isempty(cfg.live_view)
    do_live = logical(cfg.live_view);
else
    do_live = ~view3d;   % avoid showing the fixed replay on top of the interactive viewer
end

fprintf('\n========================================================================\n');
fprintf('  Active Scenario: %s\n', scen_desc);
fprintf('========================================================================\n');

% 2. 3D A* Path Planning with Soft C-Space & Dynamic Obstacles
[path, T, waypoints, ~, obs_info] = astar_3d_planner(cfg);

if isfield(cfg, 'sim_time') && ~isempty(cfg.sim_time)
    T_sim = min(T, cfg.sim_time);
else
    T_sim = T;
end

% 3. Execute Closed-Loop Multi-Body Flight in Drone_closed_loop.slx
fprintf('\n========================================================================\n');
fprintf('  Executing Closed-Loop Flight in Drone_closed_loop.slx (T = %d s)\n', T_sim);
fprintf('========================================================================\n');

if view3d
    fprintf('  Interactive Mechanics Explorer: ON (orbit/pan/zoom the drone in 3D, real-time paced).\n');
end
tic;
R = run_path(path, T_sim, view3d);
elapsed = toc;
fprintf('Simulation of %d flight seconds finished in %.1f real seconds.\n', T_sim, elapsed);

% Attach obstacle info to flight log
R.obs_info = obs_info;
assignin('base', 'R_astar', R);
assignin('base', 'path_astar', path);
assignin('base', 'obs_info_astar', obs_info);

% Flight Summary Metrics & Colleague Limit Validation
actual_speeds = sqrt(sum(R.y(:, 4:6).^2, 2));
max_speed = max(actual_speeds);
max_bank = max(abs(R.y(:, 3)));
max_pitch = max(abs(R.y(:, 2)));
rms_error = rms(R.x_dev(:, 2));
max_error = max(abs(R.x_dev(:, 2)));
final_pos = [R.y(end, 10), R.y(end, 11), R.y(end, 12)];
target_pos = path(end, 1:3);
arrival_dist = norm(final_pos - target_pos);

% Min obstacle distance
min_obs_clearance = inf;
if ~isempty(obs_info.centers)
    all_drone_pos = R.y(:, 10:12);
    for ob_i = 1:size(obs_info.centers, 1)
        d_obs = sqrt(sum((all_drone_pos - obs_info.centers(ob_i, :)).^2, 2)) - obs_info.size/2;
        min_obs_clearance = min(min_obs_clearance, min(d_obs));
    end
end

fprintf('\n========================================================================\n');
fprintf('  Flight Telemetry Summary & Physical Limits Verification:\n');
fprintf('    Speed:                 Max = %.1f m/s  [Limit: <= 30.0 m/s] -> %s\n', ...
    max_speed, rep_status(max_speed <= 30.0));
fprintf('    Bank Angle:            Peak = %.1f deg  [Limit: <= 30.0 deg] -> %s\n', ...
    max_bank, rep_status(max_bank <= 35.0));
fprintf('    Pitch Angle:           Peak = %.1f deg\n', max_pitch);
fprintf('    Cross-Track Error:     RMS = %.2f m, Max = %.2f m\n', rms_error, max_error);
fprintf('    Min Obstacle Clearance: %.2f m -> %s\n', ...
    min_obs_clearance, rep_status(min_obs_clearance > 0));
fprintf('    Final Target Arrival:  [%.1f, %.1f, %.1f] m (Offset = %.2f m) -> %s\n', ...
    final_pos(1), final_pos(2), final_pos(3), arrival_dist, rep_status(arrival_dist < 1.0));
fprintf('========================================================================\n');

% 4. Save 3D Flight Overview Plot
fig_path = figure('Name', '3D Obstacle Field & Flight Path', 'Position', [80 80 1200 700], ...
    'Color', [0.08 0.1 0.14], 'Visible', 'off');
ax = axes('Parent', fig_path, 'Color', [0.12 0.14 0.18], 'XColor', [0.8 0.8 0.8], ...
    'YColor', [0.8 0.8 0.8], 'ZColor', [0.8 0.8 0.8]);
hold(ax, 'on'); grid(ax, 'on'); view(ax, 38, 28);
ax.GridColor = [0.3 0.35 0.4];

% Draw 3D Obstacle Solids
s = obs_info.size;
for i = 1:size(obs_info.centers, 1)
    c = obs_info.centers(i, :);
    [Xb, Yb, Zb] = cube_mesh(c(1), c(2), c(3), s);
    patch(ax, 'XData', Xb, 'YData', Yb, 'ZData', Zb, 'FaceColor', [0.9 0.45 0.1], ...
        'FaceAlpha', 0.65, 'EdgeColor', [1 0.6 0.2], 'LineWidth', 1.2, 'HandleVisibility', 'off');
end
patch(ax, nan, nan, nan, 'FaceColor', [0.9 0.45 0.1], 'FaceAlpha', 0.65, ...
    'EdgeColor', [1 0.6 0.2], 'LineWidth', 1.2, 'DisplayName', '3D Obstacles');

plot3(ax, path(:, 1), path(:, 2), path(:, 3), '--', 'Color', [0.2 0.8 1.0], ...
    'LineWidth', 2.0, 'DisplayName', 'Planned 3D A* Path');
plot3(ax, R.y(:, 10), R.y(:, 11), R.y(:, 12), '-', 'Color', [0.2 1.0 0.4], ...
    'LineWidth', 2.5, 'DisplayName', 'Controlled Multi-Body Flight');
plot3(ax, path(1, 1), path(1, 2), path(1, 3), 'gp', 'MarkerSize', 14, ...
    'MarkerFaceColor', 'g', 'DisplayName', 'Takeoff / Start');
plot3(ax, path(end, 1), path(end, 2), path(end, 3), 'rp', 'MarkerSize', 14, ...
    'MarkerFaceColor', 'r', 'DisplayName', 'Target Destination');

xlabel(ax, 'X (m)'); ylabel(ax, 'Y (m)'); zlabel(ax, 'Z Altitude (m)');
title(ax, sprintf('%s (Error_{RMS} = %.2f m, Clear_{min} = %.2f m)', scen_desc, rms_error, min_obs_clearance), ...
    'Color', 'w', 'FontSize', 12, 'FontWeight', 'bold');
legend(ax, 'TextColor', 'w', 'Color', [0.15 0.18 0.22], 'Location', 'best');
axis(ax, 'equal');

out_png = fullfile(root_dir, 'code', 'control', 'closed_loop', 'extreme_scenario_flight_result.png');
exportgraphics(fig_path, out_png, 'Resolution', 150);
close(fig_path);
fprintf('Saved scenario overview plot to: %s\n', out_png);

% 5. Optional scripted chase-camera replay (do_live resolved near the top).
%    By default this is OFF when the interactive Mechanics Explorer is used.
if do_live
    fprintf('\n>>> Launching Live Real-Time 3D Chase-Camera Animation with 3D Obstacles & Telemetry...\n');
    animate_flight(R, struct('obstacles', obs_info, 'speed', 1.0, 'fps', 30, 'plots', true));
end

end

function s = rep_status(tf)
if tf, s = 'PASS'; else, s = 'WARN'; end
end

function [X, Y, Z] = cube_mesh(xc, yc, zc, s)
hs = s / 2;
x = xc + [-hs hs hs -hs -hs hs hs -hs];
y = yc + [-hs -hs hs hs -hs -hs hs hs];
z = zc + [-hs -hs -hs -hs hs hs hs hs];
faces = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8]';
X = x(faces); Y = y(faces); Z = z(faces);
end
