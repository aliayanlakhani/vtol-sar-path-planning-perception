%% RUN_DEMO  One-click integrated A* + VTOL closed-loop flight demonstration.
%
%   Press the "Run A* Flight Demo" project shortcut (or run this script) to:
%     1. Generate a FRESH random 3D obstacle field (new layout every run).
%     2. Plan a collision-free, kinematically-feasible 3D path with A*.
%     3. Fly it on the real multibody VTOL drone under the team's
%        gain-scheduled LQI closed-loop controller (Drone_closed_loop.slx).
%     4. Validate telemetry against the 2026-10 flight-controller limits.
%     5. Show a 3D overview plot and a live real-time chase-camera animation.
%
%   This is the integrated deliverable combining:
%     - Path planning  (A* planner + obstacle generation)          [this folder]
%     - Controls       (2D gain-scheduled LQI closed-loop)         [code/control]
%     - Vehicle design (updated 2026-10 multibody VTOL drone)      [model/]
%
%   To replay a fixed, repeatable scenario instead of random obstacles, call
%   run_astar_closed_loop with a named scenario, e.g.:
%       run_astar_closed_loop('canyon_slalom')
%       run_astar_closed_loop('dense_minefield')
%       run_astar_closed_loop('vertical_window')
%       run_astar_closed_loop('hairpin_reverse')
%       run_astar_closed_loop('fullflight_corridor')
%
%   Author: Path Planning team.  Integrated with Controls + Design, 2026-10.

clear; clc;

%% Resolve project root and set up paths (robust to current folder)
here = fileparts(mfilename('fullpath'));
root_dir = here;
while ~exist(fullfile(root_dir, 'model'), 'dir') && ~isempty(root_dir)
    prev = root_dir;
    root_dir = fileparts(root_dir);
    if strcmp(root_dir, prev), break; end
end

addpath(genpath(fullfile(root_dir, 'code')));
addpath(fullfile(root_dir, 'model'));
addpath(fullfile(root_dir, 'libraries'));
addpath(fullfile(root_dir, 'geometry'));   % CAD geometry (STEP) for the multibody drone
addpath(fullfile(root_dir, 'PathPlanning'));

fprintf('\n');
fprintf('############################################################\n');
fprintf('#  INTEGRATED A* PATH PLANNING + VTOL CLOSED-LOOP FLIGHT    #\n');
fprintf('#  Fresh random obstacle field generated on every run.     #\n');
fprintf('############################################################\n');

%% Run the end-to-end pipeline with visible obstacles in Mechanics Explorer
R = run_demo_with_obstacles('random');

fprintf('\nDemo complete. Results are in base workspace as:\n');
fprintf('  R_astar        - full flight telemetry log\n');
fprintf('  path_astar     - planned 3D path [X Y Z V]\n');
fprintf('  obs_info_astar - obstacle field (centers + size)\n\n');
