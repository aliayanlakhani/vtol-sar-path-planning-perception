%% RUN_VISUAL_DEMO  One-click 3D A* obstacle-avoidance visualization.
%
%   Opens the interactive Simulink Mechanics Explorer and flies a drone
%   through a field of floating obstacle cubes, planned live by 3D A*.
%   You can orbit / pan / zoom the 3D scene with the mouse while it runs.
%
%   This is the VISUAL demo: you clearly see the obstacles (cubes), the
%   start/goal markers, the breadcrumb trail, and the drone weaving past
%   them. The obstacle field + start/goal are configured in:
%       Drone_AStar_3D_Support\astar_overrides.json
%   Edit that file (obstacle count/size, seed, start, goal) to change the
%   scene -- no need to touch the model. Set "AStar_RandomSeed": "random"
%   for a fresh layout every run.
%
%   For the high-fidelity version (real multibody VTOL drone + LQR control),
%   run PathPlanning\run_demo.m instead.

clear; clc;

here = fileparts(mfilename('fullpath'));
root_dir = here;
while ~exist(fullfile(root_dir, 'model'), 'dir') && ~isempty(root_dir)
    prev = root_dir; root_dir = fileparts(root_dir);
    if strcmp(root_dir, prev), break; end
end

addpath(genpath(fullfile(root_dir, 'code')));
addpath(fullfile(root_dir, 'model'));
addpath(fullfile(root_dir, 'libraries'));
addpath(fullfile(root_dir, 'geometry'));
addpath(fullfile(root_dir, 'PathPlanning'));
addpath(fullfile(root_dir, 'PathPlanning', 'Drone_AStar_3D_Support'));

fprintf('\n');
fprintf('############################################################\n');
fprintf('#  3D A* OBSTACLE-AVOIDANCE VISUALIZATION                   #\n');
fprintf('#  Drone flies past floating obstacle cubes in 3D.         #\n');
fprintf('#  Orbit / pan / zoom the scene in Mechanics Explorer.     #\n');
fprintf('############################################################\n');

mdl = 'Drone_AStar_3D_Corrected';
load_system(fullfile(root_dir, 'PathPlanning', [mdl '.slx']));

% Show the interactive 3D viewer and pace it in real time.
set_param(mdl, 'SimMechanicsOpenEditorOnUpdate', 'on');
set_param(mdl, 'EnablePacing', 'on', 'PacingRate', '1');

sim(mdl);

fprintf('\nVisual demo complete. Use the Mechanics Explorer window to\n');
fprintf('orbit (left-drag), pan (shift/middle-drag) and zoom (scroll).\n\n');