function export_option_b_model(seed)
%EXPORT_OPTION_B_MODEL Save Option B as a permanent Simulink model that can be
% opened and run with the Run button:
%   Presentation/Option_B/OptionB_closed_loop.slx  (copy of Drone_closed_loop, open this one)
%   Presentation/Option_B/OptionB_plant.slx        (copy of Drone_plant + scene, used by it)
%   Presentation/Option_B/OptionB_data.mat         (ctrl, ctrl_x0, path, obstacles)
%
%   export_option_b_model()      % obstacle layout seed 42
%   export_option_b_model(7)     % another fixed layout
%
% The controls team's model/*.slx files are only read, never modified.
% Contents of the saved model: ground plane, obstacle cubes, start / goal
% markers, the planned A* path (blue tube) and the flight of the real drone
% with the LQI (yellow line, recorded in a first simulation pass).
if nargin < 1 || isempty(seed), seed = 42; end
root = fileparts(fileparts(mfilename('fullpath')));
addpath(genpath(fullfile(root, 'code'))); addpath(fullfile(root, 'model'));
addpath(fullfile(root, 'libraries')); addpath(fullfile(root, 'geometry'));
addpath(fullfile(root, 'PathPlanning'));
license('checkout', 'SimMechanics');
set_param(0, 'ErrorIfLoadNewModel', 'off');
outDir   = fullfile(root, 'Presentation', 'Option_B');
mdlNew   = 'OptionB_closed_loop';
plantNew = 'OptionB_plant';
for m = {mdlNew, plantNew}, if bdIsLoaded(m{1}), close_system(m{1}, 0); end, end

% 1. plan + controller setup (same as run_demo_with_obstacles)
[path, T, ~, ~, obs_info] = astar_3d_planner(struct('seed', seed));
load_system('Drone_closed_loop');
[ctrl, ~, flown] = setup_closed_loop(path, T);
ctrl_x0 = evalin('base', 'ctrl_x0');
obs_info.path = flown; obs_info.start = flown(1, 1:3); obs_info.goal = flown(end, 1:3);

% 2. scene in temporary copies (blue planned path included)
obsmdl = build_obstacle_world(obs_info, 'Drone_closed_loop');

% 3. pass 1: real drone + LQI, record the flight -> yellow line
in = Simulink.SimulationInput(obsmdl).setVariable('ctrl', ctrl).setVariable('ctrl_x0', ctrl_x0) ...
    .setModelParameter('StopTime', num2str(T), 'SimMechanicsOpenEditorOnUpdate', 'off');
fprintf('Recording the real flight (%d s)...\n', T);
out = sim(in);
if ~isempty(out.ErrorMessage), error('export_option_b_model:sim', '%s', out.ErrorMessage); end
Y = out.y_meas; if ndims(Y) == 3, Y = reshape(permute(Y, [3 1 2]), size(Y, 3), []); end
add_path_line([obsmdl '/Plant/astar_obstacles'], Y(:, 10:12), 'Flown', [1.0 0.85 0.0], 0.05, 0.4, 1.0);

% 4. save permanently under own names
% The scene was edited through the Plant subsystem-reference instance; those
% edits are only written to the plant file when the parent is saved with
% SaveDirtyReferencedModels. Then the plant copy is saved as OptionB_plant.
save_system(obsmdl, 'SaveDirtyReferencedModels', 'on');          % writes %TEMP% copies
save_system('Drone_plant_obs', fullfile(outDir, [plantNew '.slx']));
if isempty(find_system(plantNew, 'SearchDepth', 1, 'Name', 'astar_obstacles'))
    error('export_option_b_model:scene', 'Scene missing in the saved plant.');
end
set_param([obsmdl '/Plant'], 'ReferencedSubsystem', plantNew);
cb = sprintf([ ...
    '%% Option B: set paths and load the controller data (runs on open)\n' ...
    'd_ = fileparts(get_param(''%s'', ''FileName''));\n' ...
    'r_ = fileparts(fileparts(d_));\n' ...
    'addpath(d_, r_, genpath(fullfile(r_, ''code'')), fullfile(r_, ''model''), ...\n' ...
    '    fullfile(r_, ''libraries''), fullfile(r_, ''geometry''));\n' ...
    'license(''checkout'', ''SimMechanics'');\n' ...
    'load(fullfile(d_, ''OptionB_data.mat''), ''ctrl'', ''ctrl_x0'');\n' ...
    'clear d_ r_'], mdlNew);
set_param(obsmdl, 'PostLoadFcn', cb, 'StopTime', 'ctrl.T', ...
    'SimMechanicsOpenEditorOnUpdate', 'on', 'EnablePacing', 'on', 'PacingRate', '1');
save_system(obsmdl, fullfile(outDir, [mdlNew '.slx']));
ctrl.T = T;
save(fullfile(outDir, 'OptionB_data.mat'), 'ctrl', 'ctrl_x0', 'obs_info', 'flown', 'T', 'seed');
fprintf('Saved %s.slx, %s.slx and OptionB_data.mat in %s\n', mdlNew, plantNew, outDir);
end
