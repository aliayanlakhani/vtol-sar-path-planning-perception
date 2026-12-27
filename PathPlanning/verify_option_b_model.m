% Export Option B as .slx, then reopen it fresh and run it (no viewer) to check.
root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root, 'PathPlanning'));
export_option_b_model(42);
bdclose('all'); evalin('base', 'clear ctrl ctrl_x0');
d = fullfile(root, 'Presentation', 'Option_B');
load_system(fullfile(d, 'OptionB_closed_loop.slx')); m = 'OptionB_closed_loop';
fprintf('ctrl loaded on open: %d | Plant -> %s\n', evalin('base', 'exist(''ctrl'',''var'')'), ...
    get_param([m '/Plant'], 'ReferencedSubsystem'));
b = find_system([m '/Plant/astar_obstacles'], 'SearchDepth', 1, 'Type', 'block');
n = cellfun(@(x) get_param(x, 'Name'), b, 'UniformOutput', false);
fprintf('scene: obstacles %d, planned segs %d, flown segs %d\n', ...
    sum(~cellfun(@isempty, regexp(n, '^Obstacle\d+$'))), sum(startsWith(n, 'Planned_seg')), sum(startsWith(n, 'Flown_seg')));
out = sim(Simulink.SimulationInput(m).setModelParameter('SimMechanicsOpenEditorOnUpdate', 'off', 'EnablePacing', 'off'));
Y = out.y_meas; if ndims(Y) == 3, Y = reshape(permute(Y, [3 1 2]), size(Y, 3), []); end
D = load(fullfile(d, 'OptionB_data.mat'));
fprintf('VERIFY: flight end %s, goal %s, distance %.2f m\n', mat2str(Y(end, 10:12), 3), ...
    mat2str(D.obs_info.goal, 3), norm(Y(end, 10:12) - D.obs_info.goal));
