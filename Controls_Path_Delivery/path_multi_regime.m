function [path, T] = path_multi_regime()
%PATH_MULTI_REGIME 3D A* obstacle avoidance trajectory across all 3 flight regimes:
%  - Hover (0 - 12 m/s)
%  - Transition (12 - 24 m/s)
%  - Full Forward Flight (26 m/s)
%  - Deceleration back to Hover Landing
%  Returns: path [N x 4] (x, y, z, V) and T = 94 s.
%  Usage in original repo:
%     [path, T] = path_multi_regime();
%     R = run_path(path, T, true);

here = fileparts(mfilename('fullpath'));
d = load(fullfile(here, 'path_multi_regime.mat'), 'path', 'T');
path = d.path;
T = d.T;
end
