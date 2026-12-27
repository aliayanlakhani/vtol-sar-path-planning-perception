function rigFrameChunk(mode, varargin)
%RIGFRAMECHUNK  Build the 4-view rig and render frame ranges as PNG files.
%
%   rigFrameChunk('build')                 Build the 2x2 rig figure from the
%                                          base-workspace flight track (ftd,
%                                          ft_time) and store the rig struct in
%                                          base as RG_H. Positions frame 1.
%   rigFrameChunk('render', idx, tag, res) Render frames idx (row vector of
%                                          sample indices) to
%                                          view_out\frames\<tag>_%04d.png using
%                                          the rig held in base RG_H.
%   rigFrameChunk('close')                 Delete the rig figure, clear RG_H.
%
%   This is the chunk-friendly equivalent of Drone_4View_Rig.m: MATLAB's
%   figure-level captures only composite the current axes once several
%   perspective subplot cameras share a figure, so every frame is assembled
%   from per-axes exportgraphics exports (see captureRigMosaic.m). Rendering
%   ~4 exportgraphics calls per frame exceeds a single dialog/session call
%   budget, hence the chunked PNG pipeline; the MP4 is assembled afterwards
%   from the PNG frames.

switch lower(mode)
    case 'build'
        buildRig();
    case 'render'
        idx = varargin{1};
        tag = varargin{2};
        res = varargin{3};
        renderChunk(idx, tag, res);
    case 'close'
        RG = evalin('base', 'RG_H');
        if isfield(RG, 'fig') && isgraphics(RG.fig)
            delete(RG.fig);
        end
        evalin('base', 'clear RG_H');
        fprintf('### rigFrameChunk: rig closed.\n');
    otherwise
        error('rigFrameChunk:mode', 'Unknown mode %s.', mode);
end
end

% =========================================================================
function buildRig()
ftd = evalin('base', 'ftd');
try, ftt = evalin('base', 'ft_time'); catch, ftt = (0:size(ftd,1)-1).'; end
if isempty(ftt) || numel(ftt) ~= size(ftd, 1)
    ftt = (0:size(ftd, 1) - 1).';
end
ft_data = double(ftd); ft_time = double(ftt(:));

try, N  = evalin('base', 'AStar_GridSize');     catch, N  = 10; end
N = max(5, round(N));
try, OP = evalin('base', 'Obstacle_Positions'); catch, OP = zeros(0, 3); end
try, OS = evalin('base', 'AStar_ObstacleSize'); catch, OS = 1.0; end
try, SP = evalin('base', 'Start_Marker_Pos(:)'''); catch, SP = [1 1 0.1]; end
try, GP = evalin('base', 'Goal_Marker_Pos(:)''');  catch, GP = [9 9 5];   end
OP = double(OP);
active = OP(all(OP > -40, 2), :);
if isempty(active), active = zeros(0, 3); end
OS = max(0.2, double(OS));

fig = figure('Name', 'Drone 4-View Camera Rig (body-fixed)', ...
             'Color', [0.05 0.07 0.1], 'Position', [60 60 1280 760]);
panels = {'FRONT', 'REAR', 'LEFT', 'RIGHT'};
axesAll = gobjects(1, 4);
for k = 1:4
    ax = subplot(2, 2, k, 'Parent', fig);
    hold(ax, 'on'); grid(ax, 'off'); box(ax, 'on');
    axis(ax, 'equal');
    xlim(ax, [0, N]); ylim(ax, [0, N]); zlim(ax, [0, N]);
    ax.Color = [0.09 0.11 0.15];
    ax.XColor = [0.6 0.6 0.6]; ax.YColor = [0.6 0.6 0.6]; ax.ZColor = [0.6 0.6 0.6];
    ax.GridColor = [0.3 0.3 0.3];
    ax.FontSize = 8;
    xlabel(ax, 'X (m)'); ylabel(ax, 'Y (m)'); zlabel(ax, 'Z (m)');
    camproj(ax, 'perspective');
    view(ax, 3);
    camva(ax, 55);
    axesAll(k) = ax;
    setupScene(ax, N, active, OS, SP, GP, ft_data);
    title(ax, sprintf('%s  |  t = %.2f s', panels{k}, ft_time(1)), ...
          'Color', 'w', 'FontWeight', 'bold', 'FontSize', 10);
end
cam_dist = 3.4;
setDroneAndCams(axesAll, panels, ft_data(1, :), cam_dist, ft_time(1));
drawnow;

RG = struct('fig', fig, 'axesAll', axesAll, 'panels', {panels}, ...
            'cam_dist', cam_dist, 'ft_data', ft_data, 'ft_time', ft_time);
assignin('base', 'RG_H', RG);
fprintf('### rigFrameChunk: rig built, %d samples ready.\n', size(ft_data, 1));
end

% =========================================================================
function renderChunk(idx, tag, res)
RG = evalin('base', 'RG_H');
ft_data = RG.ft_data; ft_time = RG.ft_time; panels = RG.panels;
cam_dist = RG.cam_dist; axesAll = RG.axesAll;

% Lock the figure to a fixed pixel size. The per-axes export canvas size
% derives from the axes pixel size, and VideoWriter requires every frame to
% have identical dimensions, so the figure must NOT be resized between or
% during chunk calls (MATLAB's window manager did so before, producing 19
% distinct canvas sizes and a broken MP4).
fig = RG.fig;
set(fig, 'Units', 'pixels', 'Position', [60 60 1280 760]);
drawnow; pause(0.3);

% Deterministic per-panel tile: derive once from a panel-1 export at this
% resolution and cache it in RG_H, then pass it to captureRigMosaic on every
% frame so the returned canvas has exactly the same dimensions each call.
if ~isfield(RG, 'tile') || isempty(RG.tile)
    tp = fullfile(tempdir, 'rigmosaic');
    if ~exist(tp, 'dir'), mkdir(tp); end
    exportgraphics(axesAll(1), fullfile(tp, 'tile.png'), 'Resolution', res);
    tsz = size(imread(fullfile(tp, 'tile.png')));
    RG.tile = tsz(1:2);
    assignin('base', 'RG_H', RG);
end

support = fileparts(mfilename('fullpath'));
outdir  = fullfile(support, 'view_out', 'frames');
if ~exist(outdir, 'dir'), mkdir(outdir); end

t0 = tic;
for i = idx(:).'
    k = round(i);
    k = max(1, min(size(ft_data, 1), k));
    setDroneAndCams(axesAll, panels, ft_data(k, :), cam_dist, ft_time(k));
    drawnow; pause(0.01);
    m = captureRigMosaic(axesAll, res, RG.tile);
    imwrite(m, fullfile(outdir, sprintf('%s_%04d.png', tag, k)));
end
fprintf('### rigFrameChunk: rendered %d frames (idx %d..%d) in %.1fs\n', ...
        numel(idx), min(idx), max(idx), toc(t0));
end

% =========================================================================
function setupScene(ax, N, active, OS, SP, GP, ft_data)
[gx, gy] = meshgrid(0:1:N);
surf(ax, gx, gy, zeros(size(gx)), ...
     'FaceColor', [0.13 0.16 0.2], 'EdgeColor', [0.32 0.36 0.42], ...
     'FaceAlpha', 1);
if ~isempty(active)
    for c = 1:size(active, 1)
        drawCube(ax, active(c, :), OS);
    end
end
plot3(ax, SP(1), SP(2), SP(3), 'g^', 'MarkerSize', 10, ...
      'MarkerFaceColor', [0.1 0.8 0.25], 'MarkerEdgeColor', 'k');
plot3(ax, GP(1), GP(2), GP(3), 'rd', 'MarkerSize', 10, ...
      'MarkerFaceColor', [0.95 0.2 0.2], 'MarkerEdgeColor', 'k');
plot3(ax, ft_data(:, 1), ft_data(:, 2), ft_data(:, 3), ...
      'Color', [0.15 0.3 0.5], 'LineWidth', 1.2);
end

% =========================================================================
function drawCube(ax, c, s)
h = s / 2;
v = [-1 -1 -1; 1 -1 -1; 1 1 -1; -1 1 -1; -1 -1 1; 1 -1 1; 1 1 1; -1 1 1] * h + c;
f = [1 2 3 4; 2 6 7 3; 6 5 8 7; 5 1 4 8; 1 5 6 2; 4 3 7 8];
patch(ax, 'Vertices', v, 'Faces', f, ...
      'FaceColor', [1.0 0.45 0.1], 'FaceAlpha', 0.92, ...
      'EdgeColor', [0.25 0.25 0.25], 'LineWidth', 1.2);
end

% =========================================================================
function h = drawDrone(ax, pos, yaw)
F = [cos(yaw) sin(yaw) 0];
R = [sin(yaw) -cos(yaw) 0];
U = [0 0 1];
h = [];
b   = 0.46;      % body edge [m]
bh  = 0.16;      % body height
arm = 0.55;      % arm reach from center
rot = 0.17;      % rotor disc radius
c = pos;
bb = b / 2; bhh = bh / 2;
vl = [-bb -bb -bhh; bb -bb -bhh; bb bb -bhh; -bb bb -bhh; ...
      -bb -bb bhh;  bb -bb bhh;  bb bb bhh;  -bb bb bhh];
V = vl(:, 1) .* F + vl(:, 2) .* R + vl(:, 3) .* U + c;
fl = [1 2 3 4; 2 6 7 3; 6 5 8 7; 5 1 4 8; 1 5 6 2; 4 3 7 8];
h(end+1) = patch(ax, 'Vertices', V, 'Faces', fl, ...
                 'FaceColor', [0.78 0.8 0.84], 'EdgeColor', [0.2 0.2 0.25]);
fn = c + F * (b / 2);
tip = c + F * (b / 2 + 0.20);
vn = [fn + R * b*0.35 + U * 0.0; fn - R * b*0.35 + U * 0.0; ...
      fn + U * b*0.35 + R * 0.0; fn - U * b*0.35 + R * 0.0; tip];
fnl = [1 2 5; 2 3 5; 3 4 5; 4 1 5];
h(end+1) = patch(ax, 'Vertices', vn, 'Faces', fnl, ...
                 'FaceColor', [0.95 0.2 0.15], 'EdgeColor', 'none');
for sx = [-1 1]
    for sy = [-1 1]
        hub = c + sx * arm * F + sy * arm * R + U * (bh / 2);
        root = c + sx * (b/2) * F + sy * (b/2) * R + U * (bh / 2);
        h(end+1) = plot3(ax, [root(1) hub(1)], [root(2) hub(2)], [root(3) hub(3)], ...
                         '-', 'Color', [0.35 0.37 0.42], 'LineWidth', 1.6);
        th = linspace(0, 2 * pi, 24);
        dc = repmat(hub, numel(th), 1) + (rot * cos(th(:))) * F + (rot * sin(th(:))) * R;
        h(end+1) = patch(ax, 'XData', dc(:, 1), 'YData', dc(:, 2), 'ZData', dc(:, 3), ...
                         'FaceColor', [0.75 0.78 0.8], 'FaceAlpha', 0.75, ...
                         'EdgeColor', [0.3 0.3 0.35]);
    end
end
end

% =========================================================================
function setDroneAndCams(axesAll, panels, state, cam_dist, t)
pos = state(1:3);
yaw = state(4);
F = [cos(yaw) sin(yaw) 0];
L = [-sin(yaw) cos(yaw) 0];
R = [sin(yaw) -cos(yaw) 0];
U = [0 0 1];
cams = struct( ...
    'FRONT', struct('at', pos + F * cam_dist,  'tg', pos), ...
    'REAR',  struct('at', pos - F * cam_dist,  'tg', pos), ...
    'LEFT',  struct('at', pos - L * cam_dist,  'tg', pos), ...
    'RIGHT', struct('at', pos + L * cam_dist,  'tg', pos));
for k = 1:4
    ax = axesAll(k);
    name = panels{k};
    kids = findobj(ax, '-regexp', 'Tag', '^drone_');
    if ~isempty(kids)
        delete(kids);
    end
    dh = drawDrone(ax, pos, yaw);
    set(dh, 'Tag', 'drone_gfx');
    campos(ax, cams.(name).at);
    camtarget(ax, cams.(name).tg);
    camup(ax, U);
    camva(ax, 55);
    title(ax, sprintf('%s  |  t = %.2f s', name, t), ...
          'Color', 'w', 'FontWeight', 'bold', 'FontSize', 10);
end
end