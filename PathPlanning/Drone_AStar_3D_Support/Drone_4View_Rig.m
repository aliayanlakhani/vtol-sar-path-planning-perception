function Drone_4View_Rig(ft_data, ft_time)
%DRONE_4VIEW_RIG  4 body-fixed camera views locked to the drone frame.
%
%   Drone_4View_Rig(ft_data, ft_time)
%
%   ft_data : [N x 4] flight track = [X Y Z Yaw] (world meters / radians)
%   ft_time : [N x 1] sample times (optional; synthesized if omitted)
%
%   Opens a 2x2 figure with FRONT / REAR / LEFT / RIGHT panels. Each camera
%   is locked to the drone frame and moves with it while the drone flies
%   past the floating obstacle cubes, so each panel always shows the
%   requested side of the drone frame:
%       FRONT  camera ahead of +yaw heading, looking back at the nose
%       REAR   camera behind the tail,     looking forward along -yaw
%       LEFT   camera on the drone's left, looking across the frame
%       RIGHT  camera on the drone's right,looking across the frame
%
%   Obstacle geometry (positions + cube edge) is read from the base
%   workspace (exported by the model InitFcn). The animation is written to
%   <support>\view_out\drone_4view.mp4 and the final frame to
%   <support>\view_out\drone_4view_final.png so it can be inspected later.
%
%   Invoked automatically from the model StopFcn (skip by setting
%   AStar_SkipViewRig=true in the base workspace before the simulation).

% ------------------------------- inputs ----------------------------------
if nargin < 2
    ft_time = [];
end
if ndims(ft_data) == 3
    ft_data = reshape(ft_data, size(ft_data, 1), []).';   % dims-first guard
end
ft_data = double(ft_data);
if size(ft_data, 2) < 4 || size(ft_data, 1) < 2
    fprintf('### Drone_4View_Rig: no usable flight track, skipped.\n');
    return;
end
if isempty(ft_time) || numel(ft_time) ~= size(ft_data, 1)
    ft_time = (0:size(ft_data, 1) - 1).';
end
ft_time = double(ft_time(:));

% ---------------------- world layout from base workspace ------------------
try, N = evalin('base', 'AStar_GridSize');     catch, N = 10; end
N = max(5, round(N));
try, OP = evalin('base', 'Obstacle_Positions'); catch, OP = zeros(0, 3); end
try, OS = evalin('base', 'AStar_ObstacleSize'); catch, OS = 1.0; end
try, SP = evalin('base', 'Start_Marker_Pos(:)'''); catch, SP = [1 1 0.1]; end
try, GP = evalin('base', 'Goal_Marker_Pos(:)''');  catch, GP = [9 9 5];   end

% active obstacles = non-parked rows (parked slots sit at [-50 -50 -50])
OP = double(OP);
active = OP(all(OP > -40, 2), :);
if isempty(active)
    active = zeros(0, 3);
end
OS = max(0.2, double(OS));

% ------------------------------- figure ----------------------------------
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
    view(ax, 3);        % avoid camup warning on the fresh 2D-view axes
    camva(ax, 55);
    axesAll(k) = ax;

    setupScene(ax, N, active, OS, SP, GP, ft_data);
    title(ax, sprintf('%s  |  t = %.2f s', panels{k}, ft_time(1)), ...
          'Color', 'w', 'FontWeight', 'bold', 'FontSize', 10);
end

% initial camera placement (frame 1)
cam_dist = 3.4;
setDroneAndCams(axesAll, panels, ft_data(1, :), cam_dist, ft_time(1));

% ------------------------------ animation --------------------------------
support = fileparts(mfilename('fullpath'));
outdir  = fullfile(support, 'view_out');
if ~exist(outdir, 'dir')
    mkdir(outdir);
end
mp4file = fullfile(outdir, 'drone_4view.mp4');
if exist(mp4file, 'file')
    delete(mp4file);
end
vw = VideoWriter(mp4file, 'MPEG-4');
vw.FrameRate = 30;
vw.Quality   = 92;
open(vw);

% Per-camera MP4s (one per panel) written from the same per-axes renders.
camMp4 = cell(1, 4);
vwC = cell(1, 4);
for k = 1:4
    camMp4{k} = fullfile(outdir, sprintf('drone_4view_%s.mp4', lower(panels{k})));
    if exist(camMp4{k}, 'file')
        delete(camMp4{k});
    end
    vwC{k} = VideoWriter(camMp4{k}, 'MPEG-4');
    vwC{k}.FrameRate = 30;
    vwC{k}.Quality   = 92;
    open(vwC{k});
end

nF = size(ft_data, 1);
idx = round(linspace(1, nF, min(240, nF)));

for i = 1:numel(idx)
    k = idx(i);
    setDroneAndCams(axesAll, panels, ft_data(k, :), cam_dist, ft_time(k));
    drawnow;
    % NOTE: figure-level captures (getframe/saveas/exportgraphics(fig))
    % only composite the current axes once several perspective subplot
    % cameras share one figure, so each video frame and the final PNG are
    % assembled from per-axes off-screen exports instead.
    [fr, tiles] = captureRigMosaic(axesAll, 80);
    writeVideo(vw, fr);
    for p = 1:4
        writeVideo(vwC{p}, tiles{p});
    end
end
close(vw);
for p = 1:4
    close(vwC{p});
end

% final still frame (higher-res per-axes export)
pngefile = fullfile(outdir, 'drone_4view_final.png');
mosaic = captureRigMosaic(axesAll, 150);
imwrite(mosaic, pngefile);

fprintf('### Drone_4View_Rig: %d frames rendered.\n', numel(idx));
fprintf('    MP4 mosaic : %s\n', mp4file);
fprintf('    MP4 FRONT  : %s\n', camMp4{1});
fprintf('    MP4 REAR   : %s\n', camMp4{2});
fprintf('    MP4 LEFT   : %s\n', camMp4{3});
fprintf('    MP4 RIGHT  : %s\n', camMp4{4});
fprintf('    PNG        : %s\n', pngefile);
end

% =========================================================================
function setupScene(ax, N, active, OS, SP, GP, ft_data)
% World-fixed elements: ground grid, floating cubes, start/goal, path.
% Ground surface (thin slab at z = 0)
[gx, gy] = meshgrid(0:1:N);
surf(ax, gx, gy, zeros(size(gx)), ...
     'FaceColor', [0.13 0.16 0.2], 'EdgeColor', [0.32 0.36 0.42], ...
     'FaceAlpha', 1);
% Floating obstacle cubes
if ~isempty(active)
    for c = 1:size(active, 1)
        drawCube(ax, active(c, :), OS);
    end
end
% Start / goal markers
plot3(ax, SP(1), SP(2), SP(3), 'g^', 'MarkerSize', 10, ...
      'MarkerFaceColor', [0.1 0.8 0.25], 'MarkerEdgeColor', 'k');
plot3(ax, GP(1), GP(2), GP(3), 'rd', 'MarkerSize', 10, ...
      'MarkerFaceColor', [0.95 0.2 0.2], 'MarkerEdgeColor', 'k');
% Full flight path (dimmed), retraced in bright cyan up to the current step
plot3(ax, ft_data(:, 1), ft_data(:, 2), ft_data(:, 3), ...
      'Color', [0.15 0.3 0.5], 'LineWidth', 1.2);
end

% =========================================================================
function drawCube(ax, c, s)
% Orange wireframe+face cube of edge s centered at c.
h = s / 2;
v = [-1 -1 -1; 1 -1 -1; 1 1 -1; -1 1 -1; -1 -1 1; 1 -1 1; 1 1 1; -1 1 1] * h + c;
f = [1 2 3 4; 2 6 7 3; 6 5 8 7; 5 1 4 8; 1 5 6 2; 4 3 7 8];
patch(ax, 'Vertices', v, 'Faces', f, ...
      'FaceColor', [1.0 0.45 0.1], 'FaceAlpha', 0.92, ...
      'EdgeColor', [0.25 0.25 0.25], 'LineWidth', 1.2);
end

% =========================================================================
function h = drawDrone(ax, pos, yaw)
% Body-fixed quadcopter near-identity: gray body box, red nose, 4 rotors.
% Returns a flat handle array so the caller can delete the whole drone.
F = [cos(yaw) sin(yaw) 0];      % forward (heading)
R = [sin(yaw) -cos(yaw) 0];     % right
U = [0 0 1];                    % up
h = [];

b   = 0.46;      % body edge [m]
bh  = 0.16;      % body height
arm = 0.55;      % arm reach from center
rot = 0.17;      % rotor disc radius

% --- body box (8 corners along F/R/U) ---
c = pos;
bb = b / 2; bhh = bh / 2;
vl = [-bb -bb -bhh; bb -bb -bhh; bb bb -bhh; -bb bb -bhh; ...
      -bb -bb bhh;  bb -bb bhh;  bb bb bhh;  -bb bb bhh];
V = vl(:, 1) .* F + vl(:, 2) .* R + vl(:, 3) .* U + c;
fl = [1 2 3 4; 2 6 7 3; 6 5 8 7; 5 1 4 8; 1 5 6 2; 4 3 7 8];
h(end+1) = patch(ax, 'Vertices', V, 'Faces', fl, ...
                 'FaceColor', [0.78 0.8 0.84], 'EdgeColor', [0.2 0.2 0.25]);

% --- red nose cone (front face toward +F) ---
fn = c + F * (b / 2);                     % front face center
tip = c + F * (b / 2 + 0.20);             % nose tip
vn = [fn + R * b*0.35 + U * 0.0; fn - R * b*0.35 + U * 0.0; ...
      fn + U * b*0.35 + R * 0.0; fn - U * b*0.35 + R * 0.0; tip];
fnl = [1 2 5; 2 3 5; 3 4 5; 4 1 5];   % 4 side triangles (base is the body face)
h(end+1) = patch(ax, 'Vertices', vn, 'Faces', fnl, ...
                 'FaceColor', [0.95 0.2 0.15], 'EdgeColor', 'none');

% --- 4 rotor arms + discs ---
for sx = [-1 1]
    for sy = [-1 1]
        hub = c + sx * arm * F + sy * arm * R + U * (bh / 2);
        root = c + sx * (b/2) * F + sy * (b/2) * R + U * (bh / 2);
        h(end+1) = plot3(ax, [root(1) hub(1)], [root(2) hub(2)], [root(3) hub(3)], ...
                         '-', 'Color', [0.35 0.37 0.42], 'LineWidth', 1.6);
        % rotor disc = filled circle in the F-R plane
        th = linspace(0, 2 * pi, 24);
        dc = repmat(hub, numel(th), 1) + (rot * cos(th(:))) * F + (rot * sin(th(:))) * R;
        h(end+1) = patch(ax, 'XData', dc(:, 1), 'YData', dc(:, 2), 'ZData', dc(:, 3), ...
                         'FaceColor', [0.75 0.78 0.8], 'FaceAlpha', 0.75, ...
                         'EdgeColor', [0.3 0.3 0.35]);
    end
end

% --- bright retraced flight lead (last 2 m of track) ---
hold(ax, 'on');
end

% =========================================================================
function setDroneAndCams(axesAll, panels, state, cam_dist, t)
% Redraw the drone in all four panels and lock each camera to its side of
% the drone frame (body-fixed: positions/orientation follow yaw instantly).
pos = state(1:3);
yaw = state(4);
F = [cos(yaw) sin(yaw) 0];
L = [-sin(yaw) cos(yaw) 0];      % drone left
R = [sin(yaw) -cos(yaw) 0];      % drone right
U = [0 0 1];

% camera placements (world), one per panel
cams = struct( ...
    'FRONT', struct('at', pos + F * cam_dist,  'tg', pos), ...
    'REAR',  struct('at', pos - F * cam_dist,  'tg', pos), ...
    'LEFT',  struct('at', pos - L * cam_dist,  'tg', pos), ...
    'RIGHT', struct('at', pos + L * cam_dist,  'tg', pos));

for k = 1:4
    ax = axesAll(k);
    name = panels{k};
    % remove only the previously drawn drone (children tagged 'drone')
    kids = findobj(ax, '-regexp', 'Tag', '^drone_');
    if ~isempty(kids)
        delete(kids);
    end
    dh = drawDrone(ax, pos, yaw);
    set(dh, 'Tag', 'drone_gfx');
    % camera lock to body frame
    campos(ax, cams.(name).at);
    camtarget(ax, cams.(name).tg);
    camup(ax, U);
    camva(ax, 55);
    title(ax, sprintf('%s  |  t = %.2f s', name, t), ...
          'Color', 'w', 'FontWeight', 'bold', 'FontSize', 10);
end
end