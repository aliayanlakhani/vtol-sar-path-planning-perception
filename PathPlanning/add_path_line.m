function n = add_path_line(scenePath, P, tag, rgb, radius, segLen, opacity)
%ADD_PATH_LINE Draw a continuous 3D line in Mechanics Explorer as a chain of
% thin, world-fixed cylinders.
%
%   n = add_path_line(scenePath, P, tag, rgb, radius, segLen, opacity)
%
%   scenePath : subsystem that has a world-frame Connection Port named 'B'
%   P         : N x 3 points [m]
%   tag       : unique name prefix for the blocks (e.g. 'Planned', 'Flown')
%   rgb       : 1 x 3 colour
%   radius    : tube radius [m]          (default 0.06)
%   segLen    : resampling step [m]      (default 0.5)
%   opacity   : 0..1                     (default 1)
%   n         : number of segments drawn

if nargin < 5 || isempty(radius), radius = 0.06; end
if nargin < 6 || isempty(segLen), segLen = 0.5; end
if nargin < 7 || isempty(opacity), opacity = 1; end

% resample by arc length so the tube is smooth and evenly segmented
P = P(:, 1:3);
keep = [true; sqrt(sum(diff(P, 1, 1).^2, 2)) > 1e-6];
P = P(keep, :);
L = [0; cumsum(sqrt(sum(diff(P, 1, 1).^2, 2)))];
if L(end) < 1e-3, n = 0; return; end

% Cap maximum segments to ~120 to keep Simscape Multibody lightweight and responsive
maxSegs = 120;
if L(end) / segLen > maxSegs
    segLen = L(end) / maxSegs;
end

sq = unique([0:segLen:L(end), L(end)]);
Q = interp1(L, P, sq, 'linear');

inPH   = get_param([scenePath '/B'], 'PortHandles');
inConn = [inPH.LConn, inPH.RConn];

n = 0;
for k = 1:size(Q, 1) - 1
    a = Q(k, :); b = Q(k + 1, :);
    d = b - a; len = norm(d);
    if len < 1e-6, continue; end
    z = d / len;                                   % cylinder axis = local Z
    ref = [0 0 1]; if abs(dot(ref, z)) > 0.9, ref = [1 0 0]; end
    x = cross(ref, z); x = x / norm(x);
    y = cross(z, x);
    Rm = [x(:) y(:) z(:)];                         % columns = follower axes in world
    n = n + 1;
    cy = sprintf('%s/%s_seg%d', scenePath, tag, n);
    rt = sprintf('%s/%s_rt%d',  scenePath, tag, n);
    add_block('sm_lib/Frames and Transforms/Rigid Transform', rt, ...
        'RotationMethod', 'RotationMatrix', ...
        'RotationMatrix', mat2str(Rm, 8), ...
        'TranslationMethod', 'Cartesian', ...
        'TranslationCartesianOffset', mat2str((a + b) / 2, 8), ...
        'TranslationCartesianOffsetUnits', 'm');
    add_block('sm_lib/Body Elements/Cylindrical Solid', cy, ...
        'CylinderRadius', sprintf('%.6g', radius), 'CylinderRadiusUnits', 'm', ...
        'CylinderLength', sprintf('%.6g', len + radius), 'CylinderLengthUnits', 'm', ...
        'GraphicDiffuseColor', mat2str(rgb, 4), ...
        'GraphicOpacity', sprintf('%.3g', opacity));
    rtPH = get_param(rt, 'PortHandles');
    cyPH = get_param(cy, 'PortHandles');
    add_line(scenePath, inConn(1), rtPH.LConn(1));
    add_line(scenePath, rtPH.RConn(1), cyPH.RConn(1));
end
end