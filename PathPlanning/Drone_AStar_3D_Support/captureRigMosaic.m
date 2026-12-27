function [mosaic, tiles] = captureRigMosaic(axesAll_or_fig, varargin)
%CAPTURERIGMOSAIC  Composite a 2x2 mosaic from per-axes off-screen renders.
%
%   mosaic = captureRigMosaic(axesAll, res)
%   mosaic = captureRigMosaic(fig, res)
%   mosaic = captureRigMosaic(axesAll, res, tile)
%   [mosaic, tiles] = captureRigMosaic(axesAll, res)
%       tiles : [1 x 4] cell of uint8 RGB images, one per panel (NW, NE,
%               SW, SE = FRONT, REAR, LEFT, RIGHT), each sized [TH TW] on
%               the SAME fixed tile as the mosaic so every panel can be
%               streamed into its own per-camera VideoWriter without any
%               frame-size drift.
%
%   axesAll : [4 x 1] axes handles. Layout is determined from the subplot
%             grid positions (north-west panel is index 1, going row-wise
%             to index 4, exactly as subplot(2,2,k) fills them) -- the
%             caller must pass them in k=1..4 creation order.
%   fig     : figure handle; axes are discovered via findall and sorted by
%             (Column, Row) of their Position so index 1 = NW panel.
%   res     : exportgraphics Resolution for each per-axes export.
%             Default 100 (approx. screen scale). Lower = smaller/faster.
%   tile    : optional [TH TW] fixed per-panel tile size in pixels. Each
%             exported panel is center-cropped or padded onto this tile so
%             the final canvas has IDENTICAL dimensions on every call --
%             VideoWriter requires this. If omitted, the tile is derived
%             from the first call and latched in a persistent for the rest
%             of the MATLAB session (uniform across chunked renders).
%
%   Returns a uint8 RGB mosaic image ready for VideoWriter / imwrite.
%
%   WHY: MATLAB's figure-level renders (getframe(fig), saveas(fig),
%   print(fig), exportgraphics(fig)) only composite the CURRENT/LAST
%   redrawn axes once several perspective subplot cameras share one figure;
%   every other panel comes out blank. Exporting each axes individually via
%   exportgraphics(ax,...) forces a correct fresh off-screen render, so the
%   frame is assembled here from the four per-axes renders.

persistent LATCH_TILE;

if nargin == 0
    error('captureRigMosaic:noargs', 'At least one handle is required.');
end
h = axesAll_or_fig(1);
if isgraphics(h, 'figure')
    fig  = h;
    axs  = findall(fig, 'Type', 'axes');
    axs  = axs(~arrayfun(@(a) ~isempty(get(a, 'Tag')), axs));  % skip legends/colorbars
    pos  = cell2mat(get(axs, 'Position'));
    [~, ix] = sortrows([pos(:, 2) + pos(:, 4), pos(:, 1)]);    % row then col
    axs  = axs(ix);
    res  = 100;
    tile = [];
    if ~isempty(varargin), res = varargin{1}; end
    if numel(varargin) >= 2, tile = varargin{2}; end
else
    axs = axesAll_or_fig(:);
    res = 100;
    tile = [];
    if ~isempty(varargin), res = varargin{1}; end
    if numel(varargin) >= 2, tile = varargin{2}; end
end
if numel(axs) < 4
    error('captureRigMosaic:panels', 'Need exactly 4 axes, got %d.', numel(axs));
end

tp = fullfile(tempdir, 'rigmosaic');
if ~exist(tp, 'dir')
    mkdir(tp);
end

% -------- fixed tile size (pixels per panel) --------
if isempty(tile)
    if isempty(LATCH_TILE)
        p1 = fullfile(tp, 'p1.png');
        exportgraphics(axs(1), p1, 'Resolution', res);
        im1 = imread(p1);
        LATCH_TILE = [size(im1, 1), size(im1, 2)];
    end
    tile = LATCH_TILE;
end
TH = tile(1); TW = tile(2);
if TH < 1 || TW < 1
    error('captureRigMosaic:tile', 'Invalid tile size [%d %d].', TH, TW);
end

% axes background color used to pad panels that export smaller than the tile
axbg = [23 28 38];                                    % [0.09 0.11 0.15]*255

g = 12;                                        % gutter between panels
canvas = zeros(2 * TH + 3 * g, 2 * TW + 3 * g, 3, 'uint8');
canvas(:, :, 1) = axbg(1); canvas(:, :, 2) = axbg(2); canvas(:, :, 3) = axbg(3);

tiles = cell(1, 4);

for k = 1:4
    p = fullfile(tp, sprintf('p%d.png', k));
    exportgraphics(axs(k), p, 'Resolution', res);
    im = imread(p);
    [hh, ww, ~] = size(im);

    % center-crop or center-pad the export onto the fixed tile. The tile
    % aspect may differ slightly from a drifted export, so center both axes
    % to keep the camera content framed (no aspect distortion).
    if hh >= TH
        sy0 = floor((hh - TH) / 2) + 1;  sy1 = sy0 + TH - 1;  ty0 = 1;  nh = TH;
    else
        ty0 = floor((TH - hh) / 2) + 1;  sy0 = 1;             sy1 = hh;  nh = hh;
    end
    if ww >= TW
        sx0 = floor((ww - TW) / 2) + 1;  sx1 = sx0 + TW - 1;  tx0 = 1;  nw = TW;
    else
        tx0 = floor((TW - ww) / 2) + 1;  sx0 = 1;             sx1 = ww;  nw = ww;
    end
    tileimg = canvas(1:TH, 1:TW, :);                % bg pad template
    tileimg(ty0:ty0 + nh - 1, tx0:tx0 + nw - 1, :) = im(sy0:sy1, sx0:sx1, :);
    tiles{k} = tileimg;                             % per-panel tile

    rr = g + floor((k - 1) / 2) * (TH + g) + 1;   % row 1: panels 1,2; row 2: 3,4
    cc = g + mod(k - 1, 2) * (TW + g) + 1;
    canvas(rr:rr + TH - 1, cc:cc + TW - 1, :) = tileimg;
end

mosaic = canvas;
end