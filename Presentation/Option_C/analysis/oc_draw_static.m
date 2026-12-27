function oc_draw_static(ax, W, alpha)
%OC_DRAW_STATIC Draw buildings (boxes) and mountains / towers (cylinders).
if nargin < 3, alpha = 0.55; end
fac = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
for k = 1:numel(W.static)
    s = W.static(k);
    if strcmp(s.type, 'box')
        lo = [s.c - s.size/2, 0]; hi = [s.c + s.size/2, s.h];
        V = [lo(1) lo(2) lo(3); hi(1) lo(2) lo(3); hi(1) hi(2) lo(3); lo(1) hi(2) lo(3); ...
             lo(1) lo(2) hi(3); hi(1) lo(2) hi(3); hi(1) hi(2) hi(3); lo(1) hi(2) hi(3)];
        patch('Parent', ax, 'Vertices', V, 'Faces', fac, 'FaceColor', [0.55 0.58 0.65], ...
            'FaceAlpha', alpha, 'EdgeColor', [0.3 0.32 0.38]);
    else
        [X, Y, Z] = cylinder(s.r, 32);
        surf(ax, X + s.c(1), Y + s.c(2), Z*s.h, 'FaceColor', [0.45 0.38 0.28], ...
            'FaceAlpha', alpha, 'EdgeColor', 'none');
        th = linspace(0, 2*pi, 33);
        patch('Parent', ax, 'XData', s.c(1) + s.r*cos(th), 'YData', s.c(2) + s.r*sin(th), ...
            'ZData', s.h*ones(size(th)), 'FaceColor', [0.45 0.38 0.28], 'FaceAlpha', alpha, 'EdgeColor', 'none');
    end
end
end