function d = oc_static_distance(W, p, withGround)
%OC_STATIC_DISTANCE Exact distance from points p [N x 3] to the nearest
% static obstacle surface (boxes, cylinders and the ground). Negative inside.
if nargin < 3, withGround = true; end
N = size(p, 1);
if withGround, d = p(:, 3); else, d = inf(N, 1); end   % ground
for k = 1:numel(W.static)
    s = W.static(k);
    if strcmp(s.type, 'box')
        hx = s.size(1)/2; hy = s.size(2)/2; hz = s.h/2;
        q = abs(p - [s.c, hz]) - [hx hy hz];
        dk = sqrt(sum(max(q, 0).^2, 2)) + min(max(q, [], 2), 0);
    else
        rxy = sqrt(sum((p(:, 1:2) - s.c).^2, 2)) - s.r;
        rz = abs(p(:, 3) - s.h/2) - s.h/2;
        q = [rxy, rz];
        dk = sqrt(sum(max(q, 0).^2, 2)) + min(max(q, [], 2), 0);
    end
    d = min(d, dk);
end
d = reshape(d, N, 1);
end