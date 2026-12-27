function [pts, info] = oc_astar3d(C, M, O, ps, pg, t0, Vavg)
%OC_ASTAR3D Time-aware 3D A* on the occupancy grid.
%   Static obstacles : cells of the (inflated) map known to the drone.
%   Moving obstacles : a node is blocked if a predicted obstacle occupies it
%                      at the time the drone would arrive there
%                      (t = t0 + g / Vavg), i.e. the search plans in space
%                      AND time (it may pass behind a bird instead of
%                      detouring around its whole flight line).
%   Cost             : metric length, vertical motion weighted by
%                      C.plan.vertCost (climbing costs energy / regime
%                      changes), consistent Euclidean heuristic x heurW.
%   pts  : [K x 3] world points from ps to pg (cell centres in between)
%   info : .expanded .found .partial
n = M.n; res = M.res; org = M.origin;
toCell = @(p) min(max(round((p - org)/res) + 1, [1 1 1]), n);
toW    = @(c) (c - 1)*res + org;
cs = toCell(ps); cg = toCell(pg);
lin = @(c) c(:,1) + (c(:,2)-1)*n(1) + (c(:,3)-1)*n(1)*n(2);
NN = prod(n);
% If the drone is inside an inflation zone (an obstacle was mapped late,
% very close), first escape to the NEAREST free cell -- the search must not
% be allowed to run along the inside of the safety margin.
escape = [];
if M.known(lin(cs))
    [~, nearest] = bwdist(~M.known);
    fi = nearest(lin(cs));
    if fi > 0
        [ex, ey, ez] = ind2sub(n, double(fi));
        escape = ps; cs = [ex ey ez]; ps = toW(cs);
    end
end

[dx, dy, dz] = ndgrid(-1:1, -1:1, -1:1);
D = [dx(:) dy(:) dz(:)]; D(all(D == 0, 2), :) = [];
stepL = sqrt(sum((D*res).^2, 2) + ((C.plan.vertCost^2 - 1)*(D(:,3)*res).^2));

g = inf(NN, 1, 'single'); par = zeros(NN, 1, 'uint32'); closed = false(NN, 1);
occ = M.known(:);
si = lin(cs); gi = lin(cg);
occ(si) = false; occ(gi) = false;

hW = C.plan.heurW;
h = @(c) hW * res * sqrt(sum((c - cg).^2, 2));
% binary heap ------------------------------------------------------------
cap = 4096; hk = zeros(cap, 1); hv = zeros(cap, 1, 'uint32'); hn = 0;
g(si) = 0; push(h(cs), si);
best = si; bestH = h(cs); found = false; exp = 0;
while hn > 0 && exp < C.plan.maxExpand
    [~, u] = pop();
    if closed(u), continue; end
    closed(u) = true; exp = exp + 1;
    if u == gi, found = true; best = u; break; end
    [ix, iy, iz] = ind2sub(n, double(u)); cu = [ix iy iz];
    hu = h(cu); if hu < bestH, bestH = hu; best = u; end
    Cn = cu + D;
    ok = all(Cn >= 1, 2) & all(Cn <= n, 2);
    Cn = Cn(ok, :); sl = stepL(ok);
    li = lin(Cn);
    m = ~occ(li) & ~closed(li);
    Cn = Cn(m, :); sl = sl(m); li = li(m);
    if isempty(li), continue; end
    gn = double(g(u)) + sl;
    if ~isempty(O.p)                               % moving obstacles in time
        tq = gn / Vavg;                            % arrival time from now
        P = toW(Cn);
        blk = false(numel(li), 1);
        tq = tq(:); near = tq <= 25; tn = tq(near);
        if any(near)
            Pn = P(near, :);
            for j = 1:size(O.p, 1)
                q = O.p(j, :) + (t0 - O.t0 + tn) * O.v(j, :);
                rr = O.r0(j) + O.g*tn;
                blk(near) = blk(near) | sum((Pn - q).^2, 2) < rr.^2;
            end
        end
        gn = gn(~blk); li = li(~blk); Cn = Cn(~blk, :);
    end
    better = gn < double(g(li));
    li = li(better); gn = gn(better); Cn = Cn(better, :);
    for k = 1:numel(li)
        g(li(k)) = gn(k); par(li(k)) = u;
        push(gn(k) + h(Cn(k, :)), li(k));
    end
end

% reconstruct (to the goal, or to the node closest to the goal = partial)
path = best; u = best;
while u ~= si && par(u) ~= 0
    u = par(u); path(end+1) = u; %#ok<AGROW>
end
path = flipud(path(:));
[ix, iy, iz] = ind2sub(n, double(path));
pts = toW([ix iy iz]);
pts(1, :) = ps;
if found, pts(end, :) = pg; end
if ~isempty(escape), pts = [escape; pts]; end
info = struct('expanded', exp, 'found', found, 'partial', ~found, 'escape', ~isempty(escape));

    function push(key, val)
        hn = hn + 1;
        if hn > cap, cap = 2*cap; hk(cap) = 0; hv(cap) = 0; end
        hk(hn) = key; hv(hn) = val; i = hn;
        while i > 1
            p = floor(i/2);
            if hk(p) <= hk(i), break; end
            [hk(p), hk(i)] = deal(hk(i), hk(p)); [hv(p), hv(i)] = deal(hv(i), hv(p));
            i = p;
        end
    end
    function [key, val] = pop()
        key = hk(1); val = hv(1);
        hk(1) = hk(hn); hv(1) = hv(hn); hn = hn - 1; i = 1;
        while true
            l = 2*i; r = l + 1; s = i;
            if l <= hn && hk(l) < hk(s), s = l; end
            if r <= hn && hk(r) < hk(s), s = r; end
            if s == i, break; end
            [hk(s), hk(i)] = deal(hk(i), hk(s)); [hv(s), hv(i)] = deal(hv(i), hv(s));
            i = s;
        end
    end
end