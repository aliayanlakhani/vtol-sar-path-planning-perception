function M = oc_map_init(C, W)
%OC_MAP_INIT Occupancy map used by the planner.
% The map starts EMPTY: the drone only knows what its sensors have seen
% (unknown space is treated as free and corrected as soon as it is seen),
% exactly as on the real drone. For the sensor model the cells of every
% static obstacle (inflated by C.plan.inflate) are precomputed here.
res = C.plan.res;
M.res = res;
M.origin = [C.world.xlim(1), C.world.ylim(1), 0];
M.n = ceil([diff(C.world.xlim), diff(C.world.ylim), C.plan.zmax] / res) + 1;
M.known = false(M.n);            % inflated occupancy known to the planner (incl. ground / ceiling)
M.knownObs = false(M.n);         % same, obstacles only (for the clearance-based speed limit)
M.seenRaw = false(M.n);          % raw (non-inflated) occupied cells seen
[gx, gy, gz] = ndgrid(0:M.n(1)-1, 0:M.n(2)-1, 0:M.n(3)-1);
Pc = [gx(:), gy(:), gz(:)] * res + M.origin;   % cell centres
infl = C.plan.inflate;
M.obsCells = cell(numel(W.static), 1);
M.obsRaw   = cell(numel(W.static), 1);
for k = 1:numel(W.static)
    s = W.static(k);
    if strcmp(s.type, 'box')
        lo = [s.c - s.size/2, 0]; hi = [s.c + s.size/2, s.h];
    else
        lo = [s.c - s.r, 0]; hi = [s.c + s.r, s.h];
    end
    cand = find(all(Pc >= lo - infl - res, 2) & all(Pc <= hi + infl + res, 2));
    dk = obstacleOnly(s, Pc(cand, :));                 % signed distance to this obstacle

    M.obsCells{k} = cand(dk <= infl);
    M.obsRaw{k}   = cand(dk <= 0);
end
% ground / ceiling are always known (altimeter + airspace limits)
zc = (0:M.n(3)-1) * res;
M.known(:, :, zc < C.plan.zmin) = true;
M.known(:, :, zc > C.plan.zmax) = true;
M.Pc = Pc;
end

function d = obstacleOnly(s, p)
if strcmp(s.type, 'box')
    hz = s.h/2;
    q = abs(p - [s.c, hz]) - [s.size/2, hz];
else
    q = [sqrt(sum((p(:,1:2) - s.c).^2, 2)) - s.r, abs(p(:,3) - s.h/2) - s.h/2];
end
d = sqrt(sum(max(q, 0).^2, 2)) + min(max(q, [], 2), 0);
end