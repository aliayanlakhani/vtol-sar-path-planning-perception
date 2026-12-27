function W = oc_create_world(C, seed)
%OC_CREATE_WORLD Dynamic 3D world: buildings (boxes), mountains / towers
% (cylinders), drifting hot-air balloons and fast-flying birds.
%
%   W = oc_create_world(C)          random world ('shuffle')
%   W = oc_create_world(C, seed)    repeatable world
%
% W.static(k) : .type 'box' | 'cyl', .c centre of footprint [x y], .size
%               [lx ly] (box) or .r (cyl), .h height, .name
% W.dyn(i)    : .type 'balloon' | 'bird', .r radius, .t time grid,
%               .P [N x 3] positions, .V [N x 3] velocities (ground truth)

if nargin < 2 || isempty(seed), seed = 'shuffle'; end
rng(seed);
start = C.drone.p0; goal = C.world.goal;
keepOut = @(xy) min(norm(xy - start(1:2)), norm(xy - goal(1:2))) < 22;

% ---------- static obstacles: buildings + mountains / towers -------------
S = struct('type', {}, 'c', {}, 'size', {}, 'r', {}, 'h', {}, 'name', {});
xr = C.world.cityX; yr = C.world.ylim + [8 -8];      % city block
tries = 0;
while numel(S) < C.world.nBuildings && tries < 500
    tries = tries + 1;
    c = [xr(1) + rand*diff(xr), yr(1) + rand*diff(yr)];
    sz = [10 + 14*rand, 10 + 14*rand];
    if keepOut(c) || overlaps(S, c, max(sz)/2 + 4), continue; end
    S(end+1) = struct('type', 'box', 'c', c, 'size', sz, 'r', [], ...
        'h', 18 + 30*rand, 'name', sprintf('building%d', numel(S)+1)); %#ok<AGROW>
end
tries = 0; nT = 0; xr = C.world.mountainX;          % open country with mountains
while nT < C.world.nTowers && tries < 500
    tries = tries + 1;
    c = [xr(1) + rand*diff(xr), yr(1) + rand*diff(yr)];
    r = 8 + 8*rand;
    if keepOut(c) || overlaps(S, c, r + 4), continue; end
    nT = nT + 1;
    S(end+1) = struct('type', 'cyl', 'c', c, 'size', [], 'r', r, ...
        'h', 25 + 25*rand, 'name', sprintf('mountain%d', nT)); %#ok<AGROW>
end
W.static = S;

% ---------- moving obstacles (ground-truth trajectories) -----------------
dt = 0.05; t = (0:dt:C.sim.Tmax + 60)';
D = struct('type', {}, 'r', {}, 't', {}, 'P', {}, 'V', {}, 'name', {});
dirSG = (goal(1:2) - start(1:2)) / norm(goal(1:2) - start(1:2));
nrm = [-dirSG(2) dirSG(1)];
for i = 1:C.world.nBalloons
    % balloons hover near the direct route and drift with the wind
    s = C.world.mountainX(1) + diff(C.world.mountainX) * (i - 0.5) / C.world.nBalloons + 10*randn;
    p0 = [start(1:2) + s*dirSG + (12*randn)*nrm, 8 + 14*rand];
    wind = [0.4 + 0.8*rand, (rand - 0.5)*1.2];
    A = 1.5 + 1.5*rand; Tb = 15 + 10*rand; ph = 2*pi*rand;
    P = [p0(1) + wind(1)*t, p0(2) + wind(2)*t, p0(3) + A*sin(2*pi*t/Tb + ph)];
    D(end+1) = mk('balloon', 3.0, t, P, sprintf('balloon%d', i)); %#ok<AGROW>
end
for i = 1:C.world.nBirds
    % birds cross the direct route at 6..12 m/s with weaving headings
    s = 30 + (norm(goal(1:2) - start(1:2)) - 60)*rand;
    cross = start(1:2) + s*dirSG;                       % crossing point on the direct route
    spd = 6 + 6*rand;
    tc = s / 10 + 3*randn;                              % rough arrival time of the drone there
    hdg = atan2(nrm(2), nrm(1)) + pi*(rand > 0.5) + 0.4*randn;
    z = 6 + 18*rand;
    P = zeros(numel(t), 3); h = hdg;
    p = [cross - min(spd*tc, 45)*[cos(h) sin(h)], z];
    p(1) = min(max(p(1), C.world.xlim(1) + 1), C.world.xlim(2) - 1);
    p(2) = min(max(p(2), C.world.ylim(1) + 1), C.world.ylim(2) - 1);
    wA = 0.25 + 0.3*rand; wW = 2*pi/(6 + 6*rand);
    for k = 1:numel(t)
        P(k, :) = p;
        hk = h + wA*sin(wW*t(k));
        p = p + dt*[spd*cos(hk), spd*sin(hk), 0.8*sin(0.7*t(k) + i)];
        % stay inside the airspace (birds turn back at the borders)
        if p(1) < C.world.xlim(1) || p(1) > C.world.xlim(2)
            h = pi - h; wA = -wA; p(1) = min(max(p(1), C.world.xlim(1)), C.world.xlim(2));
        end
        if p(2) < C.world.ylim(1) || p(2) > C.world.ylim(2)
            h = -h; wA = -wA; p(2) = min(max(p(2), C.world.ylim(1)), C.world.ylim(2));
        end
        p(3) = min(max(p(3), 4), 30);
    end
    D(end+1) = mk('bird', 0.8, t, P, sprintf('bird%d', i)); %#ok<AGROW>
end
W.dyn = D;
W.start = start; W.goal = goal;
W.bounds = [C.world.xlim; C.world.ylim; C.world.zlim];
end

function d = mk(type, r, t, P, name)
V = [gradient(P(:,1), t), gradient(P(:,2), t), gradient(P(:,3), t)];
d = struct('type', type, 'r', r, 't', t, 'P', P, 'V', V, 'name', name);
end

function tf = overlaps(S, c, r)
tf = false;
for k = 1:numel(S)
    if strcmp(S(k).type, 'box'), rk = max(S(k).size)/2; else, rk = S(k).r; end
    if norm(S(k).c - c) < rk + r, tf = true; return; end
end
end