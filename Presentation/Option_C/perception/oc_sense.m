function [M, det, newStatic] = oc_sense(C, W, M, p, heading, t)
%OC_SENSE Sensor model of the real drone (front RGB-D camera + AI detector,
% 360 deg proximity sensor).
%
%   Static obstacles: cells inside the camera frustum (range / FOV) or the
%   proximity radius are added to the planner map (mapping).
%   Moving obstacles: the AI detector returns a noisy 3D position, a class
%   label and a confidence for each object it sees (probability pd); the
%   proximity sensor returns close objects without a class.
%
%   det : struct array .p (measured position) .cls ('balloon'|'bird'|
%         'unknown') .conf .r (size estimate) .sensor ('cam'|'prox')
%   newStatic : true if previously unknown occupied cells were found
%   (simplification: no occlusion between obstacles)
cam = C.sens.cam; pr = C.sens.prox;
fwd = [cos(heading) sin(heading) 0];
inView = @(q) viewTest(q, p, fwd, cam);

% ---------- static mapping ----------------------------------------------
newStatic = false;
for k = 1:numel(W.static)
    s = W.static(k);
    if strcmp(s.type, 'box'), rk = norm(s.size)/2; else, rk = s.r; end
    if norm(s.c - p(1:2)) - rk > cam.range, continue; end
    idx = M.obsCells{k};
    if all(M.known(idx)), continue; end
    q = M.Pc(idx, :);
    dist = sqrt(sum((q - p).^2, 2));
    vis = (dist <= pr.range) | (dist <= cam.range & inView(q));
    if any(vis)
        nv = idx(vis & ~M.known(idx));
        if ~isempty(nv)
            % mark the whole visible face region and its inflation
            M.known(idx(vis)) = true; M.knownObs(idx(vis)) = true;
            newStatic = true;
        end
        rawIdx = M.obsRaw{k};
        M.seenRaw(rawIdx(ismember(rawIdx, idx(vis)))) = true;
    end
end

% ---------- moving obstacle detection -----------------------------------
[Pd, ~, Rd] = oc_dyn_state(W, t);
det = struct('p', {}, 'cls', {}, 'conf', {}, 'r', {}, 'sensor', {});
for i = 1:size(Pd, 1)
    q = Pd(i, :); dist = norm(q - p);
    if dist <= cam.range && inView(q) && rand < cam.pd
        sig = cam.sigma0 + cam.sigmaK*dist;
        det(end+1) = struct('p', q + sig*randn(1, 3), 'cls', W.dyn(i).type, ...
            'conf', min(0.99, 0.75 + 0.25*rand - dist/400), ...
            'r', Rd(i)*(1 + 0.1*randn), 'sensor', 'cam'); %#ok<AGROW>
    elseif dist <= pr.range
        det(end+1) = struct('p', q + pr.sigma*randn(1, 3), 'cls', 'unknown', ...
            'conf', 0.5, 'r', max(Rd(i), 1.0), 'sensor', 'prox'); %#ok<AGROW>
    end
end
end

function v = viewTest(q, p, fwd, cam)
d = q - p; n = sqrt(sum(d.^2, 2)) + 1e-9;
az = atan2d(d(:,2), d(:,1)) - atan2d(fwd(2), fwd(1));
az = mod(az + 180, 360) - 180;
el = asind(d(:,3) ./ n);
v = abs(az) <= cam.hfov/2 & abs(el) <= cam.vfov/2;
end