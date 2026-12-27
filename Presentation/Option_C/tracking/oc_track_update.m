function T = oc_track_update(C, T, det, t)
%OC_TRACK_UPDATE Multi-object tracker for moving obstacles.
% Constant-velocity Kalman filter per object (state [x y z vx vy vz]),
% gated nearest-neighbour association, track birth on unmatched
% detections, track deletion after C.trk.maxMiss s without detection.
% This is the same structure that runs on the companion computer behind the
% camera AI detector.
%
%   T : struct array .id .x(6x1) .P(6x6) .cls .conf .r .tLast .hits
if isempty(T), T = emptyTracks(); end
persistent nextId
if isempty(nextId), nextId = 1; end            % reset with: clear oc_track_update

% ---- predict all tracks to time t --------------------------------------
for k = 1:numel(T)
    dt = t - T(k).tPred;
    if dt > 0
        [F, Q] = cvModel(dt, C.trk.qAcc);
        T(k).x = F*T(k).x; T(k).P = F*T(k).P*F' + Q; T(k).tPred = t;
    end
end

% ---- associate (greedy nearest neighbour inside the gate) --------------
used = false(1, numel(det));
order = 1:numel(T);
for k = order
    best = inf; bj = 0;
    for j = 1:numel(det)
        if used(j), continue; end
        d = norm(det(j).p - T(k).x(1:3)');
        if d < best && d < C.trk.gate, best = d; bj = j; end
    end
    if bj > 0
        used(bj) = true;
        z = det(bj).p(:);
        if strcmp(det(bj).sensor, 'cam')
            sig = C.sens.cam.sigma0 + C.sens.cam.sigmaK*norm(z');
        else
            sig = C.sens.prox.sigma;
        end
        H = [eye(3) zeros(3)]; Rm = (max(sig, 0.1)^2)*eye(3);
        S = H*T(k).P*H' + Rm; K = T(k).P*H'/S;
        T(k).x = T(k).x + K*(z - H*T(k).x);
        T(k).P = (eye(6) - K*H)*T(k).P;
        T(k).tLast = t; T(k).hits = T(k).hits + 1;
        if ~strcmp(det(bj).cls, 'unknown')
            T(k).cls = det(bj).cls; T(k).conf = max(T(k).conf*0.8 + 0.2*det(bj).conf, det(bj).conf*0.5);
        end
        T(k).r = 0.8*T(k).r + 0.2*det(bj).r;
    end
end

% ---- delete stale tracks ------------------------------------------------
keep = arrayfun(@(x) t - x.tLast <= C.trk.maxMiss, T);
T = T(keep);

% ---- birth from unmatched detections -----------------------------------
for j = find(~used)
    x = [det(j).p(:); 0; 0; 0];
    P = diag([1 1 1 25 25 25]);
    T(end+1) = struct('id', nextId, 'x', x, 'P', P, 'cls', det(j).cls, ...
        'conf', det(j).conf, 'r', det(j).r, 'tLast', t, 'tPred', t, 'hits', 1); %#ok<AGROW>
    nextId = nextId + 1;
end
end

function T = emptyTracks()
T = struct('id', {}, 'x', {}, 'P', {}, 'cls', {}, 'conf', {}, 'r', {}, ...
    'tLast', {}, 'tPred', {}, 'hits', {});
end

function [F, Q] = cvModel(dt, q)
F = [eye(3) dt*eye(3); zeros(3) eye(3)];
G = [0.5*dt^2*eye(3); dt*eye(3)];
Q = (q^2)*(G*G');
end