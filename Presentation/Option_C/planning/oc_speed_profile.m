function [V, tt, regime] = oc_speed_profile(C, M, O, P, v0, vEnd)
%OC_SPEED_PROFILE Speed along the path inside the controller's envelope.
%   V <= Vmax, V <= sqrt(2 dMax (range - margin)) (cruise cap / sensor range)
%   V <= sqrt(g tan(bankMax) / kappa_h)         (bank limit in turns)
%   V <= yawRateMax / kappa_h                   (yaw-rate limit)
%   V <= climbMax / slope, sinkMax / slope      (vertical speed limits)
%   V <= Vmin + clearGain * clearance           (slow down near obstacles,
%                                                static map + moving tracks)
%   forward pass  : acceleration <= aMax from the current speed v0
%   backward pass : deceleration <= dMax to vEnd (0 = stop / hover at the
%                   end of the plan, so the drone can ALWAYS stop inside
%                   space it has already seen)
%   tt     : time along the path [s] from the plan start
%   regime : 1 hover (< 12 m/s), 2 transition (12..24), 3 full flight
N = size(P, 1); g = 9.81;
if N < 2, V = 0; tt = 0; regime = 1; return; end
ds = sqrt(sum(diff(P, 1, 1).^2, 2)); s = [0; cumsum(ds)];
% never faster than what can be stopped inside the sensed range (unknown space ahead)
Vsense = sqrt(2*C.drone.dMax*(C.sens.cam.range - C.plan.stopMargin));
Vl = min(C.drone.Vmax, Vsense)*ones(N, 1);
% horizontal curvature from the heading change over +-2 m
h = atan2(gradient(P(:,2)), gradient(P(:,1)));
h = unwrap(h); w = 4;
kap = abs(gradient(movmean(h, w))) ./ max(gradient(s), 1e-3);
kap(~isfinite(kap)) = 0;
Vl = min(Vl, sqrt(g*tand(C.drone.bankMax) ./ max(kap, 1e-6)));
Vl = min(Vl, deg2rad(C.drone.yawRateMax) ./ max(kap, 1e-6));
Vl = min(Vl, sqrt(C.drone.aLatMax ./ max(kap, 1e-6)));   % gentle turns (real tracking)
sl = gradient(P(:,3)) ./ max(gradient(s), 1e-3);
Vl(sl > 0) = min(Vl(sl > 0), C.drone.climbMax ./ sl(sl > 0));
Vl(sl < 0) = min(Vl(sl < 0), C.drone.sinkMax ./ -sl(sl < 0));
% clearance (distance from the inflated map boundary, in metres)
c = min(max(round((P - M.origin)/M.res) + 1, [1 1 1]), M.n);
li = c(:,1) + (c(:,2)-1)*M.n(1) + (c(:,3)-1)*M.n(1)*M.n(2);
Dm = bwdist(M.knownObs) * M.res;          % obstacles only (not ground / ceiling)
clr = Dm(li);
Vl = min(Vl, C.drone.Vmin_move + C.plan.clearGain*clr);
Vl = max(Vl, 0.5);
% forward / backward passes
V = Vl; V(1) = min(V(1), max(v0, 0.5));
for i = 2:N, V(i) = min(V(i), sqrt(V(i-1)^2 + 2*C.drone.aMax*ds(i-1))); end
V(N) = min(V(N), vEnd);
for i = N-1:-1:1, V(i) = min(V(i), sqrt(V(i+1)^2 + 2*C.drone.dMax*ds(i))); end
% moving obstacles: slow down if the path comes close to a predicted track
if ~isempty(O.p)
    tt = [0; cumsum(ds ./ max((V(1:end-1) + V(2:end))/2, 0.3))];
    for j = 1:size(O.p, 1)
        q = O.p(j, :) + tt(:) * O.v(j, :); rr = O.r0(j) + O.g*tt(:);
        dd = sqrt(sum((P - q).^2, 2)) - rr;
        V = min(V, C.drone.Vmin_move + C.plan.clearGain*max(dd, 0) + 1);
    end
    for i = 2:N, V(i) = min(V(i), sqrt(V(i-1)^2 + 2*C.drone.aMax*ds(i-1))); end
    for i = N-1:-1:1, V(i) = min(V(i), sqrt(V(i+1)^2 + 2*C.drone.dMax*ds(i))); end
end
tt = [0; cumsum(ds ./ max((V(1:end-1) + V(2:end))/2, 0.3))];
regime = 1 + (V >= C.drone.Vhover) + (V >= C.drone.Vtrans);
end