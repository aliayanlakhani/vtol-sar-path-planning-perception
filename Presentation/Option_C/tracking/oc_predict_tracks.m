function O = oc_predict_tracks(C, T, t0)
%OC_PREDICT_TRACKS Turn confirmed tracks into the moving-obstacle model the
% planner uses: position at any future time t is p + v*(t - t0), keep-out
% radius = object radius + drone radius + margin + uncertainty growth.
%   O.p [n x 3], O.v [n x 3], O.r0 [n x 1], O.g growth [m/s], O.t0
ok = arrayfun(@(x) x.hits >= 2, T);
T = T(ok);
n = numel(T);
O.p = zeros(n, 3); O.v = zeros(n, 3); O.r0 = zeros(n, 1); O.cls = cell(n, 1);
for k = 1:n
    dt = t0 - T(k).tPred;
    O.p(k, :) = (T(k).x(1:3) + dt*T(k).x(4:6))';
    O.v(k, :) = T(k).x(4:6)';
    sigP = sqrt(max(trace(T(k).P(1:3,1:3))/3, 0));
    O.r0(k) = T(k).r + C.drone.radius + C.plan.dynMargin + 2*sigP;
    O.cls{k} = T(k).cls;
end
O.g = C.trk.growth; O.t0 = t0;
end