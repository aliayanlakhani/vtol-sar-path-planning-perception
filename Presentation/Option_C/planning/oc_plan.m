function plan = oc_plan(C, M, O, ps, v0, pg, t0)
%OC_PLAN One planning cycle of the live planner (runs at 1 Hz and on demand):
%   1. time-aware 3D A* on the map the drone has built so far
%   2. any-angle shortening  (shortest flyable polyline)
%   3. corner smoothing      (turn radius of the drone)
%   4. speed profile         (controller envelope, stop at the end)
% plan: .P [N x 3] .V [N x 1] .tt (time from t0) .t0 .length .raw .short
%       .found .partial .expanded .cpu
tic;
Vavg = max(4, 0.6*C.drone.Vmax);
ps(3) = max(ps(3), C.plan.zmin);             % cruise plans start at cruise altitude (take-off is separate)
[raw, info] = oc_astar3d(C, M, O, ps, pg, t0, Vavg);
short = oc_shortcut(M, O, raw, 0, Vavg);
P = oc_smooth_corners(C, M, O, short, Vavg);
vEnd = 0;                                     % always able to stop at the plan end
[V, tt, regime] = oc_speed_profile(C, M, O, P, norm(v0), vEnd);
plan.P = P; plan.V = V; plan.tt = tt; plan.t0 = t0; plan.regime = regime;
plan.length = sum(sqrt(sum(diff(P, 1, 1).^2, 2)));
plan.raw = raw; plan.short = short;
plan.found = info.found; plan.partial = info.partial; plan.expanded = info.expanded;
plan.cpu = toc;
end