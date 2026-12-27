function R = oc_run_mission(C, W)
%OC_RUN_MISSION Live sense -> track -> plan -> fly loop (the "brain" that
% will run on the drone's companion computer).
%
%   rates:  flight model 20 Hz | sensors + tracker 10 Hz |
%           plan safety monitor 10 Hz | regular replanning 1 Hz
%   The planner never sees ground truth: only the map built from the
%   sensors and the tracked / predicted moving obstacles.
%
% R: mission log (time series, all plans, replanning events, safety metrics)
clear oc_track_update                        % reset track ids
rng(C.sim.seed);                             % repeatable sensor noise
M = oc_map_init(C, W);
T = [];
O = oc_predict_tracks(C, T, 0);
p0 = W.start; goal = W.goal;
st = struct('p', p0, 'v', [0 0 0], 'psi', atan2(goal(2) - p0(2), goal(1) - p0(1)), ...
    'k', 1, 'a', [0 0 0]);
dt = C.sim.dt; nMax = ceil(C.sim.Tmax/dt) + 1;
L = struct('t', zeros(nMax,1), 'p', zeros(nMax,3), 'v', zeros(nMax,3), 'psi', zeros(nMax,1), ...
    'cS', zeros(nMax,1), 'cD', zeros(nMax,1), 'nTracks', zeros(nMax,1), 'Vcmd', zeros(nMax,1));
plans = {}; events = struct('t', {}, 'why', {}, 'cpu', {}, 'partial', {}, 'len', {});
plan = []; tLastPlan = -inf; tLastSense = -inf; tLastCheck = -inf; tLastView = -inf;
reason = 'initial plan'; V = []; t = 0; i = 0; done = false; takeoff = false;
if C.sim.live, V = oc_live_view('init', C, W); end
while t <= C.sim.Tmax
    % ---- perception + tracking (10 Hz) --------------------------------
    if t - tLastSense >= 1/C.sens.rate - 1e-9
        [M, det, newS] = oc_sense(C, W, M, st.p, st.psi, t);
        T = oc_track_update(C, T, det, t);
        O = oc_predict_tracks(C, T, t);
        tLastSense = t;
        if newS && ~isempty(plan), reason = 'new map data'; end
    end
    % ---- take-off: vertical climb in hover to cruise altitude --------
    if isempty(plan) && st.p(3) < C.plan.zmin - 0.3
        top = [p0(1:2), C.plan.zmin + 0.5];
        zz = (p0(3):0.5:top(3))';
        P = [repmat(p0(1:2), numel(zz), 1), zz];
        plan = struct('P', P, 'V', C.drone.Vtakeoff*ones(numel(zz), 1), 'tt', (zz - zz(1))/C.drone.Vtakeoff, 't0', t, ...
            'regime', ones(numel(zz), 1), 'length', top(3) - p0(3), 'raw', P, 'short', P([1 end], :), ...
            'found', true, 'partial', false, 'expanded', 0, 'cpu', 0);
        takeoff = true; tLastPlan = t;
        plans{end+1} = struct('t0', t, 'P', P, 'V', plan.V, 'why', 'take-off climb', ...
            'tracks', O, 'partial', false); %#ok<AGROW>
        events(end+1) = struct('t', t, 'why', 'take-off climb', 'cpu', 0, 'partial', false, 'len', plan.length); %#ok<AGROW>
    end
    if takeoff
        if st.p(3) >= C.plan.zmin - 0.3, takeoff = false; plan = []; reason = 'initial plan';
        else, st = oc_flight_step(C, st, plan, dt); [i, L] = logStep(C, W, L, i, t, st, plan, O); t = t + dt; continue; end
    end
    % ---- decide whether to replan ------------------------------------
    need = isempty(plan) || (t - tLastPlan >= C.plan.period);
    if ~need && t - tLastCheck >= C.plan.checkPeriod - 1e-9
        [cf, why] = oc_plan_conflict(C, M, O, plan, t, st.k);
        tLastCheck = t;
        if cf, need = true; reason = why; end
    end
    if need
        if ~isempty(plan) && strcmp(reason, 'initial plan'), reason = 'periodic (1 Hz)'; end
        ps = st.p + st.v*C.plan.latency;
        plan = oc_plan(C, M, O, ps, st.v, goal, t);
        plan.P = [st.p; plan.P]; plan.V = [max(norm(st.v), plan.V(1)); plan.V];
        plan.tt = [0; plan.tt + C.plan.latency]; plan.regime = [plan.regime(1); plan.regime];
        st.k = 1; tLastPlan = t;
        plans{end+1} = struct('t0', t, 'P', plan.P, 'V', plan.V, 'why', reason, ...
            'tracks', O, 'partial', plan.partial); %#ok<AGROW>
        events(end+1) = struct('t', t, 'why', reason, 'cpu', plan.cpu, ...
            'partial', plan.partial, 'len', plan.length); %#ok<AGROW>
        reason = 'periodic (1 Hz)';
    end
    % ---- fly one step -------------------------------------------------
    st = oc_flight_step(C, st, plan, dt);
    [i, L] = logStep(C, W, L, i, t, st, plan, O);
    if C.sim.live && t - tLastView >= 1/C.sim.liveRate
        V = oc_live_view('update', C, W, V, t, st, plan, O, M, L, i, events);
        tLastView = t;
    end
    if norm(st.p - goal) < C.plan.goalTol && norm(st.v) < 0.7, done = true; break; end
    t = t + dt;
end
fn = fieldnames(L); for k = 1:numel(fn), L.(fn{k}) = L.(fn{k})(1:i, :); end
R = L; R.plans = plans; R.events = events; R.success = done;
R.time = L.t(end); R.length = sum(sqrt(sum(diff(L.p, 1, 1).^2, 2)));
R.straight = norm(goal - p0);
R.minStatic = min(L.cS); R.minDyn = min(L.cD);
R.speed = sqrt(sum(L.v.^2, 2));
R.regime = 1 + (R.speed >= C.drone.Vhover) + (R.speed >= C.drone.Vtrans);
R.map = M;
if C.sim.live, oc_live_view('update', C, W, V, t, st, plan, O, M, L, i, events); end
end

function [i, L] = logStep(C, W, L, i, t, st, plan, O)
i = i + 1;
[Pd, ~, Rd] = oc_dyn_state(W, t);
L.t(i) = t; L.p(i,:) = st.p; L.v(i,:) = st.v; L.psi(i) = st.psi;
L.cS(i) = oc_static_distance(W, st.p, false) - C.drone.radius;   % buildings / mountains
if isempty(Pd), L.cD(i) = inf; else, L.cD(i) = min(sqrt(sum((Pd - st.p).^2, 2)) - Rd) - C.drone.radius; end
L.nTracks(i) = size(O.p, 1); L.Vcmd(i) = plan.V(min(st.k, numel(plan.V)));
end