function [P, V, R] = oc_dyn_state(W, t)
%OC_DYN_STATE Ground-truth position / velocity / radius of all moving
% obstacles at time t (used by the sensor model and the safety check only --
% the planner never sees this, it only sees tracked detections).
n = numel(W.dyn); P = zeros(n, 3); V = zeros(n, 3); R = zeros(n, 1);
for i = 1:n
    d = W.dyn(i);
    k = min(max(1 + floor(t / (d.t(2) - d.t(1))), 1), numel(d.t) - 1);
    a = (t - d.t(k)) / (d.t(k+1) - d.t(k)); a = min(max(a, 0), 1);
    P(i, :) = (1 - a)*d.P(k, :) + a*d.P(k+1, :);
    V(i, :) = (1 - a)*d.V(k, :) + a*d.V(k+1, :);
    R(i) = d.r;
end
end