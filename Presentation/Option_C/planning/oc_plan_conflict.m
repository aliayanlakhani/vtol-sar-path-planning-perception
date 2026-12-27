function [conflict, why] = oc_plan_conflict(C, M, O, plan, t, iNow)
%OC_PLAN_CONFLICT 10 Hz safety monitor: does the remaining part of the
% current plan (next C.plan.conflictT seconds) hit a newly mapped static
% obstacle or a predicted moving obstacle? If yes -> replan immediately.
conflict = false; why = '';
if isempty(plan), conflict = true; why = 'no plan'; return; end
tNow = t - plan.t0;
idx = find(plan.tt >= plan.tt(iNow) & plan.tt <= plan.tt(iNow) + C.plan.conflictT);
if isempty(idx), return; end
P = plan.P(idx, :);
c = min(max(round((P - M.origin)/M.res) + 1, [1 1 1]), M.n);
li = c(:,1) + (c(:,2)-1)*M.n(1) + (c(:,3)-1)*M.n(1)*M.n(2);
occ = M.known(li);
first = find(~occ, 1);                  % ignore the escape leg out of an inflation zone
if ~isempty(first) && any(occ(first:end)), conflict = true; why = 'new static obstacle on path'; return; end
if isempty(O.p), return; end
tq = plan.tt(idx) - plan.tt(iNow) + max(0, tNow - plan.tt(iNow));
for j = 1:size(O.p, 1)
    q = O.p(j, :) + tq(:) * O.v(j, :);
    rr = O.r0(j) - C.plan.dynMargin*0.5 + O.g*tq;     % hysteresis vs. planning radius
    if any(sum((P - q).^2, 2) < rr.^2)
        conflict = true; why = sprintf('predicted %s crossing', O.cls{j}); return;
    end
end
end