function ok = oc_los(M, O, a, b, ta, Vavg)
%OC_LOS Line of sight a -> b: free of known static obstacles and of the
% predicted moving obstacles at the time the drone passes (ta = time of
% arrival at a, measured from O.t0's planning instant).
L = norm(b - a); n = max(2, ceil(L / (M.res/2)) + 1);
s = linspace(0, 1, n)'; P = a + s.*(b - a);
c = min(max(round((P - M.origin)/M.res) + 1, [1 1 1]), M.n);
li = c(:,1) + (c(:,2)-1)*M.n(1) + (c(:,3)-1)*M.n(1)*M.n(2);
if any(M.known(li(2:end))), ok = false; return; end
ok = true;
if isempty(O.p), return; end
tq = ta + s*L / Vavg;
for j = 1:size(O.p, 1)
    q = O.p(j, :) + tq(:) * O.v(j, :);
    rr = O.r0(j) + O.g*tq;
    if any(sum((P - q).^2, 2) < rr.^2), ok = false; return; end
end
end