function P = oc_smooth_corners(C, M, O, Q, Vavg)
%OC_SMOOTH_CORNERS Round every corner of the shortened path with a
% quadratic Bezier blend whose size follows the turn radius the drone needs
% at cruise speed (R = V^2 / (g tan(bankMax))), limited by the segment
% lengths. The blend is only accepted if it stays collision free.
% Output is resampled every 0.5 m.
if size(Q, 1) < 3, P = resample(Q, 0.5); return; end
Rdes = C.drone.Vmax^2 / (9.81 * tand(C.drone.bankMax));
out = Q(1, :); t = 0;
for i = 2:size(Q, 1) - 1
    A = Q(i-1, :); B = Q(i, :); Cc = Q(i+1, :);
    u1 = (B - A)/norm(B - A); u2 = (Cc - B)/norm(Cc - B);
    th = acos(max(min(dot(u1, u2), 1), -1));
    if th < deg2rad(3), out(end+1, :) = B; continue; end %#ok<AGROW>
    d = min(Rdes*tan(th/2), 0.45*min(norm(B - A), norm(Cc - B)));
    placed = false;
    for tries = 1:3
        T1 = B - u1*d; T2 = B + u2*d;
        w = linspace(0, 1, 9)';
        arc = (1 - w).^2.*T1 + 2*(1 - w).*w.*B + w.^2.*T2;
        okA = true;
        for k = 1:size(arc, 1) - 1
            if ~oc_los(M, O, arc(k, :), arc(k+1, :), t, Vavg), okA = false; break; end
        end
        if okA, out = [out; arc]; placed = true; break; end %#ok<AGROW>
        d = d/2;
    end
    if ~placed, out(end+1, :) = B; end %#ok<AGROW>
    t = t + norm(B - A)/Vavg;
end
out(end+1, :) = Q(end, :);
P = resample(out, 0.5);
end

function P = resample(Q, ds)
keep = [true; sqrt(sum(diff(Q, 1, 1).^2, 2)) > 1e-6]; Q = Q(keep, :);
if size(Q, 1) < 2, P = Q; return; end
s = [0; cumsum(sqrt(sum(diff(Q, 1, 1).^2, 2)))];
sq = unique([(0:ds:s(end))'; s(end)]);
P = interp1(s, Q, sq, 'linear');
end