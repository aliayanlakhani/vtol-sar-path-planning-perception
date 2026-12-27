function st = oc_flight_step(C, st, plan, dt)
%OC_FLIGHT_STEP Fast model of the drone WITH its closed-loop controller,
% used inside the live planning loop (the real multibody plant + LQI is
% flown afterwards on the committed trajectory, see oc_fly_real_drone).
%
% It reproduces the controls team's guidance: closest point on the path,
% carrot point L = max(2, V*1.0 s) ahead (guid.Lmin / guid.Tla), speed from
% the path speed profile, acceleration / braking envelope (x 0.8 margin as
% accLimit does), coordinated-turn lateral limit (phiMax 45 deg -> we use 35),
% yaw rate 90 deg/s, first-order velocity response (time constant tau).
%   st: .p .v .psi .k (current closest path index)
g = 9.81;
P = plan.P; Vp = plan.V; N = size(P, 1);
% closest point, searching forward from the last index (like pathProjection)
k0 = st.k; k1 = min(N, k0 + 80);
[~, j] = min(sum((P(k0:k1, :) - st.p).^2, 2)); st.k = k0 + j - 1;
V = norm(st.v);
L = max(2, 1.0*V);
s = [0; cumsum(sqrt(sum(diff(P(st.k:end, :), 1, 1).^2, 2)))];
jc = find(s >= L, 1); if isempty(jc), jc = numel(s); end
carrot = P(st.k + jc - 1, :);
Vdes = Vp(st.k + jc - 1);                 % speed at the carrot (guidance uses V_c)
dvec = carrot - st.p; dist = norm(dvec);
if dist < 1e-6, vdes = [0 0 0]; else, vdes = Vdes * dvec / dist; end
if st.k + jc - 1 >= N && dist < 3        % hold on the end point (hold mode)
    vdes = 0.5 * dvec;
    if norm(vdes) > Vdes + 0.5, vdes = vdes/norm(vdes)*(Vdes + 0.5); end
end
vdes(3) = min(max(vdes(3), -C.drone.sinkMax), C.drone.climbMax);
a = (vdes - st.v) / C.drone.tau;
% split into along-track and lateral parts and apply the envelope
if V > 0.3, e = st.v / V; else, e = vdes / max(norm(vdes), 1e-6); end
aT = dot(a, e); aN = a - aT*e;
aT = min(max(aT, -0.8*3.2), 0.8*2.4);
aNmax = g*tand(C.drone.bankMax);           % coordinated-turn limit of the planner envelope
if norm(aN) > aNmax, aN = aN / norm(aN) * aNmax; end
a = aT*e + aN;
st.v = st.v + a*dt;
st.v(3) = min(max(st.v(3), -C.drone.sinkMax), C.drone.climbMax);
st.p = st.p + st.v*dt;
% heading: the drone (and its front camera) yaws towards the carrot
want = atan2(dvec(2), dvec(1));
if hypot(dvec(1), dvec(2)) > 0.5
    dpsi = mod(want - st.psi + pi, 2*pi) - pi;
    st.psi = st.psi + max(min(dpsi, deg2rad(90)*dt), -deg2rad(90)*dt);
end
st.a = a;
end