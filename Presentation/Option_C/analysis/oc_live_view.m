function V = oc_live_view(mode, C, W, V, t, st, plan, O, M, L, i, events) %#ok<INUSL>
%OC_LIVE_VIEW Live view of the planner's decisions while the mission runs:
% ground-truth obstacles, what the sensors have mapped, tracked moving
% obstacles with predicted motion, camera field of view, the current plan
% and the flown trajectory.
switch mode
case 'init'
    f = figure('Name', 'Option C - live A* decision making', 'Color', [0.08 0.09 0.12], ...
        'Position', [60 60 1300 760]);
    ax = axes('Parent', f, 'Color', [0.11 0.12 0.16], 'XColor', 'w', 'YColor', 'w', 'ZColor', 'w');
    hold(ax, 'on'); grid(ax, 'on'); ax.GridColor = [0.4 0.4 0.45];
    axis(ax, 'equal'); view(ax, -28, 32);
    xlim(ax, C.world.xlim); ylim(ax, C.world.ylim); zlim(ax, [0 C.plan.zmax]);
    xlabel(ax, 'x (m)'); ylabel(ax, 'y (m)'); zlabel(ax, 'z (m)');
    oc_draw_static(ax, W, 0.25);
    V.ax = ax; V.f = f;
    V.known = plot3(ax, nan, nan, nan, '.', 'Color', [1 0.35 0.2], 'MarkerSize', 4);
    V.dyn   = scatter3(ax, nan, nan, nan, 60, [1 0.9 0.2], 'filled', 'MarkerFaceAlpha', 0.6);
    V.trk   = plot3(ax, nan, nan, nan, 'o', 'Color', [0.2 1 1], 'MarkerSize', 10, 'LineWidth', 1.5);
    V.pred  = plot3(ax, nan, nan, nan, '-', 'Color', [0.2 1 1], 'LineWidth', 1);
    V.fov   = plot3(ax, nan, nan, nan, '-', 'Color', [0.6 0.6 1], 'LineWidth', 0.8);
    V.plan  = plot3(ax, nan, nan, nan, '-', 'Color', [0.25 0.55 1], 'LineWidth', 2.5);
    V.flown = plot3(ax, nan, nan, nan, '-', 'Color', [1 0.85 0], 'LineWidth', 2);
    V.drone = plot3(ax, nan, nan, nan, 'p', 'Color', 'w', 'MarkerFaceColor', [1 0.85 0], 'MarkerSize', 16);
    plot3(ax, W.start(1), W.start(2), W.start(3), 'g^', 'MarkerFaceColor', 'g', 'MarkerSize', 12);
    plot3(ax, W.goal(1), W.goal(2), W.goal(3), 'rp', 'MarkerFaceColor', 'r', 'MarkerSize', 18);
    V.ttl = title(ax, '', 'Color', 'w', 'FontSize', 11);
    legend(ax, [V.known V.dyn V.trk V.plan V.flown], {'mapped by sensors', 'moving obstacles (truth)', ...
        'tracked + predicted', 'current A* plan', 'flown'}, 'TextColor', 'w', 'Color', [0.15 0.16 0.2], ...
        'Location', 'northeastoutside');
case 'update'
    if ~isvalid(V.f), return; end
    raw = find(M.seenRaw);
    if ~isempty(raw)
        q = M.Pc(raw(1:max(1, floor(numel(raw)/4000)):end), :);
        set(V.known, 'XData', q(:,1), 'YData', q(:,2), 'ZData', q(:,3));
    end
    [Pd, ~, Rd] = oc_dyn_state(W, t);
    set(V.dyn, 'XData', Pd(:,1), 'YData', Pd(:,2), 'ZData', Pd(:,3), 'SizeData', 30*Rd.^2 + 20);
    if ~isempty(O.p)
        set(V.trk, 'XData', O.p(:,1), 'YData', O.p(:,2), 'ZData', O.p(:,3));
        E = O.p + 4*O.v; xs = [O.p(:,1) E(:,1) nan(size(E,1),1)]'; ys = [O.p(:,2) E(:,2) nan(size(E,1),1)]';
        zs = [O.p(:,3) E(:,3) nan(size(E,1),1)]';
        set(V.pred, 'XData', xs(:), 'YData', ys(:), 'ZData', zs(:));
    else
        set(V.trk, 'XData', nan, 'YData', nan, 'ZData', nan); set(V.pred, 'XData', nan, 'YData', nan, 'ZData', nan);
    end
    r = C.sens.cam.range; a = deg2rad(C.sens.cam.hfov/2);
    pl = st.p + r*[cos(st.psi + a) sin(st.psi + a) 0]; prr = st.p + r*[cos(st.psi - a) sin(st.psi - a) 0];
    set(V.fov, 'XData', [prr(1) st.p(1) pl(1)], 'YData', [prr(2) st.p(2) pl(2)], 'ZData', [prr(3) st.p(3) pl(3)]);
    set(V.plan, 'XData', plan.P(:,1), 'YData', plan.P(:,2), 'ZData', plan.P(:,3));
    set(V.flown, 'XData', L.p(1:i,1), 'YData', L.p(1:i,2), 'ZData', L.p(1:i,3));
    set(V.drone, 'XData', st.p(1), 'YData', st.p(2), 'ZData', st.p(3));
    spd = norm(st.v); rg = {'HOVER', 'TRANSITION', 'FULL FLIGHT'};
    rgi = 1 + (spd >= C.drone.Vhover) + (spd >= C.drone.Vtrans);
    last = ''; if ~isempty(events), last = events(end).why; end
    set(V.ttl, 'String', sprintf('t = %5.1f s   V = %4.1f m/s (%s)   alt = %4.1f m   tracks = %d   replans = %d   last: %s', ...
        t, spd, rg{rgi}, st.p(3), size(O.p,1), numel(events), last));
    drawnow limitrate;
end
end