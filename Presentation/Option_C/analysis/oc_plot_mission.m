function f = oc_plot_mission(C, W, R, file, Rreal)
%OC_PLOT_MISSION Mission report: 3D overview, top view with every replanned
% path, speed / flight regime, altitude and safety clearances over time.
% Optional Rreal (real multibody flight, see oc_fly_real_drone) is overlaid.
if nargin < 5, Rreal = []; end
f = figure('Name', 'Option C mission report', 'Color', 'w', 'Position', [40 40 1500 900], ...
    'Visible', 'off');
tl = tiledlayout(f, 3, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
% ---- 3D overview --------------------------------------------------------
ax = nexttile(tl, 1, [2 2]); hold(ax, 'on'); grid(ax, 'on'); axis(ax, 'equal'); view(ax, -30, 35);
oc_draw_static(ax, W, 0.35);
tm = R.t(end);
for i = 1:numel(W.dyn)
    d = W.dyn(i); k = d.t <= tm;
    if strcmp(d.type, 'bird'), col = [0.55 0.2 0.7]; else, col = [0.95 0.35 0.2]; end
    plot3(ax, d.P(k,1), d.P(k,2), d.P(k,3), ':', 'Color', col, 'LineWidth', 1.2, 'HandleVisibility', 'off');
end
h1 = plot3(ax, R.plans{1}.P(:,1), R.plans{1}.P(:,2), R.plans{1}.P(:,3), '--', 'Color', [0.6 0.6 0.6], 'LineWidth', 1.5);
h2 = plot3(ax, R.p(:,1), R.p(:,2), R.p(:,3), '-', 'Color', [0.1 0.4 1], 'LineWidth', 2.5);
hs = [h1 h2]; lab = {'first plan (map empty)', 'flown by live planner'};
if ~isempty(Rreal)
    h3 = plot3(ax, Rreal.p(:,1), Rreal.p(:,2), Rreal.p(:,3), '-', 'Color', [1 0.75 0], 'LineWidth', 1.8);
    hs(end+1) = h3; lab{end+1} = 'real multibody drone (LQI)';
end
plot3(ax, W.start(1), W.start(2), W.start(3), 'g^', 'MarkerFaceColor', 'g', 'MarkerSize', 12, 'HandleVisibility', 'off');
plot3(ax, W.goal(1), W.goal(2), W.goal(3), 'rp', 'MarkerFaceColor', 'r', 'MarkerSize', 16, 'HandleVisibility', 'off');
xlabel(ax, 'x (m)'); ylabel(ax, 'y (m)'); zlabel(ax, 'z (m)');
legend(ax, hs, lab, 'Location', 'northwest');
title(ax, sprintf('Live 3D A*: %.0f m flown vs %.0f m straight line (x%.2f), %.1f s, %d replans', ...
    R.length, R.straight, R.length/R.straight, R.time, numel(R.events)));
% ---- top view with all replans -----------------------------------------
ax = nexttile(tl, 3); hold(ax, 'on'); axis(ax, 'equal'); grid(ax, 'on');
oc_draw_static(ax, W, 0.35); view(ax, 2);
for k = 1:numel(R.plans)
    q = R.plans{k}.P; plot(ax, q(:,1), q(:,2), '-', 'Color', [0.3 0.5 1 0.15]);
end
plot(ax, R.p(:,1), R.p(:,2), '-', 'Color', [0.1 0.4 1], 'LineWidth', 2);
title(ax, 'Top view: every replanned path (faint)');
% ---- replanning reasons --------------------------------------------------
ax = nexttile(tl, 6);
w = {R.events.why}; [u, ~, j] = unique(w); cnt = accumarray(j(:), 1);
barh(ax, cnt); yticks(ax, 1:numel(u)); yticklabels(ax, u); grid(ax, 'on');
title(ax, sprintf('Why the planner replanned (CPU max %.2f s)', max([R.events.cpu])));
% ---- speed / regime ------------------------------------------------------
ax = nexttile(tl, 7); hold(ax, 'on'); grid(ax, 'on');
yl = [0 max(C.drone.Vtrans, max(R.speed) + 2)];
patch(ax, [0 tm tm 0], [0 0 C.drone.Vhover C.drone.Vhover], [0.85 0.95 0.85], 'EdgeColor', 'none');
patch(ax, [0 tm tm 0], [C.drone.Vhover C.drone.Vhover C.drone.Vtrans C.drone.Vtrans], [0.95 0.92 0.8], 'EdgeColor', 'none');
plot(ax, R.t, R.Vcmd, '-', 'Color', [0.6 0.6 0.6]);
plot(ax, R.t, R.speed, 'b-', 'LineWidth', 1.5);
if ~isempty(Rreal), plot(ax, Rreal.t, Rreal.speed, '-', 'Color', [1 0.6 0], 'LineWidth', 1.2); end
ylim(ax, yl); xlabel(ax, 't (s)'); ylabel(ax, 'speed (m/s)');
title(ax, 'Speed (green = hover regime, yellow = transition)');
% ---- altitude ------------------------------------------------------------
ax = nexttile(tl, 8); hold(ax, 'on'); grid(ax, 'on');
plot(ax, R.t, R.p(:,3), 'b-', 'LineWidth', 1.5);
if ~isempty(Rreal), plot(ax, Rreal.t, Rreal.p(:,3), '-', 'Color', [1 0.6 0], 'LineWidth', 1.2); end
xlabel(ax, 't (s)'); ylabel(ax, 'altitude (m)'); title(ax, 'Climb / descend decisions');
% ---- clearance -----------------------------------------------------------
ax = nexttile(tl, 9); hold(ax, 'on'); grid(ax, 'on');
plot(ax, R.t, min(R.cS, 40), '-', 'Color', [0.4 0.4 0.4], 'LineWidth', 1.2);
plot(ax, R.t, min(R.cD, 40), '-', 'Color', [0.8 0.2 0.6], 'LineWidth', 1.2);
if ~isempty(Rreal)
    plot(ax, Rreal.t, min(Rreal.cS, 40), '--', 'Color', [0.4 0.4 0.4]);
    plot(ax, Rreal.t, min(Rreal.cD, 40), '--', 'Color', [0.8 0.2 0.6]);
end
yline(ax, 0, 'r-', 'collision', 'LineWidth', 1.2);
xlabel(ax, 't (s)'); ylabel(ax, 'clearance (m)');
legend(ax, {'buildings / mountains', 'balloons / birds'}, 'Location', 'northeast');
title(ax, sprintf('Safety: min %.2f m static, %.2f m moving', R.minStatic, R.minDyn));
if nargin >= 4 && ~isempty(file), exportgraphics(f, file, 'Resolution', 110); end
end