function oc_print_summary(C, R)
%OC_PRINT_SUMMARY Mission metrics in the command window.
rg = R.regime;
fprintf('\n------------------------------------------------------------\n');
fprintf('  Goal reached        : %s in %.1f s\n', tern(R.success, 'YES', 'NO'), R.time);
fprintf('  Path length         : %.0f m flown vs %.0f m straight line (x%.2f)\n', R.length, R.straight, R.length/R.straight);
fprintf('  Speed               : max %.1f m/s, mean %.1f m/s\n', max(R.speed), mean(R.speed));
fprintf('  Flight regimes      : hover %.0f %%, transition %.0f %%, full flight %.0f %%\n', ...
    100*mean(rg == 1), 100*mean(rg == 2), 100*mean(rg == 3));
fprintf('  Altitude            : %.1f .. %.1f m (vertical take-off to %.0f m)\n', min(R.p(:,3)), max(R.p(:,3)), C.plan.zmin);
fprintf('  Min clearance       : %.2f m buildings/mountains, %.2f m balloons/birds -> %s\n', ...
    R.minStatic, R.minDyn, tern(min(R.minStatic, R.minDyn) > 0, 'NO COLLISION', 'COLLISION'));
w = {R.events.why}; [u, ~, j] = unique(w);
fprintf('  Replans             : %d (CPU max %.2f s)\n', numel(w), max([R.events.cpu]));
for k = 1:numel(u), fprintf('      %-30s %d\n', u{k}, sum(j == k)); end
fprintf('------------------------------------------------------------\n');
end
function s = tern(c, a, b), if c, s = a; else, s = b; end, end