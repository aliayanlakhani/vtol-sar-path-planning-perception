function Q = oc_shortcut(M, O, pts, t0rel, Vavg)
%OC_SHORTCUT Any-angle shortening of the A* grid path ("string pulling"):
% from each kept point jump to the farthest later point that is still in
% line of sight. Removes the zig-zag of 26-connected grid moves, so the drone
% flies straight lines between the corners it really needs.
Q = pts(1, :); i = 1; n = size(pts, 1); t = t0rel;
% keep an escape leg (start inside the inflation zone) as it is
c = min(max(round((pts - M.origin)/M.res) + 1, [1 1 1]), M.n);
inZ = M.known(c(:,1) + (c(:,2)-1)*M.n(1) + (c(:,3)-1)*M.n(1)*M.n(2));
if n > 1 && inZ(1)
    k = find(~inZ, 1); if isempty(k), k = 2; end
    Q = pts(1:k, :); i = k;
end
while i < n
    j = n;
    while j > i + 1 && ~oc_los(M, O, pts(i, :), pts(j, :), t, Vavg)
        j = j - 1;
    end
    t = t + norm(pts(j, :) - pts(i, :)) / Vavg;
    Q(end+1, :) = pts(j, :); %#ok<AGROW>
    i = j;
end
end