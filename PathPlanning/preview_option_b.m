function preview_option_b()
root = fileparts(fileparts(mfilename('fullpath')));
addpath(genpath(fullfile(root,'code'))); addpath(fullfile(root,'model'));
addpath(fullfile(root,'libraries')); addpath(fullfile(root,'geometry'));
addpath(fullfile(root,'PathPlanning'));
cfg = struct('seed',42);
[path,~,~,~,obs] = astar_3d_planner(cfg);
c = obs.centers; s = obs.size;
f = figure('Visible','off','Color',[0.12 0.14 0.18],'Position',[60 60 1100 720]);
ax = axes('Parent',f);
set(ax,'Color',[0.12 0.14 0.18],'XColor','w','YColor','w','ZColor','w');
hold(ax,'on'); grid(ax,'on'); view(ax,-35,20);
fac = [1 2 3 4;5 6 7 8;1 2 6 5;2 3 7 6;3 4 8 7;4 1 5 8];
% ground
xlo=min(c(:,1))-5; xhi=max(c(:,1))+5; ylo=min(c(:,2))-5; yhi=max(c(:,2))+5;
patch('Parent',ax,'XData',[xlo;xhi;xhi;xlo],'YData',[ylo;ylo;yhi;yhi],'ZData',[0;0;0;0], ...
    'FaceColor',[0.22 0.24 0.28],'FaceAlpha',0.55,'EdgeColor',[0.4 0.45 0.5]);
% cubes
for i=1:size(c,1)
    p=c(i,:);
    V=[p+[-1 -1 -1]*s/2;p+[1 -1 -1]*s/2;p+[1 1 -1]*s/2;p+[-1 1 -1]*s/2;p+[-1 -1 1]*s/2;p+[1 -1 1]*s/2;p+[1 1 1]*s/2;p+[-1 1 1]*s/2];
    patch('Parent',ax,'Vertices',V,'Faces',fac,'FaceColor',[0.35 0.37 0.42],'FaceAlpha',0.9,'EdgeColor',[0.6 0.62 0.68]);
end
% trail
plot3(ax, path(:,1), path(:,2), path(:,3), '-', 'Color',[0.1 0.75 0.95],'LineWidth',3);
plot3(ax, path(1,1), path(1,2), path(1,3), 'g^','MarkerSize',16,'MarkerFaceColor','g');
plot3(ax, path(end,1), path(end,2), path(end,3), 'rp','MarkerSize',18,'MarkerFaceColor','r');
axis(ax,'equal');
xlabel(ax,'X (m)'); ylabel(ax,'Y (m)'); zlabel(ax,'Z (m)');
title(ax, sprintf('Option B scene: real drone world, %d cubes + cyan path trail', size(c,1)), 'Color','w');
out = fullfile(root,'PathPlanning','option_b_layout.png');
exportgraphics(f, out, 'Resolution',130); close(f);
fprintf('wrote %s\n', out);
end