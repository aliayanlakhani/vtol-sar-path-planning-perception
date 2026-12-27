function preview_option_a()
op = evalin('base','Obstacle_Positions'); vis = op(all(op>-40,2),:);
s = evalin('base','AStar_ObstacleSize'); N = evalin('base','AStar_GridSize');
sp = evalin('base','Start_Marker_Pos'); gp = evalin('base','Goal_Marker_Pos');
f = figure('Visible','off','Color',[0.12 0.14 0.18],'Position',[60 60 1000 720]);
ax = axes('Parent',f);
set(ax,'Color',[0.12 0.14 0.18],'XColor','w','YColor','w','ZColor','w');
hold(ax,'on'); grid(ax,'on'); view(ax,135,22);
fac = [1 2 3 4;5 6 7 8;1 2 6 5;2 3 7 6;3 4 8 7;4 1 5 8];
patch('Parent',ax,'XData',[0;N;N;0],'YData',[0;0;N;N],'ZData',[0;0;0;0], ...
    'FaceColor',[0.2 0.22 0.26],'FaceAlpha',0.6,'EdgeColor',[0.4 0.45 0.5]);
for i = 1:size(vis,1)
    c = vis(i,:);
    V = [c+[-1 -1 -1]*s/2; c+[1 -1 -1]*s/2; c+[1 1 -1]*s/2; c+[-1 1 -1]*s/2; ...
         c+[-1 -1 1]*s/2; c+[1 -1 1]*s/2; c+[1 1 1]*s/2; c+[-1 1 1]*s/2];
    patch('Parent',ax,'Vertices',V,'Faces',fac,'FaceColor',[0.55 0.35 0.15], ...
          'FaceAlpha',0.85,'EdgeColor',[1 0.6 0.2]);
end
plot3(ax, sp(1), sp(2), sp(3), 'g^', 'MarkerSize',16, 'MarkerFaceColor','g');
plot3(ax, gp(1), gp(2), gp(3), 'rp', 'MarkerSize',18, 'MarkerFaceColor','r');
xlim(ax,[0 N]); ylim(ax,[0 N]); zlim(ax,[0 N]); axis(ax,'equal');
xlabel(ax,'X (m)'); ylabel(ax,'Y (m)'); zlabel(ax,'Z (m)');
title(ax, sprintf('Option A world: %d cubes (%.1f m), start(green) to goal(red)', size(vis,1), s), 'Color','w');
out = fullfile(fileparts(mfilename('fullpath')),'option_a_layout.png');
exportgraphics(f, out, 'Resolution',130); close(f);
fprintf('wrote %s\n', out);
end