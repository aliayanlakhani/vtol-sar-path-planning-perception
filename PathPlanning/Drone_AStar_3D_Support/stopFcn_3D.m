% =========================================================================
%  Drone_AStar_3D_Corrected -- Model StopFcn
%  Post-simulation 3D flight-path analysis + body-fixed 4-view camera rig.
%
%  The 'flight_track' data can arrive either in the base workspace or in
%  the returned Simulink.SimulationOutput 'out' (Single-simulation-output
%  mode), so both locations are checked.
% =========================================================================
ft_data = [];
ft_time = [];

if exist('flight_track', 'var')
    ft = flight_track;
    if isa(ft, 'timeseries')
        ft_data = ft.Data;
        ft_time = ft.Time;
    elseif isstruct(ft) && isfield(ft, 'Data')
        ft_data = ft.Data;
        if isfield(ft, 'Time')
            ft_time = ft.Time;
        end
    end
elseif exist('out', 'var') && isa(out, 'Simulink.SimulationOutput')
    try
        ft = out.flight_track;
        if isa(ft, 'timeseries')
            ft_data = ft.Data;
            ft_time = ft.Time;
        elseif isstruct(ft) && isfield(ft, 'Data')
            ft_data = ft.Data;
            if isfield(ft, 'Time')
                ft_time = ft.Time;
            end
        end
    catch
        ft_data = [];
    end
end

% To Workspace stores vector signals dims-first ([width x 1 x N]);
% reshape to samples-by-width so the plot code sees [N x 4].
if ~isempty(ft_data) && ndims(ft_data) == 3
    ft_data = reshape(ft_data, size(ft_data, 1), []).';
end

if ~isempty(ft_data) && size(ft_data, 2) >= 4
    try
        x_data = ft_data(:, 1);
        y_data = ft_data(:, 2);
        z_data = ft_data(:, 3);

        fig = figure('Name', '3D Flight Path Analysis', 'Color', [0.05 0.07 0.1]);
        ax = axes('Parent', fig, 'Color', [0.09 0.11 0.15], 'XColor', [0.7 0.7 0.7], ...
                  'YColor', [0.7 0.7 0.7], 'ZColor', [0.7 0.7 0.7]);
        hold(ax, 'on'); grid(ax, 'on'); ax.GridColor = [0.3 0.3 0.3];
        view(ax, 3);

        plot3(ax, x_data, y_data, z_data, 'Cyan', 'LineWidth', 2.5, 'DisplayName', 'Drone 3D Flight Trajectory');
        plot3(ax, x_data(1), y_data(1), z_data(1), 'g^', 'MarkerSize', 12, ...
              'MarkerFaceColor', 'g', 'DisplayName', 'Takeoff Zone');
        plot3(ax, x_data(end), y_data(end), z_data(end), 'ro', 'MarkerSize', 12, ...
              'MarkerFaceColor', 'r', 'DisplayName', 'Destination Target');

        xlim(ax, [0, 11]); ylim(ax, [0, 11]); zlim(ax, [0, 11]);
        title(ax, '3D A* Guidance Trajectory Map', 'Color', 'w', 'FontSize', 12, 'FontWeight', 'bold');
        xlabel(ax, 'Spatial X Axis (m)'); ylabel(ax, 'Spatial Y Axis (m)'); zlabel(ax, 'Spatial Z Altitude (m)');
        legend(ax, 'TextColor', 'w', 'Location', 'best');
    catch
        % plotting is best-effort; never fail the sim on cosmetics
    end
end

% -------------------------------------------------------------------------
%  The 4-side view of the drone (FRONT / BACK / LEFT / RIGHT) is provided
%  natively by Simscape Multibody's Mechanics Explorer using its built-in
%  "Four" split-screen layout -- no separate MATLAB figure or MP4 export is
%  needed. The camera layout is applied automatically from the model
%  InitFcn so the four body-side panels are already active when the
%  animation plays.  (The old custom Drone_4View_Rig MP4 recorder has been
%  removed on purpose.)
% -------------------------------------------------------------------------