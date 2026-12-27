%% ======================================================================
%  OPTION C  --  LIVE 3D A* DECISION MAKING IN A DYNAMIC WORLD
%  ----------------------------------------------------------------------
%  PRESS RUN.
%
%  What happens (the same loop that will run on the drone's computer):
%    sensors (front RGB-D camera + AI detector, 360 deg proximity) 10 Hz
%      -> map of buildings / mountains + tracked balloons / birds (Kalman)
%      -> time-aware 3D A* replanning (1 Hz + immediately on conflict)
%      -> shortest smooth path + speed profile inside the controls limits
%      -> flight with the controller (vertical take-off, hover, transition)
%
%  Live window : the planner's view while it flies (what it has mapped,
%                tracked obstacles with predicted motion, current plan).
%  Report      : results/mission_report.png (speed regimes, altitude,
%                clearances, why it replanned).
%
%  Optional: set REAL_DRONE = true to also fly the committed trajectory on
%  the real multibody drone + LQI (Drone_closed_loop) and replay it in
%  Mechanics Explorer with the moving obstacles (takes ~5 min).
%% ======================================================================
clear; clc; close all;
SEED       = 7;        % world layout ([] = new random world every run)
REAL_DRONE = false;    % fly the result on the real multibody plant too

here = fileparts(mfilename('fullpath'));
addpath(genpath(here));
C = oc_config();
W = oc_create_world(C, SEED);

fprintf('World: %d buildings, %d mountains, %d balloons, %d birds. Goal %.0f m away.\n', ...
    sum(strcmp({W.static.type}, 'box')), sum(strcmp({W.static.type}, 'cyl')), ...
    sum(strcmp({W.dyn.type}, 'balloon')), sum(strcmp({W.dyn.type}, 'bird')), norm(W.goal - W.start));

R = oc_run_mission(C, W);                     % live sense -> track -> plan -> fly
oc_print_summary(C, R);

Rr = [];
if REAL_DRONE
    Rr = oc_fly_real_drone(C, W, R, true);
    fprintf('Real multibody drone: arrival %.2f m, min clearance %.2f m (buildings) / %.2f m (moving), path error RMS %.2f m\n', ...
        Rr.arrival, Rr.minStatic, Rr.minDyn, rms(Rr.pathErr));
end
f = oc_plot_mission(C, W, R, fullfile(here, 'results', 'mission_report.png'), Rr);
set(f, 'Visible', 'on');
fprintf('Report saved to results/mission_report.png\n');