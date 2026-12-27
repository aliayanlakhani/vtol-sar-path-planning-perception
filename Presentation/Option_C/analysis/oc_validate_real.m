% Real-drone validation of one Option C mission (writes results/real_check.txt)
here = fileparts(mfilename('fullpath')); addpath(genpath(fileparts(here)));
C = oc_config(); C.sim.live = false;
W = oc_create_world(C, 7); R = oc_run_mission(C, W);
Rr = oc_fly_real_drone(C, W, R, false);
txt = sprintf(['seed 7 | live: %.1f s, x%.2f, clr %.2f/%.2f\n' ...
    'REAL : arrival %.2f m | min clearance %.2f m buildings, %.2f m moving | path err RMS %.2f max %.2f m\n'], ...
    R.time, R.length/R.straight, R.minStatic, R.minDyn, Rr.arrival, Rr.minStatic, Rr.minDyn, rms(Rr.pathErr), max(Rr.pathErr));
fid = fopen(fullfile(fileparts(here), 'results', 'real_check.txt'), 'w'); fprintf(fid, '%s', txt); fclose(fid);
save(fullfile(fileparts(here), 'results', 'real_check.mat'), 'R', 'Rr', 'W');
f = oc_plot_mission(C, W, R, fullfile(fileparts(here), 'results', 'mission_report_real.png'), Rr); close(f);
fprintf('%s', txt);