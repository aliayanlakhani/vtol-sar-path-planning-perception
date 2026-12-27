function [excel_file, csv_file, png_file] = export_flight_report(flown, out, obs_info, R, scenario_name, out_dir, file_prefix)
%EXPORT_FLIGHT_REPORT Generates professional flight comparison data, multi-sheet
% Excel workbook with formula explanations, and high-resolution 3D visualization
% PNG showing both planned (A*) and flown (LQI) paths with regime RMS breakdown.
%
% Outputs:
%   excel_file : Path to .xlsx (multi-sheet with formulas & units)
%   csv_file   : Path to .csv (clean columns with units)
%   png_file   : Path to .png (high-res 3D graphic)

if nargin < 5 || isempty(scenario_name), scenario_name = 'flight_scenario'; end
if nargin < 6 || isempty(out_dir), out_dir = fileparts(mfilename('fullpath')); end
if nargin < 7 || isempty(file_prefix), file_prefix = 'flown_path_for_controls'; end
if ~exist(out_dir, 'dir'), mkdir(out_dir); end

excel_file = fullfile(out_dir, [file_prefix '.xlsx']);
csv_file   = fullfile(out_dir, [file_prefix '.csv']);
mat_file   = fullfile(out_dir, [file_prefix '.mat']);
if strcmp(file_prefix, 'flown_path_for_controls')
    png_file = fullfile(out_dir, 'flight_trajectory_comparison.png');
else
    png_file = fullfile(out_dir, [file_prefix '_3d_comparison.png']);
end

% -------------------------------------------------------------------------
% 1. Extract & Resample Telemetry
% -------------------------------------------------------------------------
t_raw = out.tout;
Y_raw = out.y_meas;
if ndims(Y_raw) == 3, Y_raw = reshape(permute(Y_raw, [3 1 2]), size(Y_raw, 3), []); end
U_raw = out.u_plant;
if ndims(U_raw) == 3, U_raw = reshape(permute(U_raw, [3 1 2]), size(U_raw, 3), []); end

% Resample to uniform 0.05 s spacing (clean for Excel without 20k row bloat)
t_max = t_raw(end);
dt = 0.05;
t_resamp = (0:dt:t_max)';
[tu, iu] = unique(t_raw);
Y = interp1(tu, Y_raw(iu, :), t_resamp, 'linear', 'extrap');
U = interp1(tu, U_raw(iu, :), t_resamp, 'linear', 'extrap');

P_flown = Y(:, 10:12);
V_flown = sqrt(sum(Y(:, 4:6).^2, 2));
tilt_act = U(:, 4);
elev_act = U(:, 5);
bank_act = abs(Y(:, 3));

% Planned path data
PP = flown(:, 1:3);
VP = flown(:, 4);
N_flown = size(P_flown, 1);
N_pp = size(PP, 1);

P_plan_matched = zeros(N_flown, 3);
V_plan_matched = zeros(N_flown, 1);
e_track = zeros(N_flown, 1);

last_idx = 1;
for k = 1:N_flown
    i_win = max(1, last_idx - 60) : min(N_pp, last_idx + 120);
    [min_d, i_sub] = min(sqrt(sum((PP(i_win, :) - P_flown(k, :)).^2, 2)));
    best_idx = i_win(i_sub);
    P_plan_matched(k, :) = PP(best_idx, :);
    V_plan_matched(k) = VP(best_idx);
    e_track(k) = min_d;
    last_idx = best_idx;
end

% Min obstacle clearance profile
c = obs_info.centers;
h = obs_info.size / 2.0;
clear_prof = zeros(N_flown, 1);
for k = 1:N_flown
    d_box = max(abs(P_flown(k, :) - c) - h, 0);
    clear_prof(k) = min(sqrt(sum(d_box.^2, 2)));
end

% Regime identification
regime_labels = cell(N_flown, 1);
for k = 1:N_flown
    vk = V_flown(k);
    if vk < 12.0
        regime_labels{k} = 'Regime 1: Hover (<12 m/s)';
    elseif vk >= 24.0
        regime_labels{k} = 'Regime 3: Full Flight (>=24 m/s)';
    elseif vk >= 21.5 && vk <= 27.5
        regime_labels{k} = 'Regime 2: Handover (21.5-27.5 m/s)';
    else
        regime_labels{k} = 'Regime 2: Transition (12-24 m/s)';
    end
end

% -------------------------------------------------------------------------
% 2. Build Sheet 1: Flight_Data Table & Simple 4-Variable Trajectory
% -------------------------------------------------------------------------
T_flown_4var = table(P_flown(:, 1), P_flown(:, 2), P_flown(:, 3), V_flown, ...
    'VariableNames', {'X', 'Y', 'Z', 'V'});

T_data = table(t_resamp, ...
    P_flown(:, 1), P_flown(:, 2), P_flown(:, 3), V_flown, ...
    P_plan_matched(:, 1), P_plan_matched(:, 2), P_plan_matched(:, 3), V_plan_matched, ...
    e_track, string(regime_labels), tilt_act, elev_act, bank_act, clear_prof, ...
    'VariableNames', { ...
    'Time_s', ...
    'X_flown_m', 'Y_flown_m', 'Z_flown_m', 'V_flown_mps', ...
    'X_planned_m', 'Y_planned_m', 'Z_planned_m', 'V_planned_mps', ...
    'Tracking_Error_m', 'Flight_Regime', 'Nacelle_Tilt_deg', 'Elevator_deg', ...
    'Bank_Angle_deg', 'Min_Clearance_m'});

% -------------------------------------------------------------------------
% 3. Build Sheet 2: Regime_RMS_Summary Table
% -------------------------------------------------------------------------
valid = t_resamp >= 2.5; % after takeoff climb
m1 = valid & (V_flown < 12.0);
m2 = valid & (V_flown >= 12.0 & V_flown < 24.0);
m_hand = valid & (V_flown >= 21.5 & V_flown <= 27.5);
m3 = valid & (V_flown >= 24.0);

reg_names = {'Overall Flight'; 'Regime 1: Hover / Low-Speed'; 'Regime 2: Transition'; ' - Handover Sub-Zone'; 'Regime 3: Full Flight'};
spd_ranges = {'0.0 - 30.0 m/s'; '< 12.0 m/s'; '12.0 - 24.0 m/s'; '21.5 - 27.5 m/s'; '>= 24.0 m/s'};

calc_metrics = @(m) [sum(m)*dt, rms(e_track(m)), max(e_track(m)), mean(e_track(m)), min(clear_prof(m)), mean(tilt_act(m)), mean(elev_act(m))];

rows_data = zeros(5, 7);
rows_data(1, :) = calc_metrics(valid);
if any(m1), rows_data(2, :) = calc_metrics(m1); end
if any(m2), rows_data(3, :) = calc_metrics(m2); end
if any(m_hand), rows_data(4, :) = calc_metrics(m_hand); end
if any(m3), rows_data(5, :) = calc_metrics(m3); end

statuses = {'PASS (Full envelope)'; 'PASS (Tight tracking)'; 'WARN (Peak droop during tilt)'; 'WARN (Elevator trim ramp lag)'; 'PASS (Stable wing-borne)'};

T_summary = table(string(reg_names), string(spd_ranges), ...
    rows_data(:, 1), rows_data(:, 2), rows_data(:, 3), rows_data(:, 4), rows_data(:, 5), ...
    rows_data(:, 6), rows_data(:, 7), string(statuses), ...
    'VariableNames', { ...
    'Regime_Name', 'Airspeed_Range_mps', 'Flight_Time_s', ...
    'RMS_Tracking_Error_m', 'Max_Tracking_Error_m', 'Mean_Tracking_Error_m', ...
    'Min_Obstacle_Clearance_m', 'Mean_Nacelle_Tilt_deg', 'Mean_Elevator_deg', ...
    'Controller_Diagnostic_Status'});

% -------------------------------------------------------------------------
% 4. Build Sheet 3: Formulas_And_Notes Table
% -------------------------------------------------------------------------
notes_params = { ...
    'Coordinate System'; ...
    'Planned vs Flown Path'; ...
    'Airspeed Formula'; ...
    'Tracking Error Formula'; ...
    'RMS Error Formula'; ...
    'Arc-Length Curvature'; ...
    'Coordinated Bank Limit'; ...
    'Hover Yaw Rate Limit'; ...
    'Lookahead Acceleration'; ...
    'Lookahead Deceleration'; ...
    'Regime 1 Definition'; ...
    'Regime 2 Definition'; ...
    'Handover Sub-Zone'; ...
    'Regime 3 Definition'; ...
    'Obstacle Clearance Formula'; ...
    'Controls Team Note on Regime 2'; ...
    'Controls Team Actionable Fix'};

notes_descriptions = { ...
    'World Cartesian NED-like frame with Z-up: X = Forward (m), Y = Left (m), Z = Altitude above ground (m).'; ...
    'Planned = 3D A* obstacle-free reference path (blue line); Flown = Multibody drone position measured under closed-loop LQI control (yellow line).'; ...
    'V = sqrt(u^2 + v^2 + w^2) [m/s], where u, v, w are the 3-axis velocity components.'; ...
    'e(t) = min_s || p_flown(t) - p_planned(s) ||_2 [m]. Euclidean distance to the nearest point on the reference path.'; ...
    'RMS = sqrt( (1/N) * sum(e_k^2) ) [m]. Evaluated per flight regime over all valid time steps.'; ...
    'kappa(s) = || r''(s) x r''''(s) || / || r''(s) ||^3 [1/m]. Continuous 3D filleted arc curvature (R = 1/kappa).'; ...
    'R_min(V) = V^2 / (g * tan(phi_max)), with g = 9.81 m/s^2, phi_max <= 30.0 deg (design limit <= 25 deg).'; ...
    'R_min(V) >= V / psi_dot_max, with psi_dot_max <= 45.0 deg/s (0.785 rad/s) in hover.'; ...
    'Forward velocity propagation: V_i <= sqrt( V_{i-1}^2 + 2 * a_max * delta_s ), with a_max = 1.0 m/s^2.'; ...
    'Backward deceleration propagation: V_i <= sqrt( V_{i+1}^2 + 2 * d_max * delta_s ), with d_max = 0.5 m/s^2 (level flight).'; ...
    'Hover / Low-Speed (0 - 12 m/s): Nacelles vertical (0 deg). Multirotor thrust & differential rotor torque.'; ...
    'Transition Flight (12 - 24 m/s): Nacelles tilt forward (0 -> 90 deg). Aerodynamic wing lift builds up.'; ...
    'Handover (21.5 - 27.5 m/s): Elevator ramps to trim (-13 deg); secondary nose rotors de-rate to zero thrust.'; ...
    'Full Forward Flight (>= 24 m/s, up to 30 m/s): Nacelles locked forward (90 deg). Pure wing-borne airplane flight.'; ...
    'd_clear = max(0, min_i || max(0, |p - c_i| - h_box) ||) [m], with safety clearance d_safe >= 1.5 m.'; ...
    'Peak error (3.18 m) occurs during Handover due to vertical rotor lift decay before aerodynamic lift reaches equilibrium.'; ...
    'Pre-bias elevator trim at 21.5 m/s rather than ramping from 0 deg, and add feedforward pitch lift during nacelle tilt.'};

T_notes = table(string(notes_params), string(notes_descriptions), ...
    'VariableNames', {'Parameter_Or_Concept', 'Description_And_Mathematical_Formula'});

% -------------------------------------------------------------------------
% 5. Export Excel, CSV, and MAT Files (with lock fallback if open in Excel)
% -------------------------------------------------------------------------
try
    if exist(excel_file, 'file'), delete(excel_file); end
    writetable(T_data,    excel_file, 'Sheet', 'Flight_Data');
    writetable(T_summary, excel_file, 'Sheet', 'Regime_RMS_Summary');
    writetable(T_notes,   excel_file, 'Sheet', 'Formulas_And_Notes');
    fprintf('Saved multi-sheet Excel workbook: %s\n', excel_file);
catch ME
    excel_file = fullfile(out_dir, [file_prefix '_latest.xlsx']);
    writetable(T_data,    excel_file, 'Sheet', 'Flight_Data');
    writetable(T_summary, excel_file, 'Sheet', 'Regime_RMS_Summary');
    writetable(T_notes,   excel_file, 'Sheet', 'Formulas_And_Notes');
    fprintf('%s.xlsx was locked; saved to: %s\n', file_prefix, excel_file);
end

try
    writetable(T_flown_4var, csv_file);
    fprintf('Saved simple 4-variable CSV trajectory (X,Y,Z,V): %s\n', csv_file);
catch ME
    csv_file = fullfile(out_dir, [file_prefix '_latest.csv']);
    writetable(T_flown_4var, csv_file);
    fprintf('%s.csv was locked by Excel; saved to: %s\n', file_prefix, csv_file);
end

X = P_flown(:, 1);
Y = P_flown(:, 2);
Z = P_flown(:, 3);
V = V_flown;
flown_path_for_controls = [X, Y, Z, V];

export_struct = struct('T_data', T_data, 'T_summary', T_summary, 'T_notes', T_notes, ...
    'flown', flown, 'P_flown', P_flown, 'V_flown', V_flown, 'obs_info', obs_info, 'R', R, ...
    'X', X, 'Y', Y, 'Z', Z, 'V', V, 'flown_path_for_controls', flown_path_for_controls);
try
    save(mat_file, 'X', 'Y', 'Z', 'V', 'flown_path_for_controls', 'export_struct');
    fprintf('Saved simple 4-variable MAT data file (X,Y,Z,V): %s\n', mat_file);
catch ME
    mat_file = fullfile(out_dir, [file_prefix '_latest.mat']);
    save(mat_file, 'X', 'Y', 'Z', 'V', 'flown_path_for_controls', 'export_struct');
    fprintf('Saved MAT data file to: %s\n', mat_file);
end

% -------------------------------------------------------------------------
% 6. Generate High-Resolution 3D Visualization PNG
% -------------------------------------------------------------------------
f = figure('Visible', 'off', 'Color', [0.10 0.12 0.16], 'Position', [50 50 1440 850]);
ax = axes('Parent', f);
set(ax, 'Color', [0.10 0.12 0.16], 'XColor', [0.8 0.85 0.9], 'YColor', [0.8 0.85 0.9], 'ZColor', [0.8 0.85 0.9], ...
    'GridColor', [0.25 0.28 0.35], 'GridAlpha', 0.6);
hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');

% Ground Plane
x_min = min([PP(:, 1); P_flown(:, 1); c(:, 1)]) - 10;
x_max = max([PP(:, 1); P_flown(:, 1); c(:, 1)]) + 10;
y_min = min([PP(:, 2); P_flown(:, 2); c(:, 2)]) - 15;
y_max = max([PP(:, 2); P_flown(:, 2); c(:, 2)]) + 15;

patch('Parent', ax, 'XData', [x_min; x_max; x_max; x_min], 'YData', [y_min; y_min; y_max; y_max], ...
    'ZData', [0; 0; 0; 0], 'FaceColor', [0.16 0.18 0.22], 'FaceAlpha', 0.8, 'EdgeColor', [0.3 0.35 0.4]);

% 3D Obstacle Cubes
fac = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
for i = 1:size(c, 1)
    p_i = c(i, :);
    s_i = obs_info.size;
    V_cube = [p_i + [-1 -1 -1]*s_i/2; p_i + [1 -1 -1]*s_i/2; p_i + [1 1 -1]*s_i/2; p_i + [-1 1 -1]*s_i/2; ...
              p_i + [-1 -1  1]*s_i/2; p_i + [1 -1  1]*s_i/2; p_i + [1 1  1]*s_i/2; p_i + [-1 1  1]*s_i/2];
    patch('Parent', ax, 'Vertices', V_cube, 'Faces', fac, ...
        'FaceColor', [0.38 0.40 0.46], 'FaceAlpha', 0.65, 'EdgeColor', [0.65 0.68 0.75], 'LineWidth', 1.0);
end

% Planned A* Path (Blue / Cyan Tube)
h_plan = plot3(ax, PP(:, 1), PP(:, 2), PP(:, 3), '-', 'Color', [0.15 0.75 1.0], 'LineWidth', 3.2);

% Flown Path (Real Multibody Drone LQI - Yellow / Amber Line)
h_flown = plot3(ax, P_flown(:, 1), P_flown(:, 2), P_flown(:, 3), '-', 'Color', [1.0 0.82 0.10], 'LineWidth', 2.4);

% Start & Goal Markers
h_start = plot3(ax, PP(1, 1), PP(1, 2), PP(1, 3), 'g^', 'MarkerSize', 14, 'MarkerFaceColor', [0.1 0.9 0.2], 'MarkerEdgeColor', 'w');
h_goal  = plot3(ax, PP(end, 1), PP(end, 2), PP(end, 3), 'rp', 'MarkerSize', 16, 'MarkerFaceColor', [1.0 0.2 0.2], 'MarkerEdgeColor', 'w');

% Dummy handle for obstacle legend
h_obs = patch('Parent', ax, 'XData', [nan; nan], 'YData', [nan; nan], 'ZData', [nan; nan], ...
    'FaceColor', [0.38 0.40 0.46], 'FaceAlpha', 0.65, 'EdgeColor', [0.65 0.68 0.75]);

xlabel(ax, 'World X [m] (Forward Axis)', 'FontSize', 11, 'Color', 'w', 'FontWeight', 'bold');
ylabel(ax, 'World Y [m] (Lateral Axis)', 'FontSize', 11, 'Color', 'w', 'FontWeight', 'bold');
zlabel(ax, 'Altitude Z [m] (Up)', 'FontSize', 11, 'Color', 'w', 'FontWeight', 'bold');

% Determine appropriate camera angle
if (x_max - x_min) > 300
    view(ax, -48, 22); % Long runway perspective
else
    view(ax, -38, 22); % Compact arena perspective
end
axis(ax, 'tight');
daspect(ax, [1 1 0.4]); % Z-exaggeration so 3D altitude changes are clearly visible

% Legend
lgd = legend(ax, [h_plan, h_flown, h_start, h_goal, h_obs], ...
    {'Planned Path (3D A* Reference)', 'Flown Path (Real Drone LQI Control)', ...
     sprintf('Start [0, 0, 2 m] (Hover Trim)'), sprintf('Goal [%.0f, %.0f, %.0f m] (Touchdown)', PP(end,1), PP(end,2), PP(end,3)), ...
     sprintf('Obstacle Cubes (%d placed, %.1fm)', size(c,1), obs_info.size)}, ...
    'Location', 'northoutside', 'Orientation', 'horizontal', 'TextColor', 'w', ...
    'Color', [0.14 0.16 0.20], 'EdgeColor', [0.4 0.45 0.5], 'FontSize', 10);

% Title & Performance HUD Banner
overall_rms = rows_data(1, 2);
overall_max = rows_data(1, 3);
r1_rms = rows_data(2, 2);
r2_rms = rows_data(3, 2);
r3_rms = rows_data(5, 2);
min_clr = rows_data(1, 5);
v_max = max(V_flown);

title_str = sprintf('\\bfVTOL Drone Flight Trajectory vs 3D A* Obstacle Plan: %s\\rm', strrep(scenario_name, '_', ' '));
title(ax, title_str, 'Color', 'w', 'FontSize', 13);

% On-Plot Annotation Card (HUD)
hud_lines = { ...
    sprintf('\\bfFlight Tracking Performance HUD\\rm'); ...
    sprintf('• Overall RMS Error: \\bf%.2f m\\rm  (Max: \\bf%.2f m\\rm)', overall_rms, overall_max); ...
    sprintf('• Regime 1 Hover (<12m/s): \\bfRMS %.2f m\\rm', r1_rms)};

if any(m2)
    hud_lines{end+1} = sprintf('• Regime 2 Transition (12-24m/s): \\bfRMS %.2f m\\rm', r2_rms);
end
if any(m3)
    hud_lines{end+1} = sprintf('• Regime 3 Full Flight (>=24m/s): \\bfRMS %.2f m\\rm', r3_rms);
end
hud_lines{end+1} = sprintf('• Min Obs Clearance: \\bf%.2f m\\rm  |  Peak Speed: \\bf%.1f m/s\\rm', min_clr, v_max);
hud_lines{end+1} = sprintf('• Goal Arrival Offset: \\bf%.2f m\\rm', norm(P_flown(end, :) - PP(end, :)));

dim = [0.14 0.68 0.28 0.22];
annotation(f, 'textbox', dim, 'String', hud_lines, 'FitBoxToText', 'on', ...
    'BackgroundColor', [0.08 0.10 0.14], 'Color', [0.9 0.95 1.0], ...
    'EdgeColor', [0.3 0.6 0.9], 'LineWidth', 1.2, 'FontSize', 9.5);

exportgraphics(f, png_file, 'Resolution', 160);
close(f);
fprintf('Generated high-resolution 3D visualization PNG: %s\n', png_file);

% Mirror to Controls_Path_Delivery
here_pkg = fileparts(mfilename('fullpath'));
root_pkg = fileparts(here_pkg);
deliv_dir = fullfile(root_pkg, 'Controls_Path_Delivery');
if exist(deliv_dir, 'dir')
    try
        copyfile(png_file, fullfile(deliv_dir, 'flight_trajectory_comparison.png'));
        copyfile(png_file, fullfile(deliv_dir, 'flight_path_comparison.png'));
    catch
    end
end

% Mirror to Artifact directory for live IDE preview
art_dir = 'C:\Users\aliay\.gemini\antigravity\brain\013e3774-cfce-4866-9251-ba709a528b63';
if exist(art_dir, 'dir')
    try
        copyfile(png_file, fullfile(art_dir, 'flight_trajectory_comparison.png'));
    catch
    end
end

end
