========================================================================
  FLIGHT PATHS FOR CONTROLS TEAM (DIRECT DROP-IN FOR RUN_PATH)
========================================================================

HOW TO RUN IN YOUR EXISTING CONTROLS SETUP:

Method 1: Load Planned Trajectory CSV
-------------------------------------
  path = readmatrix('path_multi_regime.csv');
  R = run_path(path, 94, true); % 'true' opens 3D Mechanics Explorer

Method 2: Load Planned Trajectory MAT file
-----------------------------------------
  load('path_multi_regime.mat'); % loads 'path' and 'T'
  R = run_path(path, T, true);

Method 3: Function call (like path_showcase / path_slalom)
---------------------------------------------------------
  [path, T] = path_multi_regime();
  R = run_path(path, T, true);

Flown Trajectory Analysis (What the Drone Actually Flew):
---------------------------------------------------------
  % Load the flown trajectory generated after the run (simple 4 variables only):
  load('flown_path_for_controls.mat'); % loads X, Y, Z, V, and flown_path_for_controls
  % Or from CSV:
  flown = readmatrix('flown_path_for_controls.csv'); % [X, Y, Z, V]

CSV Column Format (Simple 4 Variables Only):
  Col 1: X (World Forward, meters)
  Col 2: Y (World Left, meters)
  Col 3: Z (Altitude Up, meters)
  Col 4: V (Airspeed, m/s)

Files in this folder:
  1. path_multi_regime.csv       - Planned 3-regime corridor: Hover -> Transition -> Full Flight 26 m/s (T = 94 s)
  2. flown_path_for_controls.csv - Actual flown path by real drone (simple 4 columns: X, Y, Z, V)
  3. flown_path_for_controls.mat - Actual flown path (simple 4 variables: X, Y, Z, V)
  4. path_canyon_slalom.csv      - Planned hover regime 30 deg bank slalom test (T = 26 s)
  5. path_dense_minefield.csv    - Planned hover regime 3D dense minefield evasion (T = 25 s)
  6. path_vertical_window.csv    - Planned hover regime vertical aperture penetration (T = 26 s)
  7. path_multi_regime.mat       - Planned trajectory MATLAB variables 'path' and 'T'
  8. path_multi_regime.m         - Plug-in function matching path_slalom.m
  9. flight_path_comparison.png  - 3D graphic showing Planned A* (cyan) vs Flown LQI Drone (yellow)
