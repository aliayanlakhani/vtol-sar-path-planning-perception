function [cfg, scenario_desc] = create_extreme_scenario(scenario_name)
%CREATE_EXTREME_SCENARIO Generates high-difficulty flight environments adhering
% strictly to the 2026-10 flight controller limits specified by the controls team:
%   - Max speed: 30 m/s
%   - Max acceleration: 1.0 m/s^2
%   - Max deceleration: 0.5 m/s^2 (full flight)
%   - Min Turn radius: R >= V^2 / (g * tan(30 deg))  [bank angle <= 30 deg]
%   - Turn rate (hover): 45 deg/s
%   - Regimes: Hover <= 12 m/s, Transition 12..24 m/s, Full Flight >= 24 m/s
%
% Available Scenarios:
%   'canyon_slalom'         - Staggered obstacle towers testing coordinated 30 deg banking & 45 deg/s yaw.
%   'vertical_window'       - Vertical obstacle wall with narrow 3D aperture, followed by low-clearance ceiling dive.
%   'dense_minefield'       - 36+ floating 3D cubes forcing multi-elevation spatial evasion with fresh dynamic seeds.
%   'hairpin_reverse'       - Dead-end corridor testing 0.5 m/s^2 braking and a 180 deg reverse turn into parallel lane.
%   'multi_regime_corridor' - Full 3-regime flight (Hover 0..12 m/s -> Transition 12..24 m/s -> Full Flight 26 m/s -> Deceleration to Hover Landing).
%   'fullflight_corridor'   - High-speed full flight corridor spanning all 3 regimes (alias for multi_regime_corridor).

if nargin < 1 || isempty(scenario_name), scenario_name = 'canyon_slalom'; end

switch lower(scenario_name)
    case 'canyon_slalom'
        scenario_desc = 'Canyon Slalom: Staggered obstacle towers testing 30 deg bank and 45 deg/s yaw limits';
        cfg.grid_size = [65, 31, 20];
        cfg.grid_res  = 1.0;
        cfg.start     = [0; 0; 10];
        cfg.goal      = [62; 0; 10];
        cfg.V_cruise  = 4.5;           % Hover regime (<= 12 m/s)
        cfg.aMax      = 1.0;           % Max accel = 1.0 m/s^2
        cfg.dMax      = 0.5;           % Max decel = 0.5 m/s^2
        cfg.bankMax   = 30.0;          % Max bank = 30 deg (R_min formula)
        cfg.yawRateMax= 45.0;          % Turn rate (hover) = 45 deg/s
        cfg.custom_obstacles = generate_canyon_slalom();
        
    case 'vertical_window'
        scenario_desc = 'Vertical Window & Dive: Climb to narrow 3D aperture, penetrate wall, and dive under low ceiling';
        cfg.grid_size = [55, 25, 24];
        cfg.grid_res  = 1.0;
        cfg.start     = [0; 0; 8];
        cfg.goal      = [50; 0; 6];
        cfg.V_cruise  = 3.5;           % Hover regime
        cfg.aMax      = 1.0;           % Max accel = 1.0 m/s^2
        cfg.dMax      = 0.5;           % Max decel = 0.5 m/s^2
        cfg.bankMax   = 30.0;          % Max bank = 30 deg
        cfg.yawRateMax= 45.0;          % Turn rate (hover) = 45 deg/s
        cfg.custom_obstacles = generate_vertical_window();
        
    case 'dense_minefield'
        scenario_desc = 'Dense 3D Minefield: 36 floating cubes at multi-level elevations';
        cfg.grid_size = [50, 31, 18];
        cfg.grid_res  = 1.0;
        cfg.start     = [0; 0; 8];
        cfg.goal      = [45; 0; 10];
        cfg.num_obstacles = 36;
        cfg.obstacle_size = 2.5;
        cfg.V_cruise  = 3.0;           % Hover regime
        cfg.aMax      = 1.0;           % Max accel = 1.0 m/s^2
        cfg.dMax      = 0.5;           % Max decel = 0.5 m/s^2
        cfg.bankMax   = 30.0;          % Max bank = 30 deg
        cfg.yawRateMax= 45.0;          % Turn rate (hover) = 45 deg/s
        cfg.seed      = 'shuffle';
        
    case 'hairpin_reverse'
        scenario_desc = 'Hairpin Corridor: 180 deg reverse turn with 0.5 m/s^2 deceleration into parallel lane';
        cfg.grid_size = [48, 31, 16];
        cfg.grid_res  = 1.0;
        cfg.start     = [2; -6; 8];
        cfg.goal      = [4; 6; 8];
        cfg.V_cruise  = 3.0;           % Hover regime
        cfg.aMax      = 1.0;           % Max accel = 1.0 m/s^2
        cfg.dMax      = 0.5;           % Max decel = 0.5 m/s^2
        cfg.bankMax   = 30.0;          % Max bank = 30 deg
        cfg.yawRateMax= 45.0;          % Turn rate (hover) = 45 deg/s
        cfg.custom_obstacles = generate_hairpin_corridor();
        
    case {'multi_regime_corridor', 'fullflight_corridor'}
        scenario_desc = 'Multi-Regime Corridor: Full 3-regime flight (Hover 0..12 m/s -> Transition 12..24 m/s -> Full Flight 26 m/s -> Deceleration to Hover Landing)';
        cfg.grid_size = [350, 25, 16]; % 1400 m x 100 m x 64 m bounds
        cfg.grid_res  = 4.0;
        cfg.origin_x  = 0.0;
        cfg.origin_y  = -50.0;
        cfg.origin_z  = 0.0;
        cfg.start     = [8; 0; 8];
        cfg.goal      = [1340; 0; 8];
        cfg.V_cruise  = 26.0;          % Full flight regime (24..30 m/s)
        cfg.aMax      = 1.0;           % Max accel = 1.0 m/s^2
        cfg.dMax      = 0.5;           % Max decel = 0.5 m/s^2
        cfg.bankMax   = 30.0;          % R_min = V^2/(g*tan(30 deg)) = 119.4 m
        cfg.yawRateMax= 45.0;
        cfg.custom_obstacles = generate_multi_regime_corridor();
        
    otherwise
        error('Unknown scenario: %s. Use canyon_slalom, vertical_window, dense_minefield, hairpin_reverse, or multi_regime_corridor.', scenario_name);
end

end

function obs = generate_canyon_slalom()
% Staggered towers alternating on left and right (+-3.5 m from centerline)
centers = [];
x_pos = [14, 22, 30, 38, 46, 54];
y_pos = [ 3.5, -3.5,  3.5, -3.5,  3.5, -3.5];
for i = 1:numel(x_pos)
    for z = 4:3:16
        centers = [centers; x_pos(i), y_pos(i), z]; %#ok<AGROW>
    end
end
obs.centers = centers;
obs.size = 2.5;
end

function obs = generate_vertical_window()
centers = [];
% Wall 1 at X = 22: solid from y=-10..10, z=0..22, leaving a window at y=0, z=14 (radius 2m)
for y = -10:2:10
    for z = 0:2:22
        if ~(abs(y) <= 2 && abs(z - 14) <= 2)
            centers = [centers; 22, y, z]; %#ok<AGROW>
        end
    end
end
% Wall 2 at X = 36: high ceiling barrier (z >= 9)
for y = -10:2:10
    for z = 9:2:22
        centers = [centers; 36, y, z]; %#ok<AGROW>
    end
end
obs.centers = centers;
obs.size = 2.0;
end

function obs = generate_hairpin_corridor()
centers = [];
% Central dividing wall along Y = 0 from X = 0 to X = 36, full height Z = 0..16
for x = 0:2:36
    for z = 0:2:16
        centers = [centers; x, 0, z]; %#ok<AGROW>
    end
end
% End blocker wall at X = 44 blocking continuing forward
for y = -12:2:12
    for z = 0:2:16
        centers = [centers; 44, y, z]; %#ok<AGROW>
    end
end
obs.centers = centers;
obs.size = 2.0;
end

function obs = generate_multi_regime_corridor()
centers = [];

% 1. Regime 1: Hover Maneuvering Zone (20 - 90 m, V < 12 m/s, nacelles 0 deg):
% Staggered 3D obstacle cubes testing hover maneuverability
centers = [centers; 35,   4.0,  8];
centers = [centers; 60,  -4.0,  9];
centers = [centers; 85,   4.0, 10];

% 2. Regime 2: Transition Corridor (100 - 320 m, 12 <= V < 24 m/s, nacelles 0 -> 90 deg):
% Boundary towers flanking the transition corridor (leaving 24 m wide lane)
for x = 140:60:280
    centers = [centers; x,  12, 12]; %#ok<AGROW>
    centers = [centers; x, -12, 12]; %#ok<AGROW>
end

% 3. Regime 3: Full Forward Flight Skyway (340 - 750 m, V >= 24 m/s, wing-borne):
% High-speed gates (nacelles locked forward at 90 deg, V = 26 m/s, leaving 36 m skyway)
for x = 360:120:720
    centers = [centers; x,  18, 16]; %#ok<AGROW>
    centers = [centers; x, -18, 16]; %#ok<AGROW>
end

% 4. Deceleration & Terminal Approach Zone (800 - 1340 m):
% Deceleration through transition (24 -> 12 m/s) and hover (12 -> 0 m/s)
for x = 850:150:1200
    centers = [centers; x,  12, 12]; %#ok<AGROW>
    centers = [centers; x, -12, 12]; %#ok<AGROW>
end
% Final landing gate markers
centers = [centers; 1300,  6, 8];
centers = [centers; 1300, -6, 8];

obs.centers = centers;
obs.size = 3.5;
end
