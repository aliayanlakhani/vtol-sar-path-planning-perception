function C = oc_config()
%OC_CONFIG All Option C parameters in one place (units: m, s, deg).
%
% Drone limits are taken from the controls team (code/control/README.md,
% init_closed_loop.m, 2026-10) and used with a safety factor, exactly as a
% planner on the real drone would: plan inside the envelope, never at its edge.

% ---------------- drone / controller envelope --------------------------
C.drone.p0         = [0 0 2];   % hover operating point of the plant (start)
C.drone.Vhover     = 12;        % hover / low-speed regime:      0 .. 12 m/s
C.drone.Vtrans     = 24;        % transition regime:            12 .. 24 m/s (full flight above)
C.drone.Vmax       = 16;        % planner cruise cap (controller: 45 m/s)
C.drone.Vmin_move  = 4;         % commanded speed right at the inflation boundary
C.drone.aMax       = 1.5;       % planning acceleration  (controller 3, envelope 2.4 m/s^2)
C.drone.dMax       = 2.0;       % planning deceleration  (envelope 3.2 x 0.8 = 2.6 m/s^2 below 18 m/s)
C.drone.bankMax    = 25;        % planning bank          (guidance brakes above 35 deg)
C.drone.yawRateMax = 60;        % planning yaw rate      (controller 90 deg/s)
C.drone.aLatMax    = 2.0;       % m/s^2, lateral acceleration in turns (tight city S-turns at
                                %    4-6 m/s gave > 4 m path error on the real plant at 4.6 m/s^2)
C.drone.climbMax   = 3;         % max climb rate [m/s]
C.drone.Vtakeoff   = 1.5;       % vertical take-off speed [m/s] (hover regime)
C.drone.sinkMax    = 2;         % max sink rate  [m/s]
C.drone.tau        = 0.6;       % closed-loop velocity response time constant [s]
C.drone.radius     = 1.0;       % half span used for collision checks [m]

% ---------------- sensors (mimic the real hardware) ---------------------
% front RGB-D camera (stereo / depth) + AI detector, and 360 deg proximity
C.sens.rate        = 10;        % Hz
C.sens.cam.range   = 60;        % m
C.sens.cam.hfov    = 100;       % deg
C.sens.cam.vfov    = 70;        % deg
C.sens.cam.sigma0  = 0.10;      % m, depth noise at 0 m
C.sens.cam.sigmaK  = 0.01;      % m per m of range (stereo noise grows with range)
C.sens.cam.pd      = 0.95;      % detection probability of the AI detector
C.sens.prox.range  = 20;        % m, 360 deg proximity (radar / lidar ring)
C.sens.prox.sigma  = 0.20;      % m

% ---------------- tracker (moving obstacles) ----------------------------
C.trk.gate         = 6;         % m, association gate
C.trk.qAcc         = 3;         % m/s^2, process noise (manoeuvring birds)
C.trk.maxMiss      = 1.5;       % s without detection before a track is dropped
C.trk.growth       = 0.4;       % m/s, prediction uncertainty growth

% ---------------- planner ----------------------------------------------
C.plan.res         = 2.5;       % m, grid resolution
C.plan.inflate     = 4.0;       % m, = drone radius 1 + real LQI tracking error (max ~3 m measured in
                                %    oc_fly_real_drone at city corners) + margin
C.plan.dynMargin   = 2.0;       % m, extra margin around predicted moving obstacles
C.plan.zmin        = 6;         % m, lowest cruise altitude (vertical take-off from 2 m first)
C.plan.zmax        = 45;        % m, ceiling (airspace limit)
C.plan.vertCost    = 1.4;       % cost factor on vertical motion (energy, regime changes)
C.plan.heurW       = 1.1;       % A* heuristic weight (near-optimal, faster)
C.plan.maxExpand   = 60000;     % node budget per plan
C.plan.period      = 1.0;       % s, regular replanning period (1 Hz)
C.plan.checkPeriod = 0.1;       % s, conflict check of the current plan (10 Hz)
C.plan.conflictT   = 8;         % s, look-ahead of the conflict check
C.plan.latency     = 0.2;       % s, planner compute latency budget
C.plan.clearGain   = 1.4;       % V <= Vmin_move + clearGain * clearance (slow down near obstacles)
C.plan.stopMargin  = 5;         % m, V <= sqrt(2 dMax (sensor range - margin)): always able to
                                %    stop inside space the sensors have already seen
C.plan.goalTol     = 1.5;       % m

% ---------------- simulation -------------------------------------------
C.sim.dt           = 0.05;      % s, flight model step (20 Hz)
C.sim.Tmax         = 120;       % s
C.sim.live         = true;      % live decision-making view
C.sim.liveRate     = 4;         % Hz, refresh of the live view
C.sim.seed         = 1;         % sensor-noise seed (repeatable runs)

% ---------------- mission / world --------------------------------------
C.world.xlim       = [-10 330];
C.world.ylim       = [-50 50];
C.world.zlim       = [0 50];
C.world.goal       = [315 15 12];
C.world.mountainX  = [40 170];   % open country: mountains, balloons (fast cruise)
C.world.cityX      = [185 295];  % city block: buildings (slow, agile hover flight)
C.world.nBuildings = 10;
C.world.nTowers    = 4;
C.world.nBalloons  = 4;
C.world.nBirds     = 6;
end