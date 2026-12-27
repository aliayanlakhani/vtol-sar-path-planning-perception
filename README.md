# vtol-sar-path-planning-perception

**Autonomous 3D path planning and target perception for an alpine search-and-rescue VTOL drone.**
My work package in the TUM Software Lab 2026 *Virtual Development of Multi-Modal Locomotion Robots*, run with **MathWorks**. The team built a compound tilt-rotor VTOL in Simscape Multibody; I was responsible for **path planning** and **perception**.

Team repository: [andreas-apostolatos/Software-Lab-2026-Virtual-Development-of-Multi-Modal-Locomotion-Robots](https://github.com/andreas-apostolatos/Software-Lab-2026-Virtual-Development-of-Multi-Modal-Locomotion-Robots) (private, access on request). This repository contains only the files I wrote. The drone plant, aerodynamics libraries and the flight controller belong to my teammates and the course and are not included, so the Simulink models here need the team project to run end to end.

<p><img src="docs/figures/pp_window_3d.png" width="100%"></p>

*3D A\* reference through two walls: climb through the window in wall 1, dive under the ceiling of wall 2. Marker colour is the planned speed.*

## What I built

```
 Perception                    Planning                                    Control (team)
 RGB + LWIR cameras ──► YOLOv8 ──► geolocated target ┄┄► 3D A* ──► string pulling ──► arc fillets ──► speed profile ──► [X Y Z V] ──► LQI on Simscape plant
                                  (future link)        26-connected   line of sight     d_safe kept     a_max / d_max
```

### Path planning (MATLAB / Simulink)
- **26-direction 3D A\*** on a voxel grid (`PathPlanning/astar_3d_planner.m`), upgraded from a 2D 8-direction baseline so the drone can climb and dive over obstacles.
- **Continuous clearance guarantee:** obstacles are inflated by `d_safe = 1.5 m` and every segment is checked against the exact box distance, not only the grid cells.
- **Flyable trajectory:** string pulling with line-of-sight checks, then **arc fillets** at each corner whose setback shrinks by 25 % per iteration until the arc keeps `d_safe`.
- **Speed profile:** forward/backward pass with curvature-limited turn speed, `a_max` and `d_max`, so the drone brakes before curves and stops exactly at the goal.
- **Simulink integration:** the `[X, Y, Z, V]` reference drives the team's gain-scheduled LQI controller on the multibody plant (`PathPlanning/Drone_AStar_3D_Corrected.slx`, `run_astar_closed_loop.m`).
- **Test scenarios:** random obstacle worlds, dense minefield, canyon slalom, vertical window and a 1.34 km multi-regime corridor (`create_extreme_scenario.m`, `build_obstacle_world.m`), plus an exported benchmark package for the controls team (`Delivery_For_Controls_Team/`).
- **Live planner in a dynamic world** (`Presentation/Option_C/`): the map starts empty and is filled by a simulated RGB-D camera and proximity sensor; moving obstacles (birds, balloons) are tracked with one constant-velocity Kalman filter each; a time-aware 3D A\* replans at 1 Hz and immediately when a 10 Hz monitor sees a conflict. Over 20 random worlds: 20/20 goals reached, no collisions, flown path on average about 7 % longer than the straight line. Flying these live trajectories on the real multibody plant does not pass yet (the LQI loses the path in a tight low-speed manoeuvre); see the module README.

### Perception
- **Sensor concept:** LWIR thermal camera for body heat in fog, night and snow, RGB camera for context, GNSS/IMU for pose, optional LiDAR. Mounted on the lower fuselage centreline near the centre of gravity.
- **Dual-stream detection** (`Perception/dual_stream_prototype.m`): YOLOv8 runs in parallel on the RGB and thermal streams and returns boxes and pixel centres for each target.
- **Geolocalization:** pixel centre + drone pose → target position on the map, which becomes the planner's goal.

<p><img src="docs/figures/pp_rgb_lwir_streams.png" width="49%"> <img src="docs/figures/pp_sensor_placement.png" width="40%"></p>

## Results

**Planner** (`d_safe = 1.5 m`, measured in MATLAB):

| Scenario | Domain (grid) | Planning time | Path ratio | Min. planned clearance |
|---|---|---|---|---|
| Standard arena, 22 cubes | 30 × 30 × 15 m (1 m) | 8.5 ms median | – | ≥ 1.50 m |
| Dense clutter, 200 cubes | 30 × 30 × 15 m (1 m) | 11.3 ms | – | 1.59 m |
| Dense minefield, 36 cubes | 50 × 31 × 18 m (1 m) | 14.7 ms | 1.11 × | 2.21 m |
| Canyon slalom | 65 × 31 × 20 m (1 m) | 61.9 ms | 1.10 × | 2.25 m |
| Vertical window | 55 × 25 × 24 m (1 m) | 86.1 ms | 1.14 × | 1.53 m |
| Multi-regime corridor | 1400 × 100 × 64 m (4 m) | 1.16 s (offline) | 1.01 × | 2.15 m |

Planning time grows with the number of voxels, not with the number of obstacles.

**Closed loop on the Simscape plant** (`Delivery_For_Controls_Team/MASTER_FLIGHT_BENCHMARKS.csv`):

| Scenario | Path length | Peak speed | RMS tracking error | Min. clearance in flight |
|---|---|---|---|---|
| Canyon slalom | 68 m | 4.8 m/s | 0.30 m | 2.25 m |
| Dense minefield | 50 m | 3.3 m/s | 0.32 m | 1.47 m |
| Vertical window | 57 m | 3.7 m/s | 0.42 m | 0.78 m |
| Multi-regime corridor | 1342 m | 26.0 m/s | 1.01 m | 2.18 m |

In the vertical window dive the drone dipped about 0.76 m below the reference; of the 1.53 m planned clearance, 0.77 m remained, so the wall was cleared. The corridor flight went from hover through transition to 26 m/s and back to rest.

<p><img src="Delivery_For_Controls_Team/03_Hover_Dense_Minefield_3D/hover_dense_minefield_3d_comparison.png" width="100%"></p>

## Status and next steps
Planning and perception were developed in parallel and are **not yet connected**: in all flights the goal comes from the scenario configuration, not from a detection. Next steps are live sensing with replanning, uncertainty cones from a Kalman tracker, and a 4D (space-time) A\* for moving obstacles.

## Running
MATLAB with Simulink, Simscape Multibody and the Computer Vision / Deep Learning toolboxes. Planner only:
```matlab
cd PathPlanning
run_demo_with_obstacles     % random 3D world, A* path, smoothing, speed profile
```
The YOLOv8 weights and test videos are not included (size and licence); `Perception/README_original.md` lists what the prototype expects.
