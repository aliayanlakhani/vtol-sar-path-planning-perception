# Option C – Live 3D A* in a dynamic world

**Run:** open `START_HERE_Option_C.m` and press Run. A live window shows what the planner sees and decides; the report is saved to `results/mission_report.png`.

Option B planned once and followed. Option C is a **live decision maker**: it senses, tracks and replans continuously, like the software that will run on the drone's companion computer.

## Architecture (maps 1:1 to the real drone)

```
 world/       ground truth (simulation only): buildings, mountains, balloons, birds
     ¦
 perception/  front RGB-D camera + AI detector (range 60 m, FOV 100x70°, noise, 95 % detection)
     ¦        360° proximity sensor (20 m). Map starts EMPTY, filled from what is seen.
 tracking/    Kalman filter per moving object (constant velocity), association, birth/death,
     ¦        prediction with growing uncertainty
 planning/    time-aware 3D A*  ? any-angle shortening ? corner smoothing ? speed profile
     ¦        replan 1 Hz + immediately when the 10 Hz monitor sees a conflict
 flight/      controller-consistent flight model (guidance carrot, braking envelope, turn limits)
     ¦
 integration/ real multibody drone + LQI (Drone_closed_loop) flies the committed trajectory,
              Mechanics Explorer replay with the moving obstacles
```

| Folder | Real-drone counterpart |
|---|---|
| `perception/oc_sense.m` | camera driver + detector (YOLO-type) + depth, proximity sensor |
| `tracking/oc_track_update.m`, `oc_predict_tracks.m` | obstacle tracker node |
| `planning/oc_plan.m` (+ helpers) | planner node, output = path `[x y z V]` |
| `mission/oc_run_mission.m` | mission manager / scheduler (rates, replanning triggers) |
| path `[x y z V]` to `setup_closed_loop` | interface to the controls team's controller (unchanged) |

## Why the path is short now (Option B made detours)
1. **Proximity cost removed from A***: B added +5 per cell next to obstacles, so A* preferred long detours. C uses a hard safety margin (`inflate`) and slows down near obstacles instead.
2. **Any-angle shortening** (`oc_shortcut`): grid zig-zag replaced by straight lines between the corners that are really needed.
3. **Corner smoothing** sized by the drone's turn radius instead of a spline through every grid cell.

Result over 20 random worlds: flown path on average **~7 % longer than the straight line** (max 14 %), 20/20 goals reached, no collisions.

## Safety rules built in (what makes it flyable on the real drone)
- Never faster than it can stop inside the space it has already seen: `V = v(2·dMax·(range - 5 m))`.
- Every plan ends with V = 0 ? the drone can always stop inside known space.
- Moving obstacles are checked **in time** (where the bird will be when the drone gets there), with a keep-out radius growing with prediction uncertainty.
- Limits used with margin vs. the controls README: accel 1.5 (3), decel 2 (3.2·0.8), bank 25° (35°), yaw 60°/s (90°/s), lateral accel 2 m/s².
- Vertical take-off in hover to 6 m before cruising; climbs/descends where that is shorter.

All parameters: `config/oc_config.m`.

## Validation on the real multibody drone
`REAL_DRONE = true` in `START_HERE_Option_C.m` (or `analysis/oc_validate_real.m`) flies the committed trajectory on `Drone_closed_loop` + `Drone_plant` (copies in `%TEMP%`, originals never modified) and checks clearance to the moving obstacles at the same timestamps. **Status: not passing yet.** On seed 7 the real drone tracks the committed trajectory for about the first 35 s, then loses it in the final low-speed city manoeuvre (tight turn + descent + climb near the goal) and diverges (`results/real_check.txt`). The live planner's trajectories are flyable by the controller-consistent model, but not yet by the real LQI in that phase. Next step: find the exact manoeuvre that breaks the LQI and add it as a planner limit (or ask the controls team). Keep `REAL_DRONE = false` for demos until this passes.

## Known limits / next steps
- **True in-the-loop replanning on the real plant is not possible yet.** Pausing the closed-loop model and resuming with a new path diverges, because `PathReference/pathProjection` keeps its place on the path in `persistent` variables that are not part of the saved state. **Request to the controls team:** make the path an input signal (fixed size, e.g. 200 × 4, padded) and reset the projection index when a new path arrives (path ID input). Then the planner can stream paths into the running model exactly as on the real drone.
- No occlusion between obstacles in the sensor model; detector misclassification is modelled only as missed detections.
- Planning cruise speed capped at 16 m/s (sensor-range rule); full-flight regime is not used in this world size.