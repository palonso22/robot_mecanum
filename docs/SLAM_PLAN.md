# SLAM search-and-rescue robot: roadmap

## Context

The JAR competition robot (branch `jar_challenge`) needed the judge to hand it a map: it
localized with AMCL on that map and found victims as "objects the LiDAR sees that are not on
the map". The goal now is a robot that needs no map: it builds one itself with SLAM, explores
the maze autonomously, finds the red-box victims, and ignores the false victims (non-red
distractors, small/low objects, noise).

This is the user's first SLAM project, so the plan is staged for learning: each stage works
on its own, can be seen in RViz, and is measured against the simulator's ground truth before
the next one is built on top. Decisions taken with the user:

- **SLAM:** write our own, then compare it with `slam_toolbox` on the same recorded runs.
- **Victim detector:** written from scratch (not ported from `jar_challenge`).
- **No competition interface:** no judge, free topics; evaluation with our own scripts
  against the victim positions in the `.world` files.

Starting point (branch `slam`, commit `0d6f278`): simulator, robot description and
`dockerfiles/container.sh`; builds and runs in container `robot_mecanum_sim`.

## Status

| Stage | State |
|---|---|
| 0. Inputs and odometry baseline | done: [notes/stage0_odometry_baseline.md](../notes/stage0_odometry_baseline.md) |
| 1. Occupancy grid mapping with known poses | done: [notes/stage1_mapping.md](../notes/stage1_mapping.md) |
| 2. Scan matching (LiDAR odometry) | done: [notes/stage2_scan_matching.md](../notes/stage2_scan_matching.md) |
| 3. Pose graph and loop closure | done, ROS node replayed and run live (known issue: front-end jumps at turns, regression on `maze1_ideal`): [notes/stage3_pose_graph.md](../notes/stage3_pose_graph.md) |
| 4. Compare with slam_toolbox | not started |
| 5. Navigation and frontier exploration | done, `ideal` wheels: Nav2 on the live map, frontier explorer maps maze_1 and maze_3 on its own and returns to the start: [notes/stage5_navigation_exploration.md](../notes/stage5_navigation_exploration.md) |
| 6. Victim detection | Done: detector, tracker and live node with camera + LiDAR fusion (live: 7/8 victims over 3 worlds, 0 false; the miss seen from one viewpoint only); navigation in the box worlds with our own LiDAR-checked navigator: [notes/stage6_victim_detection.md](../notes/stage6_victim_detection.md) |
| 7. Mission | 7a (inspection) done: 8/8 victims, 0 false, 0 blocked on maze_1/2/3; 7b (camera coverage) done: 97-99 % of the floor seen, 10/10 victims on maze_1-4; 7c done: ICP fix (maze_3's drift: 12.9 -> 0.5 cm victim error), victims follow loop closures, time limit and `expected_victims` tested live, 10/10 victims, 0 false, home in 155-168 s: [notes/stage7_mission.md](../notes/stage7_mission.md) |
| 8. Evaluation on many mazes, tuning | started: plan agreed (generator, metrics, baseline, offline tuning, check on unseen mazes) |

## What the simulator gives us (verified)

| Input | Details |
|---|---|
| `/scan` | 2D LiDAR, 1080 rays over 360°, 5 Hz, 0.05–12 m, σ ≈ 5 mm, frame `laser_link` (0.043 m forward, 0.181 m high, yawed 180°) |
| `/odom` + TF `odom→base_footprint` | Wheel-encoder odometry (`wheel_state_odometry.py`). Drift and slip are configurable with `motion_profile:=ideal|stress` and `motion_bias:=true` |
| `/imu/data` | 10 Hz, gyro σ ≈ 0.0087 rad/s |
| `/cam_1/color/image_raw`, `/cam_1/depth/image_raw` (+ `camera_info`) | RGB-D camera, 30 Hz, 0.057 m forward; color sensor 25 mm left of depth |
| `/ground_truth/odom` | True pose. **Only for evaluation**, never used by the robot |
| Worlds | `maze_{1,2}_6x5`, `maze_{3,4}_6x6`, `laberinto_simple`, each with a `_victimas` variant (`cuadrado_rojo_*` victims, `cuadrado_azul_*` distractors) and a ground-truth `.pgm` map of the walls in `yahboom_rosmaster_gazebo/maps/` |

Packages: `slam_toolbox`, `robot_localization`, `nav2_bringup` are installable with apt in
the container; `explore_lite` is not available for Humble (we write our own explorer).
Nav2 planner/controller (`nav2_smac_planner`, Regulated Pure Pursuit), `cv_bridge`, OpenCV
4.5, numpy, scipy are already installed.

## Architecture

```
/scan, /odom (TF) ─► mecanum_slam ─► /map, TF map→odom, /slam/graph (markers)
                         ▲  (or slam_toolbox, chosen by launch arg; never both)
                         │ keyframe ids
/cam_1 color+depth ─► sar_perception ─► /sar/candidates, /sar/victims ─► sar_mission
/map ─► sar_exploration ─► next goal (frontier / camera coverage) ─► sar_mission
sar_mission ─► navigate_to_pose (Nav2, global costmap = our /map) ─► /cmd_vel
```

Same pattern as `jar_challenge` (it worked well): each package = thin ROS node + algorithm
modules with **no ROS imports**, unit-tested with pytest on synthetic data, all tunables in a
YAML file.

Repository layout on `slam`:

```
src/mecanum_slam/      own SLAM: se2.py, grid.py, icp.py, pose_graph.py, loop_closure.py, slam.py, slam_node.py
src/sar_bringup/       launch (sim + slam:=own|toolbox + nav2 + rviz), nav2.yaml, slam_toolbox.yaml, rviz configs
src/sar_exploration/   frontiers.py, coverage.py, explorer_node.py
src/sar_perception/    red.py, geometry.py, tracker.py, perception_node.py
src/sar_mission/       mission.py (state machine), mission_node.py
tools/eval/            ate.py, map_quality.py, victims.py (recording: sar_bringup record_run)
worlds/                extra practice worlds (copied from jar_challenge practica/mundos)
notes/                 one note per experiment (README convention)
```

## Stages

Each stage ends with something visible in RViz and a number measured against ground truth.

### Stage 0 — Inputs and baseline (1–2 days)

Learn the inputs before writing SLAM.

- `sar_bringup/launch/sim.launch.py`: wraps `jar_bringup/sim.launch.py` with RViz config
  showing `/scan`, odom vs `/ground_truth/odom`, TF tree.
- `sar_bringup record_run` (`ros2 run sar_bringup record_run`, or `record:=true` in the
  launch): records a rosbag of `/scan /odom /tf /tf_static /imu/data /ground_truth/odom ...`
  while you drive with teleop (`jar_bringup` keyboard teleop); the camera only with
  `camera:=true`.
- Record 3 bags on `maze_1_6x5` (ideal profile, stress profile, stress + motion_bias), each
  with one full loop of the maze (needed later to test loop closure).
- `tools/eval/ate.py`: aligns an estimated trajectory with ground truth (2D Umeyama/Kabsch),
  prints ATE (RMSE of positions) and RPE (error per metre / per second), plots both.

**Result:** odometry drift numbers per profile. This is the baseline every SLAM version must
beat.

### Stage 1 — Occupancy grid mapping with known poses (2–3 days)

The "mapping" half of SLAM, in isolation.

- `grid.py`: log-odds occupancy grid (5 cm cells). Each scan: transform endpoints to the
  world with the robot pose, ray-cast each beam (vectorised Bresenham / sampled points in
  numpy), add `l_free` along the ray and `l_occ` at the hit; clamp log-odds; skip max-range
  beams for occupancy but still clear along them. Grid grows when the robot leaves its bounds.
- Run it offline on the Stage 0 bags twice: with `/ground_truth/odom` poses (perfect map) and
  with `/odom` poses (shows how drift smears walls).
- `tools/eval/map_quality.py`: compare a map with the world's `.pgm` (after aligning origins):
  occupied-cell precision/recall within 1 cell, and IoU of free space.

**Result:** a clean map from ground-truth poses and a visibly smeared one from odometry.
This shows why the pose must be estimated, which is the point of SLAM.

### Stage 2 — Scan matching: LiDAR odometry (3–5 days)

The "localization" half: correct the pose by aligning scans.

- `se2.py`: 2D pose math (compose, invert, transform points, angle wrap).
- `icp.py`: point-to-line ICP with `scipy.spatial.cKDTree`: initial guess from odometry,
  reject correspondences farther than a gate that shrinks per iteration, solve the linearised
  least squares, stop on small update. Return pose, covariance estimate (from the Hessian) and
  a fitness score (inlier ratio, mean residual) so bad matches can be rejected.
- Match each new scan against a **local submap** (points of the last N keyframes), not just
  the previous scan, which drifts much less.
- Keyframes: add one when the robot moved > 0.25 m or turned > 0.3 rad.
- If ICP fitness is bad (featureless corridor, too few points), fall back to odometry for
  that step and log it.
- `slam_node.py` (first version): subscribes `/scan`, looks up `odom→base_footprint` at the
  scan stamp, publishes TF `map→odom` (so `odom→base` stays smooth), `/map` (OccupancyGrid,
  reliable + transient local, ~1 Hz), `/slam/pose`.

**Result:** ATE clearly below odometry on the stress bags; walls stay sharp locally. Without
loop closure the error still grows over a long loop, which motivates Stage 3.

### Stage 3 — Pose graph and loop closure (5–7 days)

What makes it real SLAM: fixing accumulated drift when the robot revisits a place.

- `pose_graph.py`: nodes = keyframe poses (x, y, θ); edges = relative pose + information
  matrix (from ICP covariance; odometry edges with a looser one). Optimise with Gauss–Newton
  on SE(2): build the sparse Hessian (`scipy.sparse`), fix the first node, solve with
  `scipy.sparse.linalg.spsolve`, iterate until the update is small. Add a robust kernel
  (Huber) so one wrong loop closure cannot bend the whole map.
- `loop_closure.py`: for each new keyframe, candidates = old keyframes within ~2 m of the
  current estimate and > 20 keyframes back. Verify each with ICP from a coarse grid of initial
  guesses (or a correlative search on a low-res grid, then ICP) and accept only with good
  fitness and consistent overlap. Add the accepted edge and re-optimise.
- After optimisation, **rebuild the grid** from the stored keyframe scans at their corrected
  poses (keyframe scans are kept in memory; a 10-minute run is ~1–2 k keyframes, fine).
- `/slam/graph`: MarkerArray with nodes, odometry edges and loop-closure edges in different
  colours, which helps a lot in understanding what the optimiser does.
- Expose keyframe ids and an "optimised" event so perception can re-anchor victims (Stage 6).

**Result:** on the full-loop bags the map closes (no doubled walls) and ATE drops further;
`map_quality.py` approaches the ground-truth-pose map from Stage 1.

### Stage 4 — Compare with slam_toolbox (1–2 days)

- `sar_bringup/config/slam_toolbox.yaml` (online async, `base_frame: base_footprint`,
  `scan_topic: /scan`, resolution 0.05) and launch arg `slam:=own|toolbox`.
- Replay each Stage 0 bag through both (`ros2 bag play --clock`, `use_sim_time:=true`),
  record `map→base` poses and the final map, run `ate.py` and `map_quality.py` on both.
- Note per profile: ATE, RPE, map precision/recall, CPU usage, how loop closures behave.
- Write the result to `notes/` (README convention: one note per experiment).

**Result:** a table "own vs slam_toolbox" on identical data. Decide which SLAM the rest of
the robot runs on by default (both must stay selectable).

*Done 2026-12-04, during Stage 8 ([notes/stage4_slam_toolbox.md](../notes/stage4_slam_toolbox.md)):
live on generated mazes 2-4 with odometry drift (`odom_drift:=0..3`) instead of the Stage 0
bags. Launch arg `slam_type:=own|toolbox`. slam_toolbox's default loop closure matched
look-alike maze cells (1-3 m errors, 9/9 runs failed); with stricter, nearer loop search it
completes every mission at mean 5-10 / max 9-31 cm, against our 1-2 / ≤ 8 cm. Ours stays the
default. CPU use not measured.*

### Stage 5 — Navigation and frontier exploration on the live map (4–5 days)

- `sar_bringup/config/nav2.yaml` and launch: `planner_server` (Smac 2D,
  `allow_unknown: true`), `controller_server` (Regulated Pure Pursuit), `behavior_server`,
  `bt_navigator`, lifecycle manager. **No `map_server`, no AMCL**: the global costmap's
  static layer subscribes to our `/map`, and `map→odom` comes from SLAM. Test first by
  sending goals from RViz.
- `frontiers.py`: frontier cells = free cells next to unknown; group them
  (`scipy.ndimage.label`, 8-connectivity); drop clusters smaller than the robot width; score
  each = information gain (cluster size) − λ · path cost (Dijkstra/BFS on the map inflated by
  the robot radius); goal = reachable free cell nearest to the cluster centroid.
- `explorer_node.py`: recomputes frontiers on each map update (the map grows, so nothing may
  assume a fixed size or origin), blacklists goals that failed or timed out, and reports
  "mapping complete" when no reachable frontier is left.

**Result:** the robot maps a whole maze on its own with no map given; check coverage with
`map_quality.py` and that it never collides (minimum distance to walls from ground truth).

### Stage 6 — Victim detection that ignores false victims (5–7 days)

New detector, built on the RGB-D camera plus the SLAM map. Each gate below targets one kind
of false victim:

| Stage | Method | Rejects |
|---|---|---|
| 1. Colour | HSV red mask (two hue bands around 0°/180°, minimum saturation/value), morphological opening, connected components, minimum area | Blue/yellow/green/gray distractors, background |
| 2. Whole object | Drop blobs touching the image border (partial view) | Wrong size/position from half-seen boxes |
| 3. 3D position | Median depth of the blob's pixels (depth image registered to the colour camera with both `camera_info`s + TF, accounting for the 25 mm offset); back-project the blob → point in camera frame → `map` via TF at the image stamp | — |
| 4. Physical size | Width/height in metres = pixels × depth / focal length; must match a 0.25 m box (± tolerance); blob bottom near the floor; range 0.4–2.5 m; fill ratio of the bounding box high (solid face) | Small/low distractors, red reflections, far noisy detections |
| 5. Map consistency | The estimated centre must lie on/next to occupied cells of the SLAM map (the LiDAR also sees a real 0.25–0.3 m box) | "Floating" detections with no physical object |
| 6. Multi-view confirmation | `tracker.py`: associate detections within 0.35 m in `map`; confirm only after ≥ N detections from ≥ 2 viewpoints ≥ 0.3 m apart, with small spread | One-off false positives, lighting artefacts |

- Keep **candidates** (seen, unconfirmed) separate from **victims** (confirmed). The mission
  sends the robot to inspect a candidate up close (about 1 m, facing it) when the evidence is
  ambiguous.
- Log why each candidate was rejected (which gate failed) and publish candidate/victim markers
  in different colours, which is essential for tuning.
- **Anchoring to SLAM:** with our own SLAM, store each detection relative to the keyframe it
  was seen from; when the pose graph is re-optimised (loop closure), recompute victim positions
  from the corrected keyframes so they move with the map instead of staying where drift put
  them. With slam_toolbox, fall back to positions in `map`.
- Unit tests with synthetic images (draw red/blue squares at known depths) for colour, size
  and tracker logic.

### Stage 7 — Mission: explore, search, confirm, return (3–4 days)

Goal: all 8 victims on maze_1/2/3 live, 0 false (Stage 6: 7/8, the miss seen from one
viewpoint only), back at the start, also when a time limit runs out.

- `sar_mission/mission.py`: a step function, no ROS (inputs → one action), unit-tested with
  fake inputs; `mission_node.py` wraps it and replaces `explorer_node` in mission runs
  (the explorer stays for Stage 5 runs; `frontiers.py` is reused). Each step, in priority
  order: time almost up → `RETURNING`; mapping not finished → `MAPPING` (frontiers);
  something to inspect → `INSPECTING`; floor the camera hasn't seen → `SEARCHING`;
  otherwise `RETURNING` → `DONE`, with a summary in the log.
- **7a, inspection** (first: it fixes the known miss). **After mapping**, nearest first.
  Perception publishes what needs a look on `/sar/to_inspect` (PoseArray): unconfirmed red
  candidates, and LiDAR proposals **only where the camera has never looked** (needs 7b's
  seen grid). Inspection pose: a free cell 0.8–1.5 m from the box, line of sight on the map,
  ≥ 0.3 m from the box's existing viewpoints (a new view for gate 6), facing it. On arrival
  wait ~2 s of frames; not settled → one more pose, then report it "unconfirmed".
- **7b, camera coverage** (`sar_perception/coverage.py`, no ROS): frontier exploration
  finishes when the LiDAR has seen everything, but the camera sees only ~2 m within its 60 deg
  field of view. **Seen grid from the depth image**: per image column (~40 a frame), the
  nearest depth at box height (0-0.30 m) is how far the camera sees that way; the floor cells
  along that ray up to it (at most ~2 m, the field of view narrowed by half a box: the
  detector rejects boxes touching the border) are seen. Computed in perception with each
  frame's exact pose, kept in fixed map coordinates, published as `/sar/seen`. "Floor that
  matters": free cells where a box's centre could stand (>= ~0.13 m from walls).
  **SEARCHING** after mapping and its inspections: candidate poses (cells with room to turn,
  headings every 30 deg), the one with the most unseen floor per metre driven; drive there,
  face that way; candidates found meanwhile are inspected as usual. Done at 95 % of that
  floor seen, or when the best pose adds under ~0.25 m2. **Test**: first offline, the camera
  coverage at the end of mapping in the three 7a recordings; then live on maze_1/2/3 (no
  regressions) and maze_4 (unused so far).
- **7c, time limit and return**: `time_limit_s` 600 (simulated); return when the time left
  is under the estimated drive home (path length / average speed × margin); tested once with
  a 2-minute limit. The navigator's occasional stall on the way home: find the cause, and
  retry the return (back off, replan) instead of stopping at "Could not get back".
  Optional `expected_victims` (default unset: the robot doesn't know, as on a real search):
  once that many victims are confirmed, stop searching and return early.
  Victims that follow the map: store each confirmed victim relative to the SLAM keyframe
  that saw it, so a loop closure moves it with the map (7b, maze_3: a 2 deg heading error
  picked up at 0.5 m/s while turning ~50 deg/s left two victims ~13 cm off after the loop
  closure fixed the pose); and cap the turn rate when driving fast. *Done; the cause was
  not speed but ICP pairing a new wall with the end of a known one (no turn-rate cap
  needed): see the note.*
- Output: `/sar/victims` (confirmed victims, `PoseArray` in `map`) + markers; a final summary
  in the log. Evaluation on maze_1/2/3 live against the Stage 6 baseline: victims, false,
  error, mission time and distance, floor seen by the camera, inspections (useful or not),
  back at the start. Write-up: `notes/stage7_mission.md`.

### Stage 8 — Evaluation on many mazes, and parameter tuning

Agreed 2026-12-02. Ours only (no slam_toolbox: Stage 4 stays optional). *Later (2026-12-04)
the comparison was done after all, on Stage 8 mazes: see Stage 4.*

1. **Maze generator** (our own, `tools/worlds/`; jar_challenge only as an idea): random
   mazes on the 1 m plywood-panel grid, bigger than the official ones (7x7, 8x8) and with
   loops (loop closure has to work); **windows** 0.21-0.45 m above the floor (above the
   LiDAR beam at 0.181 m: the LiDAR sees a wall, the camera, at 0.109 m, glimpses through);
   **hard distractors**: red objects that aren't victim boxes (red cylinders, a red box of
   the wrong size, a red poster on a wall) and boxes of other colours; victims and
   distractors in reachable cells. Writes the `.world`, the ground-truth wall map and the
   victim list; every maze rebuilt from its seed.
2. **Evaluation** (`tools/eval/`): runs a list of mazes and writes one CSV row per run:
   - victims: recall, false victims, position error; distractors reported as victims;
   - SLAM: mean / max pose error against ground truth, wrong loop closures, wall precision;
   - mission: time back home, home reached, distance driven, inspections given up;
   - safety: closest distance to a wall, time under 5 cm, times blocked, and **collisions**:
     offline, from the ground-truth path, the footprint (0.32 x 0.22 m) overlapping a true
     wall or object (generated worlds: from their .json); each contact one event, plus time
     in contact;
   - one score to rank parameter sets: victims found - false victims - 0.5 x collisions
     (two collisions cost as much as a missed victim) - a small penalty for time under 2 cm
     (near misses); not getting home is a failure; time only breaks ties.
3. **Baseline**: current parameters on ~10 generated mazes, ideal odometry and
   `motion_profile:=stress motion_bias:=true`.
4. **Tuning**: a live run takes ~15 min (simulation at ~0.19x), so tune offline where the
   recordings allow: SLAM (keyframes, ICP gates, normal check, loop closure) by replaying the
   recorded scans; perception (detector gates, tracker, votes) by replaying camera + LiDAR;
   then a small live sweep of mission / navigation parameters (speed, clearances,
   inspection margin, search, time-limit estimate).
5. **Check** the tuned parameters on mazes not used for tuning (no overfitting).

## Reuse

From this branch:
- `jar_bringup/launch/sim.launch.py` (sim with render-engine handling) and
  `keyboard_teleop.py` (mecanum teleop) for driving during Stage 0.
- `yahboom_rosmaster_gazebo/maps/*.pgm|yaml`: ground-truth wall maps for `map_quality.py`.
- `dockerfiles/container.sh` for build/run; add `ros-humble-slam-toolbox` (and later
  `ros-humble-robot-localization`) as `exec_depend` so `container.sh build` installs them via
  rosdep.

From `jar_challenge` (copy, not code we depend on):
- Not used: its world generators (Stage 8 has its own, `tools/worlds/`).
- Ideas, not code: the step-function mission pattern, `tools/mundos.py`'s way of reading
  victims from a `.world`, the Nav2 parameter values in `src/equipo_jar/params/nav2.yaml`
  (Smac 2D + RPP tuned for this robot) as a starting point for `sar_bringup/config/nav2.yaml`
  (drop the AMCL section).

## Risks to watch

- **Python speed:** ICP with 1080 points at 5 Hz is fine in numpy; grid rebuilding after each
  loop closure can be slow, so rebuild incrementally or at most every few seconds. Profile in
  Stage 2.
- **Featureless corridors:** ICP slides along straight walls. Use the ICP covariance (weak
  along the corridor) in the graph and lean on odometry there.
- **Wrong loop closures** are worse than none: strict verification + robust kernel, and
  visualise every closure edge.
- **Boxes in the map:** victims and distractors become obstacles in the SLAM map. That's
  correct for navigation, and Stage 6 uses it as evidence; it just must not be treated as
  walls by the coverage logic.
- **Real-time factor ~0.6:** always run with `use_sim_time:=true`.

## Verification

- Unit tests per package: `colcon test` (or `pytest src/*/test`) inside the container; each
  algorithm module tested on synthetic data (known transforms for ICP, a known graph with
  injected drift for the optimiser, drawn images for perception).
- Per stage: replay the Stage 0 bags and check the stage's number (ATE, map precision/recall)
  against the previous stage and against odometry.
- End-to-end: `dockerfiles/container.sh build`, then launch `sar_bringup` with
  `slam:=own` (and `slam:=toolbox`) on each `_victimas` world, let the mission run to `DONE`,
  and run `tools/eval/victims.py` + `ate.py` + `map_quality.py`. Target: all victims within
  0.25 m, zero distractors reported as victims, zero collisions.
- Record each experiment in `notes/` (parameters, numbers, map images).
