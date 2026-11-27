# Stage 2: scan matching (LiDAR odometry)

2026-11-27 · branch `slam` · roadmap: [docs/SLAM_PLAN.md](../docs/SLAM_PLAN.md) ·
previous: [Stage 1 mapping](stage1_mapping.md) · [Stage 0 baseline](stage0_odometry_baseline.md)

Stage 1 showed the map is only as good as the poses. Stage 2 estimates the poses itself:
it lines up each new LiDAR scan with what the robot saw just before, and uses wheel odometry
only as a starting guess. The first part of this note covers the offline algorithm, run on
the three Stage 0 recordings; the second part ([The ROS node](#the-ros-node)) runs the same
algorithm live in ROS.

## How it works

1. **Predict:** take how much odometry says the robot moved since the last scan and apply it
   to the current estimate. Odometry is good over a fraction of a second; it is wrong only
   after its small errors pile up.
2. **Correct with ICP** (`src/mecanum_slam/mecanum_slam/icp.py`): the scan is a cloud of
   dots. Each dot is paired with the nearest dot of the reference, and pulled towards that
   dot's **wall line** (point-to-line: sliding along a wall costs nothing). The small move
   that best reduces all those distances is computed (3×3 least squares), applied, and the
   whole thing repeats up to 30 times, with a pairing distance shrinking from 0.5 m to 0.1 m.
3. **Reference = recent keyframes:** a scan is kept as a keyframe every 0.25 m or 0.3 rad of
   motion; the reference is the last 10 keyframes together (more walls than one scan, and
   drift only grows from keyframe to keyframe).
4. **Check the match** (`lidar_odometry.py`): at least 50 % of the dots must find a wall,
   within 5 cm on average, and the correction must be under 0.3 m / 0.3 rad for one scan.
   Otherwise the odometry prediction is kept for that scan.
5. The estimate starts at the ground truth's first pose (the only ground truth used, as for
   odometry in Stage 1), so it can be compared with ground truth and the true map directly.

Run: `python3 tools/slam/scan_matching_from_bag.py bags/<run>` (inside the container),
about 30 s per recording. Tests: 6 new (known poses recovered by ICP with and without noise,
corridor uncertainty, drifting odometry corrected, bad match rejected), 28 in total.

## Results

ATE against ground truth (first-pose / best-fit alignment); map scored as in Stage 1
(wall precision / wall recall / free IoU). Odometry rows are from Stages 0–1.

| Run | Odometry ATE | Scan matching ATE | Final error | Map from scan-matching poses | (Stage 1: odometry map / ground-truth map) |
|---|---|---|---|---|---|
| `maze1_ideal` | 0.702 m | **0.015 / 0.013 m** | 0.081 m | 0.989 / 0.992 / 0.929 | 0.185 / 0.317 / 0.657 · 0.969 / 0.998 / 0.913 |
| `maze1_stress` | 0.156 m | **0.035 / 0.018 m** | 0.016 m | 0.877 / 0.859 / 0.898 | 0.604 / 0.607 / 0.843 · 0.970 / 0.998 / 0.913 |
| `maze1_stress_bias` | 0.852 m | **0.027 / 0.021 m** | 0.014 m | 0.873 / 0.804 / 0.891 | 0.239 / 0.394 / 0.538 · 0.969 / 0.995 / 0.913 |

All runs: 99.9 % of scans matched (only the first scan, which has nothing to match, falls
back), 229–300 keyframes, 15 ms per scan (the LiDAR sends one every 200 ms).

Images (trajectories, error along the run, map):
[ideal](stage2/maze1_ideal_scan_matching.png) ·
[stress](stage2/maze1_stress_scan_matching.png) ·
[stress + bias](stage2/maze1_stress_bias_scan_matching.png)

## Observations

- **Scan matching cuts the pose error 4–50×**, to 1.5–3.5 cm RMSE, from 0.16–0.85 m with
  odometry. The robot now knows which corridor it is in.
- **Error still accumulates slowly.** In `maze1_stress` it climbs to ~8 cm between 22 m and
  40 m of travel, in `maze1_ideal` it rises to 8 cm in the last metres. Nothing pulls it back
  when the robot returns to a known place; that is loop closure (Stage 3).
- **A few centimetres of error is enough to double some walls**: the two slip runs score
  ~0.87 wall precision, below the ~0.97 of the ground-truth-pose maps. Their final errors are
  small (1–2 cm) but the error mid-run was larger, and the map keeps those scans.
- **The `maze1_ideal` map scores above the Stage 1 ground-truth-pose map** (0.989 vs 0.969
  precision). Hypothesis, not verified: a small timing offset between the ground-truth
  messages and the scans blurs the ground-truth-pose map slightly, while scan matching places
  each scan by its own walls. To check when it matters.

## The ROS node

`src/mecanum_slam/mecanum_slam/slam_node.py` (launch: `ros2 launch mecanum_slam
slam.launch.py`) runs the same `LidarOdometry` on live data:

- **Inputs:** `/scan`, and the odometry pose at each scan's timestamp from TF
  (`odom → base_footprint`).
- **Outputs:** `/map` (occupancy grid drawn from **keyframe scans only**, published every
  second), `/slam/pose` (estimate after each scan), and TF `map → odom`, the correction on
  top of odometry, as AMCL and slam_toolbox publish it.
- **Map frame:** (0, 0, 0) is where the robot starts.
- Decisions taken with the user: map origin at the start, keyframes only in the map, publish
  `/slam/pose`, test by replay and one live run.

### Testing it

- `tools/slam/replay_slam.sh bags/<run> [rate]`: replays a recording through ROS with the
  node running, records its output (`<run>/slam_replay/`) and scores it with
  `tools/eval/ate.py --estimate-tf map:base_footprint` (new option: the estimate is read from
  TF, `map → odom → base_footprint`, as any ROS consumer would read it).
- Live: `ros2 launch sar_bringup stage0.launch.py slam:=true rviz_config:=stage2.rviz`
  (new options) starts the simulator, the node and RViz with the SLAM map
  (`sar_bringup/rviz/stage2.rviz`), and you drive with teleop.

### Results

Replays at 3× speed, position read through TF:

| Run | Offline ATE | ROS node ATE (first / best) | Max error | Scans used |
|---|---|---|---|---|
| `maze1_ideal` | 0.015 m | **0.015 / 0.014 m** | 0.08 m | all but the first |
| `maze1_stress` | 0.035 m | **0.035 / 0.018 m** | 0.08 m | all |
| `maze1_stress_bias` | 0.027 m | **0.027 / 0.021 m** | 0.08 m | all but the first |

The node reproduces the offline result exactly. The only scan it drops is the very first,
which arrives before any odometry.

Live run in the simulator (driven with teleop on `maze_1_6x5`, map scored against the true
map, map frame = world frame because the robot spawns at the world origin):
**wall precision 1.000, wall recall 1.000, free IoU 0.946**, with single walls on the true
walls everywhere ([image](stage2/live_run_map.png)). The 1.000s are helped by the scorer's
one-cell (5 cm) tolerance; the image shows no doubled walls.

### Problems found and fixed on the way

Each of these first showed up as wrong numbers, and was traced before trusting any result:

1. **Two clocks during replay.** `ros2 bag play --clock` adds a clock from the recording's
   wall-clock receive times, while the recordings already contain the simulator's `/clock`.
   The node's time jumped between the two and TF dropped its history. Fixed: replay without
   `--clock`.
2. **The node blocked itself.** Waiting for odometry inside the scan callback stopped TF from
   being received (and the scan always arrives a few ms before its odometry), so most scans
   were lost. Fixed: scans wait in a queue, processed as soon as their odometry is in TF; the
   TF listener has its own thread.
3. **The replay script didn't stop the node.** Background jobs of a non-interactive bash
   script ignore SIGINT, and `ros2 launch` keeps that, so nodes from earlier replays kept
   running and published `map → odom` together with the current one. That corrupted two
   replays (errors up to 3.9 m). Fixed: SIGTERM for the launch, a forced stop after 10 s,
   and the script refuses to start (and fails at the end) if a live SLAM node exists
   (`pgrep -x -r R,S,D slam_node`: by process name, live processes only, because the
   container keeps dead "zombie" entries).
4. **Spikes when reading the pose through TF.** `map → odom` was published after each scan
   *and* re-published from a 20 Hz timer, stamped 0.1 s in the future. With two stamping
   rules, an old correction could carry a later stamp than a new one, and TF blended them:
   spikes of up to 0.36 m after large corrections, while `/slam/pose` was right. Fixed (user's
   choice): publish once per scan, stamped with that scan's time. TF now equals `/slam/pose`.
   Cost: a reader asking for "now" gets a correction up to one scan (0.2 s) old; Nav2 handles
   that with `transform_tolerance` (Stage 5).

## Next

- Stage 3 (pose graph + loop closure) targets the slow drift seen above: errors of up to
  8 cm mid-run that nothing pulls back when the robot returns to a known place.
