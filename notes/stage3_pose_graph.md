# Stage 3: pose graph and loop closure

2026-11-27 · branch `slam` · roadmap: [docs/SLAM_PLAN.md](../docs/SLAM_PLAN.md) ·
previous: [Stage 2 scan matching](stage2_scan_matching.md)

Stage 2 left a slow drift: errors of up to 8 cm mid-run that nothing pulls back when the robot
returns to a known place. Stage 3 adds the back end: every keyframe becomes a node of a pose
graph, and when the robot recognises a place it saw long ago (a **loop closure**), the graph
is optimised so the whole trajectory agrees with that recognition. This note covers the
offline algorithm on the three Stage 0 recordings. The ROS node is the next step.

## How it works

1. **Front end** (Stage 2, `lidar_odometry.py`): scan matching against the last 10 keyframes.
   Each new keyframe (every 0.25 m or 0.3 rad) is a graph node, tied to the previous one by
   a **sequential edge**: the relative pose the front end measured, with an uncertainty
   (ICP covariance plus a floor of 3 mm / 0.06°, the size of the errors measured against
   ground truth; a looser distance-based odometry uncertainty if some scan wasn't matched).
2. **Loop closure** (`loop_closure.py`), for every new keyframe k:
   - candidates: old keyframes ≥ 20 keyframes back (≈ 5 m of driving) within 2 m of k's
     current estimate, the nearest 2;
   - **correlative search**: try every pose within ±1 m (5 cm steps) and ±20° (1° steps)
     around the estimate, about 70 000 poses, scoring how many of k's scan dots land on the
     old keyframe's walls. Unlike ICP alone, this works even when the estimate is far off;
   - **ambiguity check**: reject if a pose more than 0.3 m away scores almost as well;
   - **ICP refine**, then accept only with ≥ 90 % inliers, RMSE ≤ 3 cm and a match that is
     well constrained in every direction.
3. **Pose graph** (`pose_graph.py`): each accepted closure adds an edge (uncertainty: ICP
   covariance + 5 mm / 0.11°) with a Huber robust kernel, then Gauss–Newton optimises all
   keyframe poses (sparse normal equations, `scipy.sparse`, node 0 fixed). The corrected
   keyframes are handed back to the front end, which continues from them.
4. `slam.py` ties the three together and stores each scan's pose relative to its keyframe,
   so the trajectory and the map can be recomputed after any later optimisation.

Two trajectories are scored: **online** (what the robot believed at each scan, as it was
driving) and **final** (every scan re-anchored to the keyframes after the last optimisation,
which is what the map is built from).

Run: `python3 tools/slam/slam_from_bag.py bags/<run> [--front-end icp|odometry]` (inside
the container). It also checks every accepted closure against ground truth: a closure whose
measured relative pose is off by more than 10 cm or 3° counts as **wrong**.
Tests: 9 new (pose graph on known graphs with injected drift, robust kernel against a wrong
closure, correlative search, closure accepted / rejected in a corridor / in a different place,
a full synthetic loop closed on odometry alone, a pose helper), 23 in `mecanum_slam`, 37 in total.

## Results: Stage 2 front end (ICP)

ATE against ground truth (first-pose alignment, best fit in brackets); map scored as before
(wall precision / wall recall / free IoU).

| Run | Stage 2 ATE | Stage 3 online | Stage 3 final | Max error (final) | Closures (wrong) | Stage 2 map | Stage 3 map |
|---|---|---|---|---|---|---|---|
| `maze1_ideal` | 0.015 m | 0.006 m | **0.039 (0.018) m** ❌ | 0.081 m | 145 (0) | 0.989 / 0.992 / 0.929 | 0.865 / 0.842 / 0.900 ❌ |
| `maze1_stress` | 0.035 m | 0.017 m | **0.020 (0.011) m** | 0.040 m | 94 (0) | 0.877 / 0.859 / 0.898 | **0.960** / 0.867 / 0.905 |
| `maze1_stress_bias` | 0.027 m | 0.011 m | **0.014 (0.010) m** | 0.036 m | 110 (0) | 0.873 / 0.804 / 0.891 | **0.960** / 0.878 / 0.906 |

Images: [ideal](stage3/maze1_ideal_icp.png) · [stress](stage3/maze1_stress_icp.png) ·
[stress + bias](stage3/maze1_stress_bias_icp.png)

## Results: weak front end (odometry only)

Stage 2 already keeps the error under 8 cm, which leaves loop closure little to fix. To test
it on large drift, the front end's scan matching is turned off (`--front-end odometry`): the
keyframes come from wheel odometry alone, and only loop closures correct them.

| Run | Odometry ATE (max) | Stage 3 online | Stage 3 final (max) | Closures (wrong) | Map |
|---|---|---|---|---|---|
| `maze1_ideal` | 0.702 m (1.28 m) | 0.180 m | **0.099 m** (0.78 m) | 155 (0) | 0.733 / 0.855 / 0.846 |
| `maze1_stress` | 0.156 m | 0.011 m | **0.086 m** (0.22 m) | 96 (0) | 0.845 / 0.892 / 0.899 |
| `maze1_stress_bias` | 0.852 m (2.13 m) | 0.811 m | **0.829 m** (2.03 m) | 83 (0) | 0.379 / 0.582 / 0.611 |

Images: [ideal](stage3/maze1_ideal_odometry.png) · [stress](stage3/maze1_stress_odometry.png)
· [stress + bias](stage3/maze1_stress_bias_odometry.png)

## Observations

- **Zero wrong loop closures in all six runs** (83–155 accepted per run, all within 16 mm
  and 0.6° of the true relative pose). Rejecting is cheap; one wrong closure can bend the
  whole map.
- **On the two slip runs, loop closure clearly helps**: ATE 0.035 → 0.020 m and
  0.027 → 0.014 m, and wall precision 0.87 → 0.96 (the doubled walls of Stage 2 are gone).
- **Odometry only, loop closure alone cuts the error 2–7×** on `ideal` and `stress`. On
  `stress_bias` it barely helps: the drift reaches 2 m, more than the ±1 m search window, so
  the true match is outside the window and the candidates are (correctly) rejected. A wider
  window or a global search would be needed there.
- **Maze aliasing** was the main danger. With the first settings, 24 of 118 closures on
  `stress_bias` (odometry only) were wrong by exactly 1.0, 1.41 or 2.83 m: one or two maze
  cells (1 m) away, a spot that looks the same. Those only partly matched (≤ 83 % ICP
  inliers, against ≥ 95 % for most correct ones), so the inlier threshold went from 70 % to
  90 %. A few correct closures are lost; that's the right trade.
- **The reference for a closure is the old keyframe's single scan**, not the 11 keyframes
  around it: placed by a drifting estimate, the neighbours smear the reference and the
  closures came out 3–6° off. One 360° scan of the maze is enough.
- **Time:** 120–185 ms per scan on average, measured with the six runs in parallel. Stage 2
  took 15 ms per scan; the difference is the correlative search (up to 2 per keyframe).
  The LiDAR sends a scan every 200 ms, so this must be measured alone and probably reduced
  (coarse-to-fine search) before the ROS node.

## Known issue: regression on `maze1_ideal`

With the ICP front end, `maze1_ideal` gets **worse** with loop closure: final ATE 0.039 m
against 0.015 m in Stage 2 (and 0.006 m online), wall precision 0.865 against 0.989.

What was found:

- The final graph rotates keyframes ~30–280 (most of the run) by about **1.2°** as a block,
  while the start (0–20) and the end (290+) are right. The hinge is around keyframes 20–40.
- Every loop closure agrees with ground truth (≤ 0.06° on that run), and the sequential
  edges add up to ~0.1° of error, **except around keyframes 280–290**, where the front end
  drifts **~1.6°** in heading, mostly in edge 287 → 288 (1.16°, about 19σ of its uncertainty).
- Closures tie keyframe 280 to 34 and 290 to 9, so those edges form a cycle. Least squares
  shares the 1.6° between the two sides by their number of edges: the 25 edges 9 → 34 take
  ~70 % of it, the 1.1° bend near the start. Starting the optimiser *from ground truth* gives
  the same result, so this is the optimum of the graph as built, not a convergence problem.

Tried, with no effect (final ATE stayed 0.036–0.039 m): uncertainty floors tightened to
the measured errors (1 cm / 0.29° → 3 mm / 0.06°, kept because they're more honest); Huber
kernel on sequential edges too; not handing optimised poses back to the front end; a
redescending Cauchy kernel. These were removed again.

Not yet checked: **why the front end drifts 1.6° there** (the live run below shows the
same kind of jump at turns). Hypothesis: keyframes are often
created during turns (every 0.3 rad), and a scan taken while turning is skewed (a 5 Hz
LiDAR takes 0.2 s per sweep, while the robot keeps turning), so ICP places it slightly
rotated. If so, the fix
belongs in the front end (de-skew scans with odometry, or no keyframes mid-turn), not in
the graph.

## The ROS node

`src/mecanum_slam/mecanum_slam/slam_node.py` now runs the full `Slam` (front end + pose
graph + loop closure) instead of Stage 2's `LidarOdometry`. Same inputs and outputs as in
Stage 2, plus:

- **`/slam/graph`** (MarkerArray, reliable + transient local): keyframes (blue dots),
  sequential edges (blue lines), loop closures (magenta lines), republished on every new
  keyframe.
- **Map rebuild:** a new keyframe's scan is drawn into the grid as before. After an
  optimisation every keyframe has moved, so the grid is redrawn from all keyframe scans at
  their corrected poses, at most every `map_rebuild_period_s` (5 s): a rebuild costs ~6 ms
  per keyframe, ~1.3 s for 230.
- Each accepted closure is logged (`loop closure N: keyframe k -> j`).
- New parameters: `loop_closure` (default true), `map_rebuild_period_s`.

Speed, one run alone (offline, `maze1_stress_bias`): **57 ms per scan** on average, against
200 ms between scans. A keyframe with loop-closure attempts takes longer; the node's scan
queue absorbs those peaks.

### Testing it

- `tools/slam/replay_slam.sh bags/<run> [rate] [output folder]` (new optional output
  folder, so Stage 2's `slam_replay/` is kept).
- `tools/slam/watch_replay.sh bags/<run> [rate]` (new): node + RViz with
  `sar_bringup/rviz/stage3.rviz` (Stage 2's view plus the pose graph), plays the recording
  and leaves RViz open on the final map.

Replay of `maze1_stress_bias` at 3× speed, position read through TF (`map → base_footprint`):

| | Offline (final) | ROS node (first / best) | Max error | Closures | Scans used |
|---|---|---|---|---|---|
| Stage 2 | 0.027 m | 0.027 / 0.021 m | 0.08 m | — | all but the first |
| Stage 3 | 0.014 m | **0.010 / 0.007 m** | 0.032 m | 109 (offline 110) | all but the first |

The node reproduces the offline result. It was also watched in RViz (`watch_replay.sh`,
2× speed): the graph grows, loop closures appear in bursts when the robot drives back
through mapped corridors, and the map is redrawn after them.

### Live run

`ros2 launch sar_bringup stage0.launch.py world:=maze_1_6x5.world motion_profile:=stress
motion_bias:=true slam:=true rviz_config:=stage3.rviz record:=true
run_name:=maze1_live_stage3`, driven with `ros2 run jar_bringup keyboard_teleop` (the
launch's `teleop:=true` needs `xterm`, which the container doesn't have). One loop of the
maze, back to the start, then corridors driven again: 37.6 m in ~4 min, 181 keyframes,
**82 loop closures**, no scan fell back to odometry, only the first scan was dropped. The
node's final `/map` was saved before stopping and scored against the true map (map frame =
world frame: the robot spawns at the origin).

| | ATE (first / best) | Max error | Map |
|---|---|---|---|
| Wheel odometry | 0.030 / 0.016 m | 0.071 m | — |
| **SLAM live** (through TF) | **0.056 / 0.025 m** | 0.100 m | **0.926 / 0.820 / 0.892** (the node's `/map`) |
| Same recording offline: online / final | 0.056 / 0.026 m | 0.100 / 0.051 m | 0.942 / 0.833 / 0.897 (all scans, final poses) |

The offline rerun found the same 82 closures, **0 wrong**.

Images: [node's map](stage3/live_run_map.png) · [live trajectory error](stage3/live_run_ate.png)
· [offline rerun](stage3/live_run_offline_rerun.png)

- **The node works live**, and the offline rerun reproduces its trajectory exactly
  (0.056 m), so live and offline behave the same.
- **On this drive SLAM was worse than wheel odometry while driving** (0.056 against
  0.030 m). Driven smoothly, even the stress + bias wheels drifted only 3 cm. Loop closures
  bring the final trajectory to 0.026 m, slightly better than odometry.
- **The front end jumps at turns.** Its error goes from 0 to ~4 cm at 4–5 m of driving,
  before the first loop closure (at 9.5 m), where the path makes its first turn, and climbs
  to ~10 cm around 13–16 m. That's the same kind of front-end error as the 1.6° jump in the
  `maze1_ideal` regression below, and a second hint for the turning-scan hypothesis there.

Also fixed: `tools/eval/bag_reader.py` refused any recording where some TF frame has two
parents. The simulator's `ground_truth_base` display frame moves from `odom` to `map` once
SLAM runs, so it now only refuses frames on the chain being read.

## Next

- Check the turning-scan hypothesis: front-end error against turning speed on the four
  recordings; if confirmed, de-skew each scan with the motion during its 0.2 s sweep.
- Come back to the `maze1_ideal` regression (turning-scan hypothesis above).
