# Stage 4: our SLAM against slam_toolbox, with odometry drift

2026-12-04 · branch `slam` · roadmap: [docs/SLAM_PLAN.md](../docs/SLAM_PLAN.md) ·
previous: [Stage 8 evaluation](stage8/) (Stage 4 was skipped, then done during Stage 8)

Until now our SLAM never had much to correct: the simulated wheel encoders measure the wheels
exactly, and `motion_profile:=stress motion_bias:=true` only disturbs the *commands*, so the
odometry still knows where the robot went. The goal of this stage: make the odometry bad
enough to break SLAM, and compare ours with slam_toolbox (the standard ROS 2 SLAM) on the
same mazes, live, with the whole mission running on each SLAM's map.

Short answer: **our SLAM did not break**, even with odometry several metres off.
**slam_toolbox with its default settings failed every run**, because of wrong loop closures
in look-alike maze cells. With stricter loop-closure settings it completes every mission,
but its pose error is about 4 times bigger than ours.

## How it works

**Odometry drift**: [wheel_state_odometry.py](../src/yahboom_rosmaster_gazebo/scripts/wheel_state_odometry.py),
launch args `odom_drift:=0..3` and `odom_drift_seed:=` (default 1), passed through all
launch layers down to `stage0.launch.py`, and stored in `run.yaml` and in the score CSV
(odometry column `ideal+drift2`). Each step the wheels measure is changed before it is
integrated:

| Level | Scale error (x, y, yaw) | Heading bias | Random walk (xy / yaw) | Error after a 50 m loop |
|---|---|---|---|---|
| 0 | none | none | none | none |
| 1 | 2 % | none | 1 cm/√m, 0.01 rad/√rad | 0.7-1.0 m |
| 2 | 5 % | none | 2 cm/√m, 0.02 rad/√rad | 1.9-2.6 m |
| 3 | 10 % | 0.02 rad per m | 4 cm/√m, 0.04 rad/√rad | 2.0-3.4 m |

The scale errors and bias have a fixed size and a random sign (from the seed), the way a
real robot's wrong wheel radius or track width would. The random walk models slip. Pose,
TF and twist all carry the error. In the live drift-3 run on maze 3 the odometry ended
6.8 m off.

**slam_toolbox as an option**: `stage0.launch.py slam_type:=own|toolbox` (default `own`),
`slam_toolbox_config:=` to use another file. It runs `async_slam_toolbox_node` with
[config/slam_toolbox.yaml](../src/sar_bringup/config/slam_toolbox.yaml). The interface is the
same as ours (`/map` at 5 cm, TF `map -> odom`), so the planner, explorer, mission and
perception run unchanged. It does not publish `/slam/pose`, `/slam/graph` or
`/slam/keyframes`, so victims are not re-anchored after a loop closure. Installed through
`sar_bringup/package.xml` and the Dockerfile (`ros-humble-slam-toolbox`, 2.6.10).

**Offline replay**: [tools/slam/replay_toolbox.sh](../tools/slam/replay_toolbox.sh) feeds a
recorded run (`/scan`, odometry TF, ground truth) to slam_toolbox and scores its
`map -> base_footprint` with `ate.py`, about 4 min per run. The recording's own SLAM
`map -> odom` is dropped by [tf_without_map.py](../tools/slam/tf_without_map.py). This tunes
slam_toolbox on identical data without a 15 min live run.

## Why slam_toolbox failed

With the defaults (only the keyframe distances matched to ours: 0.25 m / 0.30 rad), all 9
live runs on mazes 2-4 at drift 0/2/3 failed: mean error 59-115 cm, max 1-3 m, never home
(`stage8/cmp_toolbox.csv`, `stage8/smoke_toolbox.csv`). This happened **with no drift
too**, so the odometry was not the cause.

The generated mazes are made of 1 m cells with plain walls, and many cells look the same to
a laser. slam_toolbox searches for loop closures up to 3 m away (8 m search window) and
accepts a fairly weak match (score 0.35 coarse, 0.45 fine, 10 scans in a row). It matched
the robot to the neighbouring cell, and the whole map jumped by a cell (1-3 m) with no yaw
change. Live with loop closure turned off (`tb_noloop.csv`, maze 2): mean 8 cm, max 18 cm,
home, 3/3 victims. So the loop closures were the problem.

## Tuning the loop closure (offline)

Three settings, each stricter than the last, replayed on the recordings of our runs
(`stage8/toolbox_sweep.csv`). Max error in cm on mazes 2 / 3 / 4, no drift:

| Setting | Match score (coarse / fine) | Scans in a row | Search distance / window | Max error |
|---|---|---|---|---|
| default | 0.35 / 0.45 | 10 | 3.0 / 8.0 m | 1-3 m (live) |
| A | 0.5 / 0.6 | 15 | 3.0 / 8.0 m | 435 / 333 / 293 |
| **B** | 0.6 / 0.7 | 20 | 2.0 / 3.0 m | **11.6 / 8.9 / 14.5** |
| C | 0.7 / 0.8 | 25 | 1.5 / 2.0 m | 31.5 / 9.0 / 21.3 |
| no loop closure | | | | 11.6 / 6.5 / 21.3 |

A higher score alone (A) does not help: a look-alike cell matches as well as the right one.
What helps is **searching only near where odometry says the robot is** (B): the drift is
tens of cm, the wrong cell is 1 m away. C is so strict it rarely closes a loop. On the drift
2/3 recordings B and no loop closure are within a few cm of each other (max 9-26 cm): B
mostly avoids closing loops, and its error comes from scan matching. B is now the default in
`config/slam_toolbox.yaml`.

## Live result

Mazes 2-4, drift 0 / 2 / 3, full mission on each SLAM's map. Ours: `stage8/spin.csv` (drift
0), `stage8/cmp_own.csv` (drift 2/3), `stage8/smoke_own.csv` (maze 3 drift 3). slam_toolbox
with B: `stage8/cmp_toolboxB.csv`.

SLAM error in cm (mean / max), victims found of 3, false victims, time back home:

| Maze, drift | Ours error | Ours victims, false, home | toolbox B error | toolbox B victims, false, home |
|---|---|---|---|---|
| 2, 0 | 0.9 / 3.8 | 2, 0, 236 s | 7.8 / 21.5 | 2, 1, 264 s |
| 3, 0 | 1.5 / 2.7 | 3, 0, 139 s | 10.2 / 22.6 | 3, 1, 215 s |
| 4, 0 | 2.4 / 6.0 | 3, 1, 192 s | 4.6 / 8.6 | 3, 1, 188 s |
| 2, 2 | 1.2 / 7.9 | 2, 0, 275 s | 9.3 / 25.2 | 3, 1, 282 s |
| 3, 2 | 1.9 / 3.9 | 3, 0, 141 s | 7.1 / 12.9 | 3, 0, 169 s |
| 4, 2 | 1.3 / 4.7 | 3, 0, 191 s | 4.6 / 10.4 | 3, 1, 175 s |
| 2, 3 | 1.5 / 5.5 | 2, 0, 193 s | 9.6 / 31.1 | 1, 1, 300 s |
| 3, 3 | 1.3 / 3.9 | 3, 1, 171 s | 4.9 / 16.4 | 3, 0, 152 s |
| 4, 3 | 1.5 / 6.8 | 3, 0, 223 s | 5.3 / 18.0 | 3, 1, 232 s |

| | Ours | slam_toolbox B |
|---|---|---|
| Home | 9/9 | 9/9 |
| Victims found | 24/27 | 24/27 |
| False victims | 2 | 7 |
| SLAM error, mean / max | 0.9-2.4 / ≤ 7.9 cm | 4.6-10.2 / 8.6-31.1 cm |
| Time lost (error > 20 cm) | 0 s | 4-14 s in 4 runs |
| Wall precision of the map | 0.93-0.97 | 0.74-0.95 |
| Mean score | 2.44 | 1.89 |

- **Ours is about 4 times more accurate**, with or without drift. Drift alone does not break
  it: ICP against the map corrects the step error, and loop closures are checked strictly
  (Stage 3, 7c).
- **slam_toolbox's map is blurrier**: walls drawn twice a few cm apart (lower wall
  precision).
- **Not checked**: whether its worse map is why it had more false victims (most are the
  known red poster and big red box, also false with our SLAM) and why it found only 1 of 3
  victims on maze 2 at drift 3. Without `/slam/keyframes` our perception can't re-anchor
  victims when slam_toolbox corrects the map, which could explain both.
- Not measured: CPU use (the Stage 4 plan asked for it).

## Decision

Our SLAM stays the default; slam_toolbox stays selectable (`slam_type:=toolbox`) with
setting B. Making our SLAM fail needs something other than drift, for example longer
featureless corridors, open areas beyond LiDAR range, or moving obstacles.

## Run it

```bash
# live: profiles ideal, stress, drift1-3
STAGE8_ARGS="slam_type:=toolbox" tools/eval/stage8_batch.sh <tag> "2 3 4" ideal drift2 drift3
# offline: a recording through slam_toolbox
tools/slam/replay_toolbox.sh bags/<run> src/sar_bringup/config/slam_toolbox.yaml build/<out>
```

Fix found on the way: [explore_run.sh](../tools/exploration/explore_run.sh) stopped a run at
the first failed return attempt, because the retry message "Could not get back to the
start; trying again" matched its stop pattern. It now waits for the final failure
("...to the start:").
