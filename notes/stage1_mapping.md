# Stage 1: occupancy grid mapping with known poses

2026-11-27 · branch `slam` · roadmap: [docs/SLAM_PLAN.md](../docs/SLAM_PLAN.md) ·
previous: [Stage 0 odometry baseline](stage0_odometry_baseline.md)

The "mapping" half of SLAM in isolation: build an occupancy map from the LiDAR scans of the
three Stage 0 recordings when the robot's pose is **given**, once with perfect poses (ground
truth) and once with wheel-odometry poses. The point is to see how good the mapping can be,
and what pose error does to it.

## How it works

- `src/mecanum_slam/mecanum_slam/grid.py`: log-odds occupancy grid, 5 cm cells.
  Every cell a ray passes through gets −0.4 (probably free), the cell where it ends +0.85
  (probably wall), clamped to ±4. A cell counts as wall above p = 0.65 and as free below
  p = 0.25 (Nav2's thresholds), so a cell needs about three consistent passes to become free.
  Rays are sampled every half cell, all at once with numpy, and each cell is updated at most
  once per scan. The grid grows as needed.
- The LiDAR pose is the robot pose composed with the laser mount read from the recording's
  `/tf_static` (0.043 m ahead of `base_footprint`, rotated 180°).
- The recordings' scans need no motion correction: the simulated LiDAR captures a whole
  scan at once (`scan_time` = 0), every ray hits something (closed maze, longest 5.97 m).
- Odometry is put in the world frame by matching its first pose to the ground truth's; that
  start pose is the only ground truth the odometry map uses.
- Scored with `tools/eval/map_quality.py` against `maze_1_6x5.yaml`, only over what the robot
  observed: **wall precision** (mapped walls that are real, ±1 cell), **wall recall**
  (visible real walls that got mapped, ±1 cell), **free IoU** (agreement of free space).
- Run: `python3 tools/slam/map_from_bag.py bags/<run>` (inside the container), about 15 s
  per recording.

## Results

| Run | Scans | Ground-truth poses: wall precision / recall / free IoU | Odometry poses: wall precision / recall / free IoU |
|---|---|---|---|
| `maze1_ideal` | 1356 | 0.969 / 0.998 / 0.913 | 0.185 / 0.317 / 0.657 |
| `maze1_stress` | 1224 | 0.970 / 0.998 / 0.913 | 0.604 / 0.607 / 0.843 |
| `maze1_stress_bias` | 1416 | 0.969 / 0.995 / 0.913 | 0.239 / 0.394 / 0.538 |

Maps (left: ground-truth poses, right: odometry poses; true walls in orange):
[ideal](stage1/maze1_ideal_map.png) ·
[stress](stage1/maze1_stress_map.png) ·
[stress + bias](stage1/maze1_stress_bias_map.png)

## Observations

- **The mapper is right when the poses are right.** With ground-truth poses all three runs
  score the same (~0.97 / ~1.0 / 0.913): walls in the right place, none missing. This is the
  ceiling for the SLAM maps of Stages 2–3.
- **Free IoU tops out at 0.913, not 1.0.** Likely causes: cells seen only once or twice don't
  reach the "free" threshold, and wall-edge cells fall on one side or the other differently in
  the two maps. Not investigated further; it is the same for every run, so comparisons hold.
- **Odometry drift ruins the map, in proportion to the Stage 0 drift.** `maze1_stress`
  (least drift, ATE 0.16 m) still gets 0.60 precision; `maze1_ideal` (0.70 m) and
  `maze1_stress_bias` (0.85 m) fall to 0.19–0.24: walls doubled and rotated, the maze visibly
  skewed in the bias run. A map like that is useless for navigation.

## For the next stages

- Stage 2 estimates the pose by matching each scan against the map built so far. Its maps are
  scored the same way; the targets are the ground-truth-pose rows above, starting from the
  odometry rows.
- `map_from_bag.py` already separates "where do poses come from" from "build and score the
  map", so Stage 2 adds a third column: SLAM poses.
