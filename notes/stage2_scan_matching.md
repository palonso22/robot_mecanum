# Stage 2: scan matching (LiDAR odometry), offline

2026-11-27 · branch `slam` · roadmap: [docs/SLAM_PLAN.md](../docs/SLAM_PLAN.md) ·
previous: [Stage 1 mapping](stage1_mapping.md) · [Stage 0 baseline](stage0_odometry_baseline.md)

Stage 1 showed the map is only as good as the poses. Stage 2 estimates the poses itself:
it lines up each new LiDAR scan with what the robot saw just before, and uses wheel odometry
only as a starting guess. This note covers the offline algorithm, run on the three Stage 0
recordings; the ROS node is the next step of Stage 2.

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

## Next

- Stage 2, second step: a ROS node that runs this live (or on a replayed recording) and
  publishes the map and the `map → odom` transform.
- Stage 3 (pose graph + loop closure) targets the slow drift seen above.
