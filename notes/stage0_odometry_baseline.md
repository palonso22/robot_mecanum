# Stage 0: odometry baseline

2026-11-27 · branch `slam` · roadmap: [docs/SLAM_PLAN.md](../docs/SLAM_PLAN.md)

How far wheel odometry (`/odom`) drifts from the simulator's ground truth
(`/ground_truth/odom`) when the robot is driven by hand through a maze. This is the bar every
SLAM version (Stages 2–4) must beat, replayed on the **same three recordings**.

## Setup

- World `maze_1_6x5` (no victims), robot spawned at the origin facing +x.
- Driven with keyboard teleop (`jar_bringup keyboard_teleop`), one full loop through the
  corridors and back to the start, mixing forward motion, turns in place and strafing.
- Launched with `ros2 launch sar_bringup stage0.launch.py record:=true ...`; scored with
  `python3 tools/eval/ate.py <run>` (definitions in `tools/eval/trajectory.py`).
- The simulator ran at about 0.3× real time with RViz open: ~4.5 min of simulated time
  took ~15 min of wall time.

| Run | Recording (`bags/`, not in git) | Profile | Motor bias |
|---|---|---|---|
| `maze1_ideal` | `20261127_111458_maze1_ideal` | `ideal` | off |
| `maze1_stress` | `20261127_113257_maze1_stress` | `stress` (wheel slip) | off |
| `maze1_stress_bias` | `20261127_114853_maze1_stress_bias` | `stress` | on |

Each recording has `/scan`, `/odom`, `/imu/data`, `/joint_states`, `/tf`, `/tf_static`,
`/clock`, `/ground_truth/odom` (no camera), about 50 MB.

## Results

ATE with `first` alignment = error relative to the start (how lost the robot got); `best` =
least-squares fit over the run (standard for comparing SLAM systems). RPE = error over every
1 m of travel.

| Run | Distance | Sim time | ATE RMSE first / best | Max | Final | Final % of distance | Heading RMSE | RPE translation | RPE rotation |
|---|---|---|---|---|---|---|---|---|---|
| `maze1_ideal` | 64.3 m | 271 s | 0.70 / 0.55 m | 1.63 m | 0.80 m | 1.2 % | 12.3° | 3.01 % | 0.47 °/m |
| `maze1_stress` | 49.4 m | 245 s | 0.16 / 0.10 m | 0.35 m | 0.18 m | 0.4 % | 2.3° | 0.39 % | 0.22 °/m |
| `maze1_stress_bias` | 58.2 m | 283 s | 0.85 / 0.75 m | 2.13 m | 1.91 m | 3.3 % | 5.3° | 1.86 % | 0.49 °/m |

Plots (trajectories and error along the run):
[ideal](stage0/maze1_ideal_ate.png) ·
[stress](stage0/maze1_stress_ate.png) ·
[stress + bias](stage0/maze1_stress_bias_ate.png)

**Baseline to beat:** odometry ends 0.2–1.9 m away from the truth after ~50–65 m of driving,
with RMSE up to 0.85 m and headings off by up to 12° on average. A 0.9 m corridor is narrower
than that error: without correction the robot cannot know which corridor it is in.

## Observations

- **The drive matters as much as the profile.** The `ideal` run drifted 4× more than the
  `stress` run. One run per profile does not rank the profiles; these numbers describe these
  three drives. (Decided not to record more runs: SLAM must correct whatever drift there is,
  it doesn't need the ranking.)
- **Wall contacts concentrate drift.** Marking the moments with the closest LiDAR return
  under 0.17 m as "at or near a wall" (a judgement threshold, so indicative):

  | Run | Time at/near a wall | Share of the drift built up there |
  |---|---|---|
  | `maze1_ideal` | 10.3 % | 28.7 % |
  | `maze1_stress` | 0.5 % | 1.7 % |
  | `maze1_stress_bias` | 6.3 % | 34.1 % |

  Drift accumulates 3–5× faster against walls (wheels turning or being pushed while the
  robot doesn't move as odometry thinks), and the run with almost no contact drifted least.
  Most of the drift, though, still builds up during normal driving.
- In `maze1_ideal` the error is exactly 0 for the first ~12 m and then grows in steps: with
  ideal wheel contact, odometry is perfect until something (a wall) disturbs the wheels.
- `maze1_stress_bias` has the largest final error (1.9 m, 3.3 %): the motor-bias model makes
  the robot veer, the driver corrects, and the odometry doesn't see the veer.

## Checks done

- Ground truth vs itself through the same pipeline: ATE exactly 0.
- Ground truth validated against the map: every LiDAR scan placed at its ground-truth pose
  lands on the `maze_1_6x5` map walls (median distance 0, worst 0.05 m = one map cell, 452
  scans of `maze1_ideal`), and the robot centre never comes within 0.10 m of a wall cell.
- Recordings: timestamps monotonic, no position jumps between consecutive messages, all
  bags closed cleanly (`metadata.yaml` present).

## For the next stages

- Stage 1 builds maps from these bags twice: with ground-truth poses (clean) and with
  odometry poses (smeared by exactly the drift above).
- Stages 2–4 report the same table for SLAM on the same three bags; the target is to be well
  below the odometry rows, especially `maze1_ideal` and `maze1_stress_bias`.
