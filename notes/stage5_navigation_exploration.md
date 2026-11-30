# Stage 5: navigation and frontier exploration on the live map

2026-11-30 · branch `slam` · roadmap: [docs/SLAM_PLAN.md](../docs/SLAM_PLAN.md) ·
previous: [Stage 3 pose graph](stage3_pose_graph.md) (Stage 4, the slam_toolbox comparison,
was skipped for now)

Until Stage 3 the robot was driven by hand and our SLAM only watched. Stage 5 lets the robot
drive itself on the map SLAM is building: Nav2 plans and follows paths on the live `/map`
(5a), a frontier finder decides where the unexplored space is (5b), and an explorer node
keeps sending the robot to the best frontier until none is left, then brings it back to the
start (5c). Result: **the robot maps maze_1 and maze_3 on its own** (100 % coverage, about
2.5–3 minutes each), with no map given, never closer than 15 cm to a wall.

## 5a: Nav2 on our SLAM's map

`ros2 launch sar_bringup stage0.launch.py slam:=true nav:=true rviz_config:=stage5.rviz`
starts Nav2 ([nav.launch.py](../src/sar_bringup/launch/nav.launch.py),
[nav2.yaml](../src/sar_bringup/config/nav2.yaml)): planner (Smac 2D, `allow_unknown`, so
it plans into unseen space), controller (Regulated Pure Pursuit), behaviours (spin, back up,
wait), BT navigator and a lifecycle manager. **No map_server and no AMCL**: the global
costmap's static layer subscribes to our `/map`, and `map → odom` comes from our SLAM. The
parameters started from jar_challenge's, tuned for this robot. Goals are sent with RViz's
"2D Goal Pose" tool.

What had to change, in the order it was found:

1. **"Controller patience exceeded", the robot never moved.** The controller asks TF for the
   robot's pose "now", i.e. at the latest odometry time, but our `map → odom` was stamped
   with the scan it came from, a little older, and TF refuses to extrapolate into the
   future. Fixed like AMCL and slam_toolbox do: `slam_node` stamps `map → odom` 0.1 s ahead
   (`tf_future_s`); the correction changes slowly, so using it 0.1 s early costs nothing.
   Nav2's `transform_tolerance` is 0.5 s.
2. **The simulation ran at 0.2× real time** with the RGB-D camera on, too slow for the
   controller's 10 Hz. New launch switch `rgbd_camera:=false` (through jar_bringup and the
   robot's xacro): LiDAR only, 0.44× real time. Stage 6 will need the camera back.
3. **Paths through walls.** Our map's walls top out at 98 % (log-odds are clamped), and the
   costmap treats a cell as lethal only from `lethal_cost_threshold` (default 100), so every
   wall was free. Setting it to 65 under `static_layer` did nothing: in Humble
   `lethal_cost_threshold`, `trinary_costmap` and `unknown_cost_value` are **costmap**
   parameters, and under the layer they are silently ignored. Moved one level up, all 788
   wall cells became lethal.
4. **The robot hugged walls and got wedged in a corner** (its rear inside the no-go zone, so
   spin and back-up failed too). Corridors are ~0.8 m: global inflation now reaches 0.45 m
   with a gentler slope (plans run down the corridor centre), and RPP looks less far ahead
   (0.3 m) and drives slower (0.25 m/s), so it follows tight turns.
5. **RViz crashed at start** ("Could not load display config", segfault). Not the costmaps,
   as first assumed: a backtrace (gdb) showed a disabled Image display crashing in
   `message_filters::Signal1<Image>::removeCallback` while the config loads, a Humble RViz
   bug. The camera display is gone from `stage5.rviz`; 8 of 8 starts were clean afterwards.

## 5b: frontier detection, offline

[frontiers.py](../src/sar_exploration/sar_exploration/frontiers.py) (no ROS): a
**frontier** is a free cell next to unknown space; driving to one lets the LiDAR see into
the unknown part. `find_frontiers(grid, resolution, origin, robot_xy)`:

1. frontier cells: free (< 50 %) with an unknown 4-neighbour, ignoring **holes** (enclosed
   unknown regions under 0.1 m²: spots inside a room the laser missed);
2. grouped into openings (8-connected, `scipy.ndimage.label`), dropped below 0.25 m;
3. **driving distance**: Dijkstra over cells whose centre is ≥ 0.2 m (the robot's
   circumscribed radius) from every wall cell's edge, so a frontier behind a wall is as far
   as the way round it, and one behind a gap the robot can't fit through is unreachable;
4. goal = the reachable cell of the opening nearest its centroid (the middle of an opening
   sees most of what is behind it);
5. score = width (m) − driving distance (m): wide openings close by first. Failed goals can
   be blacklisted.

The grid grows and moves while SLAM runs, so nothing is kept between calls. 12 unit tests
on hand-drawn maps (closed room → none; nearer / wider opening wins; frontier behind a wall
counts as far; narrow passage unreachable; small hole ignored; blacklist; robot against a
wall; origin shift; seen-once and uncertain cells).

**The "free" threshold.** At first free meant < 25 % (the grid's own free level), and a map
where the robot had seen almost nothing came out "complete". One laser pass takes a cell
only from 50 % to 40 %, so the edge of what was just seen, exactly where frontiers are,
never counted as free. Free is now < 50 % (more free evidence than wall evidence); Nav2
itself treats everything under 65 % as free.

`tools/exploration/frontiers_from_bag.py bags/<run>` replays a Stage 0 recording through our
SLAM and runs the finder at 10 / 25 / 50 / 100 % of the run:

| Recording | 10 % | 25 % | 50 % | 100 % |
|---|---|---|---|---|
| `maze1_ideal` | 2 frontiers, goal 2.9 m away | 1, 1.2 m | 1, 10.7 m | **none: complete** |
| `maze1_stress_bias` | 2, 2.8 m | 2, 2.9 m | 2, 2.1 m | **none: complete** |

7–21 ms per call. Images: [maze1_ideal](stage5/frontiers_maze1_ideal.png) ·
[maze1_stress_bias](stage5/frontiers_maze1_stress_bias.png)

## 5c: the explorer node

[explorer_node.py](../src/sar_exploration/sar_exploration/explorer_node.py), started with
`explore:=true` (needs `slam:=true nav:=true`). Once a second, on the latest `/map` and the
robot's pose from TF, it runs `find_frontiers` and:

| Situation | Action |
|---|---|
| no goal | send the best frontier's goal to Nav2 (`navigate_to_pose`) |
| driving, the goal's frontier has been seen (no frontier cell within 0.3 m of the goal) | send the next best goal straight away (a new goal preempts the old one) |
| driving, < 0.3 m of movement in 30 s | blacklist the goal, move on |
| Nav2 aborted | blacklist the goal |
| Nav2 succeeded, but the frontier is still there | blacklist it (otherwise the robot is sent back forever) |
| no reachable frontier, 3 checks in a row | **mapping complete**: drive back to the start, log a summary |

Switching once a goal's frontier has been seen is what makes it fast: the LiDAR sees 2–3 m
ahead, so the robot looks into a corridor or a room from its entrance and moves on instead
of driving to the end. Three empty checks are needed because right after a loop closure the
map is being rebuilt, and one map can look empty for a moment. In RViz (`stage5.rviz`,
**Exploration** layer, `/explore/markers`): frontier cells as small squares (green =
reachable, grey = blacklisted, red = unreachable), the goal as an orange sphere, blacklisted
goals as black dots.

## Results

Recorded runs, `motion_profile:=ideal`, camera off, from the spawn point with an empty map:
`tools/exploration/explore_run.sh <world> <name>` (launch with `record:=true`, wait for the explorer's
"Back at the start", save the live `/map` with `tools/exploration/save_map.py`, stop).
Scored with `tools/exploration/explore_eval.py bags/<run> --reference <maze>.yaml --log
<launch log>`:

- **coverage**: of the true free space reachable from the start, the fraction the map has
  observed;
- **map**: wall precision / wall recall / free IoU, as in the earlier stages;
- **clearance**: the smallest distance between the robot's footprint (0.32 × 0.22 m, at its
  ground-truth pose) and a true wall over the whole run; < 0 would be a collision. Measured
  against the world's exact walls (`--world`: 2 cm plywood panels and 1 cm posts). *Corrected
  in Stage 6: first measured against the 5 cm reference map, whose walls look up to a cell
  thicker than the real panels, which gave 12.5 / 14.8 cm;*
- **SLAM ATE** of `map → base_footprint` (recorded TF) against ground truth.

| | maze_1 (6 × 5 m) | maze_3 (6 × 6 m) |
|---|---|---|
| Mapping complete | **146 s**, 28.4 m, 21 goals | **184 s**, 32.6 m, 26 goals |
| Back at the start | 216 s, 40.4 m | 203 s, 35.1 m |
| Blacklisted / Nav2 aborted | 0 / 0 | 1 / 0 |
| **Coverage** | **100 %** | **100 %** |
| Map (precision / recall / IoU) | 0.961 / 0.932 / 0.910 | 0.965 / 1.000 / 0.967 |
| **Min clearance** | **21.4 cm**, never under 5 cm | **15.1 cm**, never under 5 cm |
| SLAM ATE (first / best), max | 0.009 / 0.008 m, 0.033 m | 0.017 / 0.012 m, 0.046 m |

Times are simulated time. Images: [maze_1](stage5/explore_maze1.png) ·
[maze_3](stage5/explore_maze3.png) (the SLAM map with the true walls tinted red, unmapped
true free space in magenta, and the ground-truth path coloured by footprint clearance).

- **Both mazes fully mapped, no collision, no goal Nav2 gave up on.** The map is as good
  as or better than the hand-driven Stage 3 live run (0.926 / 0.820 / 0.892, but that one
  had stress + bias wheels, so it isn't a like-for-like comparison).
- **The robot rarely drives to the end of anything**: almost every goal was replaced by the
  next one before the robot reached it (in maze_1 all 21; in maze_3 all but the blacklisted
  one), because the LiDAR had already seen past it.
- **The one blacklisted goal** (maze_3, at (−1.32, −2.32)) was at the tip of a short wall,
  with the unknown space in the room on the other side: from the tip the LiDAR only sees
  past it at a grazing angle, so the frontier stayed after the robot arrived. Blacklisted,
  and a moment later the robot saw into the room from a little further on; the final map
  has no unknown space there. That spot is also the run's closest approach to a wall
  (15.1 cm). The earlier, unrecorded maze_3 runs behaved the same: 172–177 s to complete,
  one or no blacklisted goal.
- **SLAM stays accurate while driving itself**: 1–2 cm ATE, under 5 cm at worst, with
  ideal wheels.

## Running it: two process traps

- **`kill -INT` from a script does nothing to a background `ros2 launch`**: a
  non-interactive bash starts background jobs with SIGINT ignored (the same trap as the
  Stage 2 replay script). SIGTERM stopped the launch but left all its children running, and
  the next run then had two simulators, two SLAM nodes and two explorers; that run was
  thrown away. `explore_run.sh` now uses `set -m` (job control, so the launch gets SIGINT
  normally) and refuses to start while a live simulator, SLAM or explorer exists (by process
  state, because the container keeps dead "zombie" `slam_node` entries).
- The bag recorder only writes `metadata.yaml` when it is stopped cleanly; a run cut by a
  machine restart was unusable.

## Next

- Stage 5 is done for `ideal` wheels. Worth repeating on `stress` + `bias`, where odometry
  drifts and SLAM has more to correct, and on maze_2 / maze_4.
- Stage 6 (victims) needs the RGB-D camera, i.e. the slower simulation; the controller and
  the explorer must cope with 0.2× real time, or the camera's rate has to come down.
- Stage 4 (slam_toolbox comparison) is still open.
