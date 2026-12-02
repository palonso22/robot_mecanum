# Stage 7: the mission (7a inspection, 7b camera coverage, 7c limits and fixes)

2026-12-01 · branch `slam` · roadmap: [docs/SLAM_PLAN.md](../docs/SLAM_PLAN.md) ·
previous: [Stage 6 victim detection](stage6_victim_detection.md)

Stage 6 left one victim out of eight: a red box on maze_2 the explorer passed once, so the
camera saw it from a single place and the tracker (two viewpoints needed) never confirmed
it. Stage 7 turns "explore, then go home" into a mission that **goes back to look**. It has
three parts, all in this note: 7a inspection, 7b camera coverage, 7c time limit and return
(plus the fixes the 7b runs called for).

## How it works

New package `sar_mission` (launch `mission:=true`, instead of `explore:=true`):

- [mission.py](../src/sar_mission/sar_mission/mission.py), no ROS: the decisions, one action
  per step (`goto`, `cancel`, `resume` mapping, `return`). States MAPPING <-> INSPECTING ->
  RETURNING -> DONE. 16 tests.
- [inspection.py](../src/sar_mission/sar_mission/inspection.py), no ROS: where to look at a
  candidate from. A passable cell 0.8-1.5 m from it (best 1 m), its camera at least 0.3 m
  from where the candidate was already seen (a *new* viewpoint for the tracker), a clear line
  of sight through known free cells, and room to turn there (0.23 m from any wall: the
  robot faces the candidate on arrival). Cheapest by metres driven. 6 tests.
- [mission_node.py](../src/sar_mission/sar_mission/mission_node.py): the explorer (same
  frontier logic) plus the mission. Perception tells it what needs a look on
  `/sar/to_inspect` (JSON on a String topic: kind, id, position, viewpoints).

**When**: a candidate whose inspection pose is at most 2 m of driving away is inspected
**right away, during mapping** (the robot is next to it); farther ones wait until mapping is
done, then nearest first. At the pose the robot looks for 2 s; still undecided, one more
pose; then it is given up. A candidate confirmed on the way cancels the drive.

**What gets inspected**: unconfirmed red candidates, and LiDAR **proposals** (box-shaped
clusters of any colour) nobody has decided yet. Two additions in perception make the second
work:

- **Non-victims by "not red" votes**, as in the jar_challenge: whenever the camera has a clear
  view of a proposal (centred, 0.7-1.6 m, its face where the LiDAR says), it votes "red",
  "not red", or "wall" (the depth image shows it taller than a box: a wall end). Four "not
  red" votes make it NOT A VICTIM whatever its colour; no distractor is red.
- **Proposals must stand free in the map** (`fusion.free_standing`): a box is a small blob of
  occupied cells, a wall end the tip of a long one. On the saved maps of the three worlds:
  14/14 boxes free-standing, 25/25 wall ends attached. Before this, 2 of 5 inspections in a
  maze_2 run went to wall ends.

## What else had to change

- **The navigator ignored the goal's heading**: the robot reached an inspection pose facing
  away from the box (41 deg instead of -104 deg) and never saw it. It now turns in place to
  the heading at the end (LiDAR-checked). Only inspection goals ask for one; frontier goals
  and the return home don't (a turn there is just a risk near wall corners).
- **Narrow gaps.** Every box stands in a corner of its cell, leaving 0.28-0.45 m to the walls:
  the 0.22 m robot fits, but can't turn there (its corners sweep a 0.39 m circle). Nine
  recorded "blocked" moments replayed offline: the follower stayed stuck in 8. Changes, the
  turning ones from the jar_challenge's narrow-passage manoeuvre:
  - no room to turn: translate only;
  - little room (under 10 cm): line up with the path's *axis*, front or back, never turning
    more than 90 deg; and a turn must leave the robot able to go on toward the carrot, judged
    where the turn ends ("turn outside the gap, not inside");
  - when every usual move fails, a fan of translations up to 105 deg either side (sliding
    along a wall, edging diagonally back). Not the jar_challenge's full circle: backing
    straight out made it dither at dead ends; that stays the navigator's recovery.

  Replayed: all 8 valid cases get out (15 s each), the margin kept.
- **A gap-mode wiggle** (maze_1, 30 s on one spot, then the goal blacklisted and a corner left
  unmapped): lined up at a gap's entry, gap mode handed back control; the normal steering
  turned toward the path's bend after the gap, gap mode turned back. Now lined up means pass.
- **Top speed 0.5 m/s** (was 0.25): 0.25 where there is little room to turn, 0.15 within 6 cm
  of anything (the scan is up to 0.1 s old when used).
- **Perception CPU**: proposals got a box from every scan and kept all of them; medians over
  thousands of points per update put perception at 86 % CPU. Each now keeps its last 100.
- The navigator logs what it was trying when it gives up on progress.

## Results

Live, `mission:=true`, scored with [victims.py](../tools/eval/victims.py) and
`explore_eval.py --world` (exact walls and boxes):

| World | Top speed | Victims | Error | False | Non-victims | Inspections | Blocked | Closest | Coverage | Back home |
|---|---|---|---|---|---|---|---|---|---|---|
| maze_1 | 0.25 m/s | **2/2** | 0.8 cm | 0 | 2/2 | 2 | 0 | 2.2 cm | 96.4 % | 225 s |
| maze_2 | 0.25 m/s | **3/3** | 1.2 cm | 0 | 2/2 | 5 | 0 | 1.9 cm | 99.3 % | 199 s |
| maze_3 | 0.5 m/s | **3/3** | 1.8 cm | 0 | 2/2 | 7 | 0 | 1.1 cm | 99.4 % | 190 s |

Image: [maze_2 run](stage7/maze2_mission.png), the path coloured by clearance to the real walls.

- **8/8 victims, 0 false** (Stage 6: 7/8). The maze_2 box missed in every earlier run was
  confirmed by an inspection during mapping. Every blue box labelled NOT A VICTIM.
- **No inspection went to a wall** once proposals had to stand free; none was given up.
- **0 blocked** (earlier runs: 1-4 per run). maze_1 still lost 30 s to the gap-mode wiggle
  (fixed after that run, so maze_3 ran with the fix).
- **Time near walls**: 15-30 s of a ~200 s mission within 5 cm of something, at about 40 % of
  the open-space speed; ~25-35 s stopped 10-20 cm from walls, mostly turning on the spot.
- **Closest 1.1 cm** (maze_3) happened at 0.15 m/s passing a wall corner diagonally, under
  2 cm for 1.9 s: not the speed; the LiDAR's rays are ~1 deg apart and a corner can fall
  between them.
- maze_1 and maze_2 ran at 0.25 m/s, maze_3 at 0.5 (open-space speed 0.31 m/s against
  0.19-0.21); the three are not a speed comparison.

The simulation runs at ~0.19x real time with the camera on, so a 200 s mission takes about
17 minutes to watch.

## 7b: camera coverage

The LiDAR maps the maze before the camera has looked at all of it. Measured offline on the 7a
runs, the camera had seen 84-89 % of the floor when mapping ended. A victim in the part it
missed is never found. 7b keeps track of what the camera has seen and, after mapping and the
inspections, drives to look at what's left.

- **The seen grid** ([coverage.py](../src/sar_perception/sar_perception/coverage.py), no ROS,
  5 tests). This comes from the depth image, not from the camera's field of view on the map,
  so it knows that a box hides what's behind it. Each frame gives ~40 view rays (one per
  column band, leaving out the 12 px border where the detector can't use a box). Each ray goes
  along the floor until the depth image shows something 3-30 cm tall in its column (a box or
  a wall), and at most 2 m (the detector's range). Perception marks every second frame on a
  fixed 20 x 20 m grid at 5 cm and publishes it on `/sar/seen` (RViz: "Seen by the camera").
- **The floor that matters**: free cells of the map that are at least 0.13 m from walls,
  where a box's centre could stand.
- **The search pose** ([search.py](../src/sar_mission/sar_mission/search.py), no ROS, 6
  tests). Candidate poses are reachable cells every 0.2 m with room to turn, each with 12
  headings. For each one, a fan of 9 rays across the usable field of view is stopped by walls
  and unknown cells. The gain is the area of unseen floor the fan covers, and the score is
  gain / (metres of driving + 0.5). Only poses that see at least 0.25 m² compete. At the pose,
  the robot faces the heading and looks for 1 s.
- **The mission** gets a SEARCHING state, after the inspections. It stops when 95 % of the
  floor that matters has been seen, when no pose is worth a trip, or after 15 poses.

[coverage_from_bag.py](../tools/perception/coverage_from_bag.py) measures the same thing
offline from a recorded run. It also gives the time each box first came into view, and an
image. Live and offline agree to 0.1 %.

**One bug found on maze_4.** The best score was picked first and checked against the minimum
gain afterwards. A pose next to the robot seeing 0.20 m² won on score over one 6 m away seeing
a whole corridor (~1 m²), was rejected, and the search stopped with 11 % unseen. Now only
poses above the minimum compete.

**Clearance at speed.** In the first maze_4 run the robot passed a wall corner with 0.8 cm to
spare at 0.33 m/s. The scan is up to 0.1 s old when it's used, so the clearance the follower
needs now grows with speed above 0.15 m/s (0.1 s x the extra speed). Growing it from zero
made the robot dither sideways in narrow places. On the rerun, at the same corner, the robot
slowed to 0.09 m/s and kept 1.9 cm.

### Results

Live, `mission:=true`, top speed 0.5 m/s, all four mazes. maze_4 is new: it has metal walls
and was not used in earlier stages.

| World | Victims | Error | False | Non-victims | Seen when mapping ended | Search | Seen at the end | Blocked | Closest | Back home |
|---|---|---|---|---|---|---|---|---|---|---|
| maze_1 | **2/2** | 2.3 cm | 0 | 2/2 | 88.5 % | 2 poses | **98.0 %** | 0 | 2.1 cm | 254 s |
| maze_2 | **3/3** | 1.8 cm | 0 | 2/2 | 97.1 % | not needed | 97.1 % | 0 | 1.5 cm | 158 s |
| maze_3 | **3/3** | 12.9 cm | 0 | 2/2 | 97.7 % | not needed | 97.7 % | 0 | 1.4 cm | 211 s |
| maze_4 | **2/2** | 1.2 cm | 0 | 2/2 | 93.9 % | 1 pose | **98.9 %** | 0 | 1.9 cm | 185 s |

Image: [maze_4 coverage](stage7/maze4_coverage.png). Green is floor the camera saw, orange
floor it never saw, and the line is the camera's path.

- **10/10 victims, 0 false; every blue box labelled NOT A VICTIM.**
- **The search finds what mapping missed.** On maze_4 one pose 5.6 m away looked down a
  corridor the explorer had passed sideways (+1.02 m²). On maze_1, two poses took coverage
  from 88.5 % to 98 %. The rest is slivers behind boxes and in corners, under 0.25 m² each.
- **maze_3's 12.9 cm comes from SLAM, not 7b.** At 28 s, at 0.5 m/s while turning at ~50
  deg/s, scan matching picked up a 2 deg heading error. (The cause given here at the time,
  scans not corrected for motion, was wrong: see 7c.) A loop closure fixed the pose at
  ~195 s. But two victims had been confirmed in between, and they are stored in map
  coordinates, which a loop closure doesn't move. 2 deg at 3 m from the start is ~10 cm. The
  7a maze_3 run, at the same speed, was lucky (2.6 cm average pose error against 9.6 cm here).
  To fix in 7c.
- maze_2 gave up one red candidate after two looks: a double of a box already confirmed. It
  reported nothing false.

## 7c: time limit, return, and fixes

### SLAM: the maze_3 heading error

The 7b guess was motion skew. It's not: the simulated LiDAR takes the whole scan in one
instant (`time_increment` 0), so there is nothing to deskew and no reason to cap the turn
rate. Replaying the recording scan by scan showed the real cause. When a turn brings a new
wall into view right next to the end of a wall already in the map, point-to-line ICP pairs
the new wall's points with the old wall's end, whose line runs the other way. Those pairs
pull the match round by 0.5-1 deg; the jump is accepted (small, good inlier ratio) and
stays in the keyframes until a loop closure.

Fix, in `icp.py`:

- **normal check**: a pair only counts if the scan point's normal and the reference point's
  normal agree within 30 deg. A new wall's points have no partner on a perpendicular wall;
- **robust weights** (Huber, 0.01 m): the pairs that get through with a large residual pull
  less;
- **better normals**: the check first rejected half of the good pairs (39.5 cm error on the
  noisiest recording) because normals from 6 neighbours were 25-35 deg off on average. Now
  15 neighbours for a scan, 3 per keyframe (30 for 10 keyframes) for the reference.

A unit test rebuilds the situation: the old ICP turns > 0.5 deg, the new one < 0.1 deg.

**Loop closure keeps the plain ICP.** With the guards, its verification passed maze
look-alikes: on a live maze_1 run, three closures 1.42 m off got through (SLAM error 74 cm
at worst), because the guards drop exactly the pairs that show a look-alike doesn't fit.
Verifying with plain ICP rejects them again.

Offline, full SLAM on nine recordings (four ideal-odometry mission runs, the Stage 3 stress
runs with noisy and biased odometry): **0 wrong closures**, online error at most 3.7 cm
everywhere (e.g. 2.4 cm with odometry 85 cm off; 1.9 cm on the old Stage 3 live run, which
had 10 cm).

### Victims follow the map

SLAM publishes every keyframe pose on `/slam/keyframes`. The tracker stores each detection
and viewpoint relative to the newest keyframe when it is added; after a loop closure
perception recomputes all of them from the new keyframe poses, merges candidates that now
overlap and confirms any that became ready (two copies of one box placed 0.5 m apart by
drift become one victim: unit test). On maze_2, all 49 closures moved victims and boxes, by
at most 0.8 cm: with the ICP fix there is little drift left to correct.

### Mission fixes

- **Inspections that didn't count**: a new viewpoint was placed 0.30 m from the old one, the
  tracker's spacing for a second viewpoint, but the robot stops up to 0.15 m from its goal,
  so it could arrive too close and the look didn't count. Now 0.45 m.
- **Searching empty rooms**: the search went back to rooms the LiDAR had mapped completely,
  only because the camera hadn't looked at every patch of floor. But the LiDAR maps every
  box in its view, and perception inspects them. So now the search only counts unseen floor
  within 0.35 m of a **LiDAR blind spot**: an unknown patch next to free floor, at least
  0.15 m wide, that isn't the inside of a mapped box or wall, or the outside of the maze.
  The camera now sees less of the floor (72-87 % in the runs below, against 97-99 % in 7b),
  but what it skips is floor the LiDAR has already shown to be empty.
- **Dithering at a goal**: a path that ended 18 cm short of a frontier goal (the goal too
  close to a wall) left the robot rocking for 30 s. The navigator now ends such a goal after
  2 s within 5 cm of the path's end: success if it is within 0.30 m and has no heading
  (frontiers, home), abort otherwise.

### Time limit, expected victims, return

`mission.go_home_reason()`, checked every second while mapping or inspecting:

- `expected_victims` (launch `expected_victims:=n`, default 0 = unknown): once that many are
  confirmed, go home now, whatever the robot is doing;
- `time_limit_s` (launch `time_limit:=s`, default 600 s of simulated time): go home when the
  time left is at most 1.5 x (path home / 0.2 m/s) + 20 s. 0.2 m/s is the slowest
  whole-mission mean speed in the live runs (0.21-0.26 m/s, stops included);
- a failed drive home is tried again, 3 times in all.

| Test | What happened | Back home |
|---|---|---|
| maze_1, `time_limit:=120` | at 39 s, 8.2 m from home: needs ~82 s, 81 s left: home | 74 s, 1/2 victims |
| maze_2, `expected_victims:=3` | third victim confirmed during an inspection at 106 s: home | 115 s (full mission: 155 s), 3/3 |

The estimate is cautious: the 8.2 m took 35 s. Kept that way on purpose: it has to cover a
blocked path or a retry, and out of 600 s it costs about the last 40 s. The retry has not
been needed in any run so far.

### Results

Live, `mission:=true`, all of 7c except the time limit (default 600 s, never reached):

| World | Victims | Error | False | Inspections | Blocked | Closest | SLAM mean / max | Search | Seen | Back home |
|---|---|---|---|---|---|---|---|---|---|---|
| maze_1 | **2/2** | 0.9 cm | 0 | 3 settled, 0 given up | 0 | 1.6 cm | 1.0 / 2.0 cm | none | 86.9 % | 159 s |
| maze_2 | **3/3** | 0.8 cm | 0 | 5 settled, 0 given up | 0 | 1.8 cm | 0.7 / 1.2 cm | none | 72.4 % | 155 s |
| maze_3 | **3/3** | 0.5 cm | 0 | 8 settled, 0 given up | 0 | 2.0 cm | 0.4 / 1.4 cm | none | 84.0 % | 162 s |
| maze_4 | **2/2** | 2.3 cm | 0 | 5 settled, 0 given up | 0 | 1.8 cm | 0.4 / 1.1 cm | none | 86.0 % | 168 s |

(maze_4 ran before the victims followed the keyframes; maze_2 and maze_3 with everything.)

- **10/10 victims, 0 false, nothing given up, never blocked.** maze_3's victim error went
  from 12.9 cm (7b) to 0.5 cm.
- **Faster**: 155-168 s home, against 158-254 s in 7b. No search trips: in every maze the
  LiDAR left no blind spot worth one.
- Ground truth is now in RViz (`stage6.rviz`): the orange trail is the true path, the blue
  one SLAM's.

## Next

- Stage 8: many generated mazes, to see how often each part fails.
- The return retry and the navigator's end-of-path rule haven't been needed live yet.
