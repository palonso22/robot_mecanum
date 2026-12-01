# Stage 7: the mission (7a, inspection)

2026-12-01 · branch `slam` · roadmap: [docs/SLAM_PLAN.md](../docs/SLAM_PLAN.md) ·
previous: [Stage 6 victim detection](stage6_victim_detection.md)

Stage 6 left one victim out of eight: a red box on maze_2 the explorer passed once, so the
camera saw it from a single place and the tracker (two viewpoints needed) never confirmed
it. Stage 7 turns "explore, then go home" into a mission that **goes back to look**. It has
three parts: 7a inspection (this note), 7b camera coverage, 7c time limit and return.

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

## Next

- 7b: camera coverage (send the robot where the camera hasn't looked).
- 7c: time limit (600 s), a reliable return, optional `expected_victims`.
- maze_1 and maze_2 again at 0.5 m/s with the gap fix; maze_4 (not used yet) in Stage 8.
