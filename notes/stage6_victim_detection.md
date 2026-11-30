# Stage 6: victim detection (6a) and navigation in the box worlds

2026-11-30 · branch `slam` · roadmap: [docs/SLAM_PLAN.md](../docs/SLAM_PLAN.md) ·
previous: [Stage 5 navigation and exploration](stage5_navigation_exploration.md)

Stage 6 adds the camera: find the victims (red boxes, 0.25 × 0.25 × 0.30 m) and ignore the
false victims (blue boxes of the same size). It is split into 6a (a detector for single
frames, offline), 6b (tracker: map check and multi-view confirmation, offline) and 6c (the
live node). This note covers 6a, and the navigation work it needed first: the victim worlds
put the boxes **in narrow passages**, and the Stage 5 setup could not drive there.

## The camera and the simulation speed

`stage0.launch.py ... rgbd_camera:=true camera_rate:=10` (new `camera_rate` option, default
30, down to the xacro's `update_rate`). Rendering the camera is the most expensive part of
the simulation: with SLAM, Nav2 and the explorer running, 0.24× real time at 30 Hz,
0.13–0.17× at 10 Hz (on a loaded machine, not a like-for-like comparison), 0.44× with the
camera off. Navigation tests below ran with the camera off unless noted.
`stage6.rviz` adds the camera image and the navigator's markers. Keep its Camera display
enabled: a disabled Image display crashes RViz Humble at start-up (Stage 5).

## Navigation in the box worlds

### The problem

The boxes leave gaps of **0.275–0.55 m** to the walls; the robot is 0.32 × 0.22 m, and
turning on the spot sweeps a 0.39 m circle. With the Stage 5 setup on `maze_1_6x5_victimas`
the explorer judged the areas behind the boxes unreachable (`robot_radius` 0.20 = room to
turn anywhere): **77 % coverage**.

### What was tried

| Run (`maze_1_6x5_victimas`) | Coverage | Mapping complete | Back at start | Closest to a real wall |
|---|---|---|---|---|
| Nav2 RPP, explorer radius 0.20 | 77.3 % | 101 s | yes | 2.6 cm |
| Nav2 DWB (holonomic) | 99.4 % | 173 s | no (stalled) | 3.0 cm |
| ours, no gap mode | 96.7 % | 138 s | no (blocked) | 2.0 cm |
| **ours, gap mode** | **99.4 %** | **155 s** | **yes** | 1.2 cm |

- **RPP** only drives forward and turns. With its heading off it turns on the spot first;
  inside a gap beside a box there is no room, and it refused ("collision ahead") or, before,
  swept a corner close to a wall.
- **DWB** in holonomic mode (sideways speed) got everywhere, but stalled: its Oscillation
  critic forbids reversing a direction until the robot has moved 5 cm, which Nav2's
  recoveries and the sideways moves keep tripping (288 of 767 sampled motions ruled out in
  one cycle). Its scores also favoured crawling and turning over driving.
- A first clearance measure against the 5 cm reference map said RPP had gone 2.3 cm *into*
  a wall. Wrong: the map draws the 2 cm plywood panels a cell or more thick.
  `explore_eval.py --world` now measures against the world's exact panels, posts and boxes
  (the Stage 5 note's clearances were corrected the same way). Lesson: check a "collision"
  against the real geometry before acting on it.
- **The coverage jump** (77 → 99 %) came from the explorer's `robot_radius` (0.20 → 0.15),
  not from the controller: the planner already planned through the gaps.

### Our navigator (`sar_navigation`)

Following the idea of using the LiDAR directly in narrow places, Nav2's controller is
replaced (`nav.launch.py controller:=ours`; Nav2's planner stays and plans the route):

- [follower.py](../src/sar_navigation/sar_navigation/follower.py) (no ROS, 23 tests): moves
  toward a carrot 0.4 m ahead with forward **and sideways** speed, turning to face the path
  0.8 m ahead. Tries candidate commands from most to least like that wish (slower,
  path-hugging carrots, line up on the spot, slide 45°); each is projected 0.6 s and kept
  only if the footprint stays **2 cm from every LiDAR point**. Within 6 cm of anything it
  slows down (the scan is up to 0.1 s old).
- **Gap mode**: walks the path, takes the nearest LiDAR point on each side, and the
  narrowest pair gives the gap's width, centre and axis (the yellow cross in RViz). Below
  0.45 m: go to an entry point 0.35 m before it on the axis, line up, pass along the axis
  centred with sideways speed.
- [navigator_node.py](../src/sar_navigation/sar_navigation/navigator_node.py): serves
  `navigate_to_pose` (the explorer is unchanged), replans every second, runs at 10 Hz of
  *simulated* time, checks the smoothed command too, and when blocked, stuck or unplannable
  backs off toward the most open side and retries once before giving up (the explorer then
  blacklists the goal).
- Planner and follower must agree on the robot's size: the global costmap's footprint is
  padded by the same 2 cm, the explorer's `robot_radius` is 0.15 m, and
  `cost_travel_multiplier` 4 keeps paths off wall tips where there is room. A more cautious
  5 cm / 0.17 m avoided hard squeezes but closed maze_3's 0.375 m gaps (the SLAM map draws
  walls thicker than they are): 72.6 % coverage.

Results, our navigator (camera off):

| World | Coverage | Mapping complete | Back at start | Closest to a real wall |
|---|---|---|---|---|
| `maze_1_6x5_victimas` | 99.4 % | 155 s | yes | 1.2 cm |
| `maze_3_6x6_victimas` | 99.4 % | 146 s | yes | 0.3 cm |
| `maze_2_6x5_victimas` | 99.4 % | 121 s | no | 2.8 cm |

(maze_3 ran before the "slow down near walls / check the smoothed command" fixes; maze_2
after them.) Blacklisted goals were all frontiers hidden behind a box.

**Known issue (for Stage 7):** the navigator still stalls now and then, mostly on the long
drive home: the planner plans positions only, and some of its paths need manoeuvres (line
up, slide, turn) the follower can't always find. Mapping is not affected. A planner that
plans headings too (Smac State Lattice with omni primitives) would be the principled fix.

## 6a: the detector

[detector.py](../src/sar_perception/sar_perception/detector.py) (no ROS, 17 tests on
synthetic frames). One colour image and the depth image registered to it (Gazebo renders
both from the colour camera, like the Astra) go through four gates; every rejected blob
keeps the name of the gate that rejected it:

1. **colour**: HSV red (both ends of the hue circle, saturation ≥ 120, value ≥ 50),
   morphological opening, connected components ≥ 40 px;
2. **border**: a blob touching the image border is only partly in view, skip it;
3. **depth**: median depth of the blob (robust to edge pixels on the wall behind), 0.3–2.5
   m; blob centre at that depth, pushed half a box back along the ray (the camera sees the
   front face) = box centre;
4. **size**: 0.17–0.42 m wide, 0.20–0.40 m tall, fill ≥ 0.6, bottom on the floor.
   **Partly hidden boxes**: a blob too narrow for a box is accepted if something nearer is
   right beside it (a wall edge), checking only height, fill and floor, and the centre is
   placed half a box in from the visible edge. In the narrow-passage worlds the camera
   often sees a box only like that.

### Test data: scripted viewpoints

The explorer drives where the LiDAR hasn't seen, not where the camera sees the boxes: its
first recording gave 0 detections (each box seen only half hidden or right up close; 19
with the hidden-box rule). [view_boxes.py](../tools/perception/view_boxes.py) /
[views_run.sh](../tools/perception/views_run.sh) use the world's true box positions (fine
for test data) to drive to 2–3 viewpoints per box, 0.3 m clear of everything and reachable
without gaps under 0.36 m, turn to face the box and hold 2 s, recording the camera.
[detector_from_bag.py](../tools/perception/detector_from_bag.py) runs the detector on every
frame and places detections in `map` with the SLAM pose and, separately, the true pose.

### Results

| World | Viewpoints reached | Detections (red boxes) | On blue boxes / on nothing | Error, true pose | Error, SLAM pose | SLAM ATE (first / best fit) |
|---|---|---|---|---|---|---|
| maze_1 | 7 / 9 | 140 (2 boxes: 45, 95) | **0 / 0** | 0–2 cm | 11–17 cm | 11.4 / 1.5 cm |
| maze_2 | 7 / 10 | 277 (3 boxes: 146, 40, 91) | **0 / 0** | 1.6–3.7 cm | 1.4–15 cm | 8.6 / 1.1 cm |
| maze_3 | 12 / 12 | 302 (3 boxes: 71, 179, 52) | **0 / 0** | 1.5 cm | 1.5–3.5 cm | 2.8 / 1.1 cm |

Every red box was detected, also the ones whose viewpoints weren't reached (seen on the
way). Rejected blobs were nearly all "border" (box partly out of the image) or "range"
(farther than 2.5 m).

Images: [maze_1](stage6/detections_maze1.png) · [maze_2](stage6/detections_maze2.png) ·
[maze_3](stage6/detections_maze3.png) (SLAM map, true boxes as squares, every accepted
detection placed with the SLAM pose)

- **No false victim** in any world: the blue boxes, seen straight on from 0.8 m, never pass
  the colour gate, and nothing else in the worlds is red.
- **The detector is accurate**: 1.5 cm median from the true box centre with the true pose.
- **SLAM decides the reported position.** In the first maze_1 recording SLAM's map came out
  rotated 3–4° from the world (heading error picked up in the first turns, kept all run:
  11 cm ATE, 1.5 cm after a best-fit rotation; map precision/recall 0.69/0.73), so the
  detections were 11–17 cm off in world coordinates while consistent within the map.
  The same happened in maze_2 (8.6 cm ATE, 1.1 cm after the best-fit rotation), not in
maze_3: **a heading drift in 2 of 3 camera-on runs**, not a one-off. (A second maze_1
recording, to see whether it repeats there, was interrupted by a restart: still to do.)

## Next

- 6b: `tracker.py` (gate 5, the detection next to occupied map cells; gate 6, confirm a
  victim after several detections from ≥ 2 viewpoints ≥ 0.3 m apart) and
  `tools/eval/victims.py`, offline on these recordings.
- Stage 3's open issue, the front-end's yaw jumps at turns, now matters for victim
  positions.
