# Stage 6: victim detection and navigation in the box worlds

2026-11-30 · branch `slam` · roadmap: [docs/SLAM_PLAN.md](../docs/SLAM_PLAN.md) ·
previous: [Stage 5 navigation and exploration](stage5_navigation_exploration.md)

Stage 6 adds the camera: find the victims (red boxes, 0.25 × 0.25 × 0.30 m) and ignore the
false victims (blue boxes of the same size). It is split into 6a (a detector for single
frames, offline), 6b (tracker: map check and multi-view confirmation, offline) and 6c (the
live node, with camera + LiDAR fusion). This note covers all three, and the navigation work they needed first: the victim worlds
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

## 6b: the tracker

[tracker.py](../src/sar_perception/sar_perception/tracker.py) (no ROS, 9 tests) takes each
accepted detection, placed in `map`, and adds the two gates that need more than one frame:

5. **map check**: the detection must be within 0.2 m of an occupied cell of the SLAM map
   (a real box is solid, so the LiDAR sees it too); otherwise it is "floating" and rejected;
6. **multi-view confirmation**: a detection within 0.35 m of a candidate joins the nearest
   one, else it starts a new **candidate**. A candidate becomes a **victim** after ≥ 5
   detections from ≥ 2 camera positions ≥ 0.3 m apart, with a spread (median distance of
   its detections to its position) under 0.15 m. Its position is the median of its
   detections; candidates that come within 0.35 m of each other are merged.

[tools/eval/victims.py](../tools/eval/victims.py) (6 tests) scores reported victims against
the world: a red box with a victim within 0.25 m is found, other reports are false (near a
blue box, or near nothing) or duplicates. [victims_from_bag.py](../tools/perception/victims_from_bag.py)
runs detector + tracker over a recording and scores the victims twice: as reported, and
after the best-fit rigid transform of the SLAM trajectory onto ground truth (to separate
tracker error from SLAM drift). The recordings have no `/map`, so gate 5 uses the map saved
at the end of each run.

| Recording | Victims found | False | Median error, as reported | SLAM-aligned | SLAM best-fit rotation |
|---|---|---|---|---|---|
| maze_3 viewpoints | **3 / 3** | 0 | 2.4 cm | 1.4 cm | −0.5° |
| maze_2 viewpoints | **3 / 3** | 0 | 7.3 cm | 2.5 cm | +1.7° |
| maze_1 viewpoints | **2 / 2** | 0 | 14.0 cm | 1.9 cm | −2.9° |
| maze_1 explorer, our navigator | **2 / 2** | 0 | 9.9 cm | 9.7 cm | −0.1° |
| maze_1 explorer, DWB | **2 / 2** | 0 | 6.0 cm | 5.7 cm | −0.2° |

Images: [maze_1 viewpoints](stage6/victims_maze1_views.png) ·
[maze_1 explorer](stage6/victims_maze1_explore.png)

- **Every red box became exactly one victim** (12 of 12 across 5 recordings), never split
  in two, and no false victim. Each confirmed from 2–9 viewpoints, spread 0.4–5.7 cm.
- **While only exploring** (the explorer drives where the LiDAR hasn't seen, not toward the
  boxes), glimpses were enough: 6–33 detections per box from 2–3 places. Those views are
  oblique or partly hidden, hence 6–12 cm after alignment.
- **The rest of the error is SLAM's rotation**: up to 17 cm as reported, under 2.5 cm after
  the best-fit alignment in the viewpoint runs. Still inside the 0.25 m match radius.
- **Gate 5 never fired**: no recording has a floating detection. It is proven by its unit
  tests only.

## 6c: live, and camera + LiDAR fusion

### The live node

[perception_node.py](../src/sar_perception/sar_perception/perception_node.py) runs the
detector and tracker on the camera during exploration (`perception:=true`), publishing
`/sar/candidates`, `/sar/victims` (latched) and `/sar/markers` for RViz: red cylinders =
victims, blue cubes = boxes of another colour ("not a victim"), spheres = unconfirmed
candidates, dots = single detections. Two things had to change from offline:

- **The pose at the image's time.** SLAM publishes `map -> odom` once per scan, so the pose
  for a new image is often not there yet. Looking it up with a timeout dropped 227 of 300
  frames; now frames wait in a short queue until TF has their pose (up to 1 s).
- **The map check moved from detections to candidates.** Live, a box glimpsed for the first
  time is usually not in the map yet (keyframes, a map a second): checking each detection
  threw away 46 % of them, exactly the rare first glimpses. Now the candidate is re-checked
  on every map update ("VICTIM confirmed once the map showed the box").

### Fusion: the LiDAR confirms the camera

The camera knows the colour, the LiDAR knows where solid things are.
[lidar_boxes.py](../src/sar_perception/sar_perception/lidar_boxes.py) finds box-shaped objects
in each scan: clusters split at range jumps, a straight face or an L, at most a box side
long, standing out in front of what is behind them. [fusion.py](../src/sar_perception/sar_perception/fusion.py)
pairs them with the camera's blobs:

- both in `map`, each with the pose at its own timestamp (the scan's, the image's), so the
  robot's motion between them cancels out; the cluster is projected into the image and
  matches a blob when its points fall in the blob's columns at the blob's depth (±0.2 m);
- a paired detection is placed at the **cluster's centre**; a red blob with **no** cluster
  is rejected. This replaces the map check: no waiting for the map to draw the box;
- whole LiDAR boxes, whatever their colour, are tracked too: **proposals**, grey cubes in
  RViz ("a box is here, the camera hasn't seen its colour"), for Stage 7 to go and look.

The LiDAR (0.18 m high) sees the 0.30 m boxes well, but the first version paired only 38 of
74 red detections on maze_1. Most misses were **boxes partly hidden behind a wall edge**, the
same view that gave the camera its hidden-box rule: the scan just past one end is the
nearer wall, so the cluster failed "stands out in front". Now one end may be hidden if the
other stands out; a straight face seen that way gets its centre half a box in from the
free end (the box's real edge). Partly hidden clusters only pair with a coloured blob: on
their own they look like a stretch of wall seen past a corner (4x more clusters away from
any box), so they are never proposals.

### Results

Offline, the live recordings with and without fusion
([victims_from_bag.py](../tools/perception/victims_from_bag.py), `--camera-only` = 6b):

| Recording | Victims, camera / fusion | False | Median error, camera → fusion | Red blobs with no LiDAR box |
|---|---|---|---|---|
| maze_1 live | 2/2 / 2/2 | 0 | 4.0 → **1.2 cm** | 8 of 74 |
| maze_3 live | 3/3 / 3/3 | 0 | 1.0 → 0.8 cm | 1 of 105 |
| maze_2 live | 2/3 / 2/3 | 0 | 7.9 → 7.9 cm | 5 of 99 |

Live, with the explorer:

| Run | Victims | False | Median error | Non-victims | Notes |
|---|---|---|---|---|---|
| maze_3, camera | **3/3** | 0 | 1.0 cm | 2 blue | back at the start |
| maze_1, camera | **2/2** | 0 | 4.0 cm | 2 blue | back at the start, 212 s |
| maze_2, camera | 2/3 | 0 | 7.9 cm | 2 blue | back at the start, 142 s |
| maze_2, **fusion** | 2/3 | 0 | 6.3 cm (1.5 SLAM-aligned) | 1 blue | back at the start, 178 s; 7 proposals |

Images: [maze_1, fusion](stage6/victims_maze1_fusion.png) ·
[maze_2, fusion](stage6/victims_maze2_fusion.png)

- **No false victim anywhere**, with or without fusion: the camera's gates 1–4 and the
  two-viewpoint rule were already enough in these worlds. The fusion's gain is in the
  **position**: the LiDAR's range beats the depth image's, e.g. 4.0 → 1.2 cm on maze_1.
  What remains is SLAM's rotation (maze_2: 6.3 cm as reported, 1.5 cm aligned).
- **The maze_2 miss is not a detection problem.** The red box at (1.03, −1.90) gets 6–8
  detections, all paired with a LiDAR box, but from **one viewpoint** only: the explorer
  passes it once. Fusion can't add a second view; going back to look (Stage 7) can.
- **Proposals**: both blue boxes are among them in every world, plus 3–11 false ones at wall
  ends and junctions. Fine for display; a mission that inspects them would waste trips.
- **Run hygiene**: a launch started with `bash -c '... &'` inherits SIGINT ignored, kept
  running after "Back at the start" and recorded 3.7 GB until the disk filled.
  `explore_run.sh` now escalates to SIGTERM/SIGKILL of the process group.

## Next

- Stage 7: the mission. Go back to look at candidates seen from one viewpoint (the maze_2
  miss) and, optionally, at LiDAR proposals; fix the navigator's stalls on the way home.
- Stage 3's open issue, the front-end's yaw jumps at turns, decides how far victims are
  from where the robot reports them (up to 17 cm offline, 6 cm live on maze_2).
- Still to do from 6a: a second maze_1 viewpoint recording, to see whether SLAM's 3–4°
  rotation repeats there.
