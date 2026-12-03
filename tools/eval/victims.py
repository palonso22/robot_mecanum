"""Score reported victims against a world's true boxes. No ROS.

The worlds (`*_victimas.world`) hold red boxes `cuadrado_rojo_*` (victims) and boxes of other
colours `cuadrado_*` (false victims), as links with a pose in the world frame. Generated
worlds (Stage 8, tools/worlds/make_maze.py) add red things that aren't victims,
`distractor_rojo_<kind>_*` (cylinder, big or small box, poster): also false victims, so a
victim reported on one is scored "false victim distractor_rojo_cilindro_1", not "nothing". The robot
reports victims in its map frame, which is the world frame when SLAM starts at the spawn
pose (the origin); SLAM drift can rotate it a little, so `align()` offers the best-fit
rigid transform from the SLAM trajectory to ground truth, to tell tracker error from SLAM
drift.

    score(victims_xy, boxes) -> dict with
      hits:     [(box name, reported (x, y), error m)]  red box with a victim within radius
      missed:   [box name]                              red box with none
      false:    [(reported (x, y), "false victim <name>" | "nothing", distance m)]
      duplicates: extra victims on an already matched red box
"""
import math
import xml.etree.ElementTree as ET

import numpy as np

MATCH_RADIUS = 0.25        # m, a reported victim this close to a red box's centre is a hit
FALSE_RADIUS = 0.5         # m, a reported victim this close to another box "is" that box


def world_boxes(world_path):
    """[(name, x, y, is_victim)] of every cuadrado_* and distractor_* link in the world
    (world frame)."""
    root = ET.parse(world_path).getroot()
    out = []
    for model in root.iter("model"):
        mpose = [float(v) for v in (model.findtext("pose") or "0 0 0 0 0 0").split()]
        for link in model.findall("link"):
            name = link.get("name", "")
            if not name.startswith(("cuadrado_", "distractor_")):
                continue
            x, y = (float(v) for v in link.findtext("pose").split()[:2])
            c, s = math.cos(mpose[5]), math.sin(mpose[5])
            out.append((name, mpose[0] + c * x - s * y, mpose[1] + s * x + c * y,
                        name.startswith("cuadrado_rojo")))
    return out


def score(victims_xy, boxes, radius=MATCH_RADIUS, false_radius=FALSE_RADIUS):
    reds = [b for b in boxes if b[3]]
    others = [b for b in boxes if not b[3]]
    hits, false, duplicates, used = [], [], [], set()
    # Greedy, closest pairs first, each red box matched once.
    pairs = sorted((math.hypot(v[0] - b[1], v[1] - b[2]), i, b[0])
                   for i, v in enumerate(victims_xy) for b in reds)
    matched = set()
    for d, i, name in pairs:
        if d > radius or i in matched:
            continue
        if name in used:
            continue
        used.add(name)
        matched.add(i)
        hits.append((name, tuple(victims_xy[i]), d))
    for i, v in enumerate(victims_xy):
        if i in matched:
            continue
        near_red = min(reds, key=lambda b: math.hypot(v[0] - b[1], v[1] - b[2]), default=None)
        if near_red and math.hypot(v[0] - near_red[1], v[1] - near_red[2]) <= radius:
            duplicates.append((tuple(v), near_red[0]))
            continue
        near = min(others, key=lambda b: math.hypot(v[0] - b[1], v[1] - b[2]), default=None)
        if near and math.hypot(v[0] - near[1], v[1] - near[2]) <= false_radius:
            false.append((tuple(v), f"false victim {near[0]}",
                          math.hypot(v[0] - near[1], v[1] - near[2])))
        else:
            d = min((math.hypot(v[0] - b[1], v[1] - b[2]) for b in boxes), default=math.inf)
            false.append((tuple(v), "nothing", d))
    return {"hits": hits, "missed": [b[0] for b in reds if b[0] not in used],
            "false": false, "duplicates": duplicates}


def align(points_xy, theta, tx, ty):
    """Apply a rigid transform (rotate by theta, then translate) to (x, y) points."""
    c, s = math.cos(theta), math.sin(theta)
    p = np.asarray(points_xy, dtype=float).reshape(-1, 2)
    return np.stack([c * p[:, 0] - s * p[:, 1] + tx, s * p[:, 0] + c * p[:, 1] + ty], 1)


def summary(result):
    n_red = len(result["hits"]) + len(result["missed"])
    errs = [h[2] for h in result["hits"]]
    return (f"{len(result['hits'])}/{n_red} victims found"
            + (f" (median error {100 * float(np.median(errs)):.1f} cm)" if errs else "")
            + f", {len(result['false'])} false"
            + (f" ({', '.join(f[1] for f in result['false'])})" if result["false"] else "")
            + (f", {len(result['duplicates'])} duplicates" if result["duplicates"] else ""))
