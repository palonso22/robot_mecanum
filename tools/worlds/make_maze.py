#!/usr/bin/env python3
"""Stage 8: generate a random maze world with victims, distractors and windows.

    python3 tools/worlds/make_maze.py --seed 7 [--rows 7 --cols 7] [--loops 0.15]
        [--windows 4] [--victims 3] [--distractors blue:2,cylinder:1,big:1,small:1,poster:2]
        [--out-dir worlds/generated] [--name maze_gen_7]

The maze lies on the official mazes' 1 m grid with the same walls (0.02 m thick, 0.6 m
tall), drawn as plain boxes: a random spanning tree (every cell reachable), then each
remaining interior wall removed with probability `--loops`, so there are loops to close.
The robot starts in cell (0, 0), whose centre is the world origin.

- **Windows**: interior walls with an opening 0.5 m wide from 0.21 to 0.45 m above the
  floor: above the LiDAR's beam (0.181 m), so the LiDAR sees a wall, while the camera
  (0.109 m) looks up through it.
- **Victims**: red boxes 0.25 x 0.25 x 0.3 m (`cuadrado_rojo_<k>`, as in the official
  worlds), next to a wall of their cell so the corridor stays passable.
- **Distractors** (`kind:count`): `blue`, `green`, `yellow` (boxes of the victims' size,
  `cuadrado_<colour>_<k>`); and red things that aren't victims (`distractor_rojo_<kind>_<k>`):
  `cylinder` (0.24 m wide, 0.3 m tall), `big` (a 0.4 m box), `small` (a 0.12 m cube),
  `poster` (a red sheet on a wall, which the LiDAR can't tell from the wall).

No object in the start cell or next to it (it would be seen from the start), at most one
per cell. Writes <name>.world, <name>.pgm/.yaml (ground-truth walls, as the official maps:
5 cm, walls only), <name>.json (every object, windows, seed) and <name>.png (a preview).
"""
import argparse
import collections
import json
import math
import os
import random

import numpy as np

WALL_T, WALL_H = 0.02, 0.6
WIN_LOW, WIN_HIGH, WIN_W = 0.21, 0.45, 0.5
BOX = 0.25
COLOURS = {"red": (0.8, 0.05, 0.05), "blue": (0.05, 0.05, 0.8), "green": (0.05, 0.6, 0.05),
           "yellow": (0.8, 0.75, 0.05)}
SPANISH = {"red": "rojo", "blue": "azul", "green": "verde", "yellow": "amarillo"}
PLYWOOD = (0.72, 0.58, 0.40)


# --- the maze ---------------------------------------------------------------------------

def carve(rows, cols, loops, rng):
    """Walls as two boolean arrays: h[i, j] the wall at y = i under cell (i, j) (rows + 1 by
    cols), v[i, j] the wall at x = j left of cell (i, j) (rows by cols + 1)."""
    h = np.ones((rows + 1, cols), bool)
    v = np.ones((rows, cols + 1), bool)
    seen = np.zeros((rows, cols), bool)
    stack = [(0, 0)]
    seen[0, 0] = True
    while stack:
        i, j = stack[-1]
        nxt = [(i + di, j + dj) for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1))
               if 0 <= i + di < rows and 0 <= j + dj < cols and not seen[i + di, j + dj]]
        if not nxt:
            stack.pop()
            continue
        a, b = rng.choice(nxt)
        open_between(h, v, (i, j), (a, b))
        seen[a, b] = True
        stack.append((a, b))
    for i in range(1, rows):
        for j in range(cols):
            if h[i, j] and rng.random() < loops:
                h[i, j] = False
    for i in range(rows):
        for j in range(1, cols):
            if v[i, j] and rng.random() < loops:
                v[i, j] = False
    return h, v


def open_between(h, v, c1, c2):
    (i, j), (a, b) = c1, c2
    if a != i:
        h[max(i, a), j] = False
    else:
        v[i, max(j, b)] = False


def neighbours(h, v, i, j):
    rows, cols = v.shape[0], h.shape[1]
    if i > 0 and not h[i, j]:
        yield i - 1, j
    if i < rows - 1 and not h[i + 1, j]:
        yield i + 1, j
    if j > 0 and not v[i, j]:
        yield i, j - 1
    if j < cols - 1 and not v[i, j + 1]:
        yield i, j + 1


def steps_from_start(h, v):
    rows, cols = v.shape[0], h.shape[1]
    d = np.full((rows, cols), -1)
    d[0, 0] = 0
    q = collections.deque([(0, 0)])
    while q:
        c = q.popleft()
        for n in neighbours(h, v, *c):
            if d[n] < 0:
                d[n] = d[c] + 1
                q.append(n)
    return d


def wall_list(h, v):
    """[(kind, i, j, x0, y0, x1, y1, interior)] in maze coordinates (cell (0, 0) at
    [0, 1] x [0, 1])."""
    out = []
    rows, cols = v.shape[0], h.shape[1]
    for i in range(rows + 1):
        for j in range(cols):
            if h[i, j]:
                out.append(("h", i, j, j, i, j + 1, i, 0 < i < rows))
    for i in range(rows):
        for j in range(cols + 1):
            if v[i, j]:
                out.append(("v", i, j, j, i, j, i + 1, 0 < j < cols))
    return out


# --- objects ----------------------------------------------------------------------------

def cell_walls(h, v, i, j):
    """Walls round cell (i, j): (outward normal (nx, ny), wall key)."""
    out = []
    if h[i, j]:
        out.append(((0, -1), ("h", i, j)))
    if h[i + 1, j]:
        out.append(((0, 1), ("h", i + 1, j)))
    if v[i, j]:
        out.append(((-1, 0), ("v", i, j)))
    if v[i, j + 1]:
        out.append(((1, 0), ("v", i, j + 1)))
    return out


def place(kind, size, cell, h, v, rng, windows):
    """(x, y, yaw) of an object in maze coordinates, next to a wall of its cell."""
    i, j = cell
    cx, cy = j + 0.5, i + 0.5
    walls = [w for w in cell_walls(h, v, i, j) if w[1] not in windows]
    if kind == "poster":
        (nx, ny), _ = rng.choice(walls)
        along = rng.uniform(-0.25, 0.25)
        d = 0.5 - WALL_T / 2 - 0.003
        return cx + nx * d - ny * along, cy + ny * d + nx * along, math.atan2(ny, nx)
    if not walls:
        return cx + rng.uniform(-0.1, 0.1), cy + rng.uniform(-0.1, 0.1), rng.uniform(0, math.pi)
    (nx, ny), _ = rng.choice(walls)
    gap = rng.uniform(0.04, 0.10)
    d = 0.5 - WALL_T / 2 - size / 2 - gap
    along = rng.uniform(-0.2, 0.2)
    return cx + nx * d - ny * along, cy + ny * d + nx * along, rng.uniform(-0.3, 0.3)


def objects(h, v, n_victims, distractors, rng, windows):
    d = steps_from_start(h, v)
    cells = [tuple(c) for c in np.argwhere(d >= 2)]
    rng.shuffle(cells)
    wanted = [("victim", 1)] * n_victims
    for kind, n in distractors:
        wanted += [(kind, 1)] * n
    if len(wanted) > len(cells):
        raise SystemExit(f"{len(wanted)} objects but only {len(cells)} cells to put them in")
    out, counts = [], collections.Counter()
    for (kind, _), cell in zip(wanted, cells):
        if kind == "poster" and not [w for w in cell_walls(h, v, *cell) if w[1] not in windows]:
            kind = "cylinder"                       # no plain wall in this cell
        counts[kind] += 1
        k = counts[kind]
        if kind == "victim":
            o = dict(name=f"cuadrado_rojo_{k}", kind="box", colour="red", size=[BOX, BOX, 0.3])
        elif kind in ("blue", "green", "yellow"):
            o = dict(name=f"cuadrado_{SPANISH[kind]}_{k}", kind="box", colour=kind,
                     size=[BOX, BOX, 0.3])
        elif kind == "cylinder":
            o = dict(name=f"distractor_rojo_cilindro_{k}", kind="cylinder", colour="red",
                     size=[0.24, 0.24, 0.3])
        elif kind == "big":
            o = dict(name=f"distractor_rojo_grande_{k}", kind="box", colour="red",
                     size=[0.4, 0.4, 0.3])
        elif kind == "small":
            o = dict(name=f"distractor_rojo_chico_{k}", kind="box", colour="red",
                     size=[0.12, 0.12, 0.12])
        elif kind == "poster":
            o = dict(name=f"distractor_rojo_poster_{k}", kind="poster", colour="red",
                     size=[0.004, 0.3, 0.25])
        else:
            raise SystemExit(f"unknown distractor kind {kind!r}")
        x, y, yaw = place(o["kind"], o["size"][0], cell, h, v, rng, windows)
        o.update(cell=[int(cell[0]), int(cell[1])], x=x, y=y, yaw=yaw,
                 victim=o["name"].startswith("cuadrado_rojo"))
        out.append(o)
    return out


# --- SDF --------------------------------------------------------------------------------

def material(rgb):
    r, g, b = rgb
    return (f"<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse>"
            "<specular>0.1 0.1 0.1 1</specular></material>")


def box_link(name, x, y, z, yaw, size, rgb):
    s = " ".join(f"{a:.4f}" for a in size)
    geo = f"<geometry><box><size>{s}</size></box></geometry>"
    return (f"      <link name='{name}'>\n        <pose>{x:.4f} {y:.4f} {z:.4f} 0 0 {yaw:.4f}</pose>\n"
            f"        <collision name='collision'>{geo}</collision>\n"
            f"        <visual name='visual'>{geo}{material(rgb)}</visual>\n      </link>\n")


def wall_links(w, off, window):
    kind, i, j, x0, y0, x1, y1, _ = w
    cx, cy = (x0 + x1) / 2 + off[0], (y0 + y1) / 2 + off[1]
    yaw = 0.0 if kind == "h" else math.pi / 2
    name = f"wall_{kind}_{i}_{j}"
    if not window:
        return box_link(name, cx, cy, WALL_H / 2, yaw, (1.0 + WALL_T, WALL_T, WALL_H), PLYWOOD)
    side = (1.0 + WALL_T - WIN_W) / 2
    ux, uy = math.cos(yaw), math.sin(yaw)
    s = (1.0 + WALL_T) / 2 - side / 2
    mid = (WIN_LOW + WIN_HIGH) / 2
    return (box_link(name + "_low", cx, cy, WIN_LOW / 2, yaw, (1.0 + WALL_T, WALL_T, WIN_LOW), PLYWOOD)
            + box_link(name + "_high", cx, cy, (WIN_HIGH + WALL_H) / 2, yaw,
                       (1.0 + WALL_T, WALL_T, WALL_H - WIN_HIGH), PLYWOOD)
            + box_link(name + "_left", cx - ux * s, cy - uy * s, mid, yaw,
                       (side, WALL_T, WIN_HIGH - WIN_LOW), PLYWOOD)
            + box_link(name + "_right", cx + ux * s, cy + uy * s, mid, yaw,
                       (side, WALL_T, WIN_HIGH - WIN_LOW), PLYWOOD))


def object_link(o, off):
    x, y = o["x"] + off[0], o["y"] + off[1]
    rgb = COLOURS[o["colour"]]
    sx, sy, sz = o["size"]
    if o["kind"] == "cylinder":
        geo = f"<geometry><cylinder><radius>{sx / 2:.3f}</radius><length>{sz:.3f}</length></cylinder></geometry>"
        return (f"      <link name='{o['name']}'>\n        <pose>{x:.4f} {y:.4f} {sz / 2:.3f} 0 0 0</pose>\n"
                f"        <collision name='collision'>{geo}</collision>\n"
                f"        <visual name='visual'>{geo}{material(rgb)}</visual>\n      </link>\n")
    z = 0.2 if o["kind"] == "poster" else sz / 2
    return box_link(o["name"], x, y, z, o["yaw"], o["size"], rgb)


def world_sdf(name, walls, windows, objs, off, rows, cols):
    centre = (cols / 2 + off[0], rows / 2 + off[1])
    body = "".join(wall_links(w, off, (w[0], w[1], w[2]) in windows) for w in walls)
    things = "".join(object_link(o, off) for o in objs)
    lights = "".join(f"""
    <light name="spot_{k}" type="spot">
      <pose>{x:.2f} {y:.2f} 4 0 {p} {yw}</pose>
      <diffuse>0.5 0.5 0.5 1</diffuse><specular>0.1 0.1 0.1 1</specular>
      <direction>0 0 -1</direction>
      <attenuation><range>20</range><constant>0.25</constant><linear>0.01</linear><quadratic>0.001</quadratic></attenuation>
      <cast_shadows>0</cast_shadows>
      <spot><inner_angle>0.6</inner_angle><outer_angle>1</outer_angle><falloff>1</falloff></spot>
    </light>""" for k, (x, y, p, yw) in enumerate((
        (centre[0] - 5, centre[1] + 4, -1, -0.8), (centre[0] + 5, centre[1] - 4, 0.8, -0.6))))
    return f"""<?xml version="1.0" ?>
<!-- Generated by tools/worlds/make_maze.py (Stage 8): see {name}.json for the seed. -->
<sdf version="1.6">
  <world name="{name}">
    <physics type="ode">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1</real_time_factor>
      <real_time_update_rate>1000</real_time_update_rate>
      <gravity>0 0 -9.8</gravity>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <scene>
      <shadows>false</shadows>
      <ambient>0.2 0.2 0.2 1</ambient>
      <background>1 1 1 1</background>
      <grid>false</grid>
      <origin_visual>false</origin_visual>
    </scene>
    <include><uri>model://sun</uri></include>{lights}
    <include>
      <uri>model://floor_parquet2</uri>
      <pose>{centre[0]:.2f} {centre[1]:.2f} 0 0 0 0</pose>
    </include>
    <model name="maze">
      <static>1</static>
{body}    </model>
    <model name="marcas_color">
      <static>1</static>
{things}    </model>
  </world>
</sdf>
"""


# --- ground-truth map and preview -----------------------------------------------------

def wall_map(walls, off, rows, cols, res=0.05, margin=0.1):
    """Trinary map as the official ones: 0 wall, 254 free, from the walls' footprints."""
    x0, y0 = off[0] - margin, off[1] - margin
    w = int(round((cols + 2 * margin) / res))
    hgt = int(round((rows + 2 * margin) / res))
    occ = np.zeros((hgt, w), bool)
    xs = x0 + (np.arange(w) + 0.5) * res
    ys = y0 + (np.arange(hgt) + 0.5) * res
    X, Y = np.meshgrid(xs, ys)
    half = WALL_T / 2 + res / 2                    # a cell the wall touches is occupied
    for _, _, _, ax, ay, bx, by, _ in walls:
        ax, ay, bx, by = ax + off[0], ay + off[1], bx + off[0], by + off[1]
        lo_x, hi_x = min(ax, bx) - half, max(ax, bx) + half
        lo_y, hi_y = min(ay, by) - half, max(ay, by) + half
        occ |= (X >= lo_x) & (X <= hi_x) & (Y >= lo_y) & (Y <= hi_y)
    img = np.where(occ, 0, 254).astype(np.uint8)
    return img[::-1], (x0, y0), res               # pgm rows run top to bottom


def write_pgm(path, img):
    with open(path, "wb") as f:
        f.write(f"P5\n{img.shape[1]} {img.shape[0]}\n255\n".encode())
        f.write(img.tobytes())


def preview(path, walls, windows, objs, off, title):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(6.5, 6.5))
    for kind, i, j, ax_, ay, bx, by, _ in walls:
        win = (kind, i, j) in windows
        ax.plot([ax_ + off[0], bx + off[0]], [ay + off[1], by + off[1]],
                color="tab:cyan" if win else "saddlebrown", lw=5 if win else 3,
                solid_capstyle="butt")
    for o in objs:
        rgb = COLOURS[o["colour"]]
        x, y = o["x"] + off[0], o["y"] + off[1]
        if o["kind"] == "cylinder":
            ax.add_patch(plt.Circle((x, y), o["size"][0] / 2, color=rgb))
        else:
            sx, sy = o["size"][:2]
            c, s = math.cos(o["yaw"]), math.sin(o["yaw"])
            corners = [(x + c * a - s * b, y + s * a + c * b)
                       for a, b in ((-sx / 2, -sy / 2), (sx / 2, -sy / 2), (sx / 2, sy / 2),
                                    (-sx / 2, sy / 2))]
            ax.add_patch(plt.Polygon(corners, color=rgb))
        label = "VICTIM" if o["victim"] else o["name"].split("_")[-2]
        ax.annotate(label, (x, y), xytext=(0, 9), textcoords="offset points", ha="center",
                    fontsize=7, fontweight="bold" if o["victim"] else "normal")
    ax.plot(0, 0, marker=">", color="black", ms=10)
    ax.set_aspect("equal")
    ax.set_title(title + "\nbrown walls, cyan windows (0.21-0.45 m), arrow = start", fontsize=9)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def parse_distractors(text):
    out = []
    for part in filter(None, text.split(",")):
        kind, _, n = part.partition(":")
        out.append((kind.strip(), int(n or 1)))
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seed", type=int, required=True)
    ap.add_argument("--rows", type=int, default=7)
    ap.add_argument("--cols", type=int, default=7)
    ap.add_argument("--loops", type=float, default=0.15)
    ap.add_argument("--windows", type=int, default=4)
    ap.add_argument("--victims", type=int, default=3)
    ap.add_argument("--distractors", default="blue:2,cylinder:1,big:1,small:1,poster:2")
    ap.add_argument("--out-dir", default="worlds/generated")
    ap.add_argument("--name")
    args = ap.parse_args(argv)
    name = args.name or f"maze_gen_{args.seed}"
    rng = random.Random(args.seed)
    h, v = carve(args.rows, args.cols, args.loops, rng)
    walls = wall_list(h, v)
    interior = [w for w in walls if w[7]]
    windows = {(w[0], w[1], w[2]) for w in rng.sample(interior, min(args.windows, len(interior)))}
    objs = objects(h, v, args.victims, parse_distractors(args.distractors), rng, windows)
    off = (-0.5, -0.5)                             # cell (0, 0)'s centre at the origin
    os.makedirs(args.out_dir, exist_ok=True)
    base = os.path.join(args.out_dir, name)
    with open(base + ".world", "w") as f:
        f.write(world_sdf(name, walls, windows, objs, off, args.rows, args.cols))
    img, origin, res = wall_map(walls, off, args.rows, args.cols)
    write_pgm(base + ".pgm", img)
    with open(base + ".yaml", "w") as f:
        f.write(f"image: {name}.pgm\nmode: trinary\nresolution: {res}\n"
                f"origin: [{origin[0]:.3f}, {origin[1]:.3f}, 0]\nnegate: 0\n"
                "occupied_thresh: 0.65\nfree_thresh: 0.25\n")
    world_objs = [dict(o, x=round(o["x"] + off[0], 4), y=round(o["y"] + off[1], 4)) for o in objs]
    with open(base + ".json", "w") as f:
        json.dump(dict(name=name, seed=args.seed, rows=args.rows, cols=args.cols,
                       loops=args.loops, start=[0.0, 0.0],
                       windows=[list(w) for w in sorted(windows)], objects=world_objs),
                  f, indent=1)
    title = (f"{name}: {args.rows}x{args.cols}, seed {args.seed}, {args.victims} victims, "
             f"{len(objs) - args.victims} distractors, {len(windows)} windows")
    preview(base + ".png", walls, windows, objs, off, title)
    print(f"{base}.world (+ .pgm/.yaml, .json, .png): {title}")


if __name__ == "__main__":
    main()
