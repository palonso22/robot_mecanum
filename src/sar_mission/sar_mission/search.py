"""Where to look for floor the camera hasn't seen (Stage 7b). No ROS.

The LiDAR maps the whole maze before the camera has looked at all of it (offline, the 7a runs
ended mapping with 84-89 % of the floor seen). `search_pose()` picks the pose from which the
camera would see the most unseen floor per metre of driving:

- candidates: passable cells reachable from the robot with room to turn in place (it faces
  the chosen heading on arrival), every `spacing` m, each with `headings` headings;
- what the camera would see from each: a fan of `rays` rays across `half_fov` (the camera's
  field of view less the border the detector can't use), each `max_range` long, stopped by
  walls and by unknown cells;
- gain: the area of unseen target floor those rays cross (each sample stands for the patch
  of the fan around it, so near and far count by area, not by samples);
- score: gain / (metres of driving + `drive_offset`), among the poses that see at least
  `min_gain` m2 (none: None).

Only floor where a box could still hide counts (`box_could_hide`, 7c): the LiDAR has mapped
every box that stands in its view (perception proposes and inspects them), so in a mapped,
empty room there is nothing left for the camera to find. What the LiDAR can't rule out is
next to its blind spots: unknown patches touching free floor (behind obstacles, frontiers it
gave up on).

Poses within `revisit` of earlier search poses are skipped (if looking from one didn't mark
the floor, going back won't either). Grid as /map ((H, W) int, -1 unknown, 0-100).
"""
from dataclasses import dataclass
import math

import numpy as np
from scipy import ndimage

from sar_exploration.frontiers import cell_center


@dataclass
class SearchConfig:
    spacing: float = 0.20             # m between candidate positions
    headings: int = 12                # every 30 deg
    rays: int = 9
    chunk: int = 200                  # candidates evaluated at a time (memory)
    half_fov: float = 0.49            # rad (28 deg): 60 deg less the unusable border
    max_range: float = 2.0            # m, as coverage.py
    camera_forward: float = 0.055     # m
    turn_clearance: float = 0.23      # m from walls (as inspection.py)
    min_gain: float = 0.25            # m2
    drive_offset: float = 0.5         # m added to the drive (a pose next to the robot isn't free)
    revisit: float = 0.3              # m
    free_threshold: int = 50
    occupied_threshold: int = 65
    blind_width: float = 0.15         # m; narrower unknown strips are map noise
    max_hole: float = 0.10            # m2; holes in occupied cells up to this are inside a box
    hide_radius: float = 0.35         # m of floor around a blind spot that counts


@dataclass
class SearchPose:
    x: float
    y: float
    yaw: float
    gain: float                       # m2 of unseen floor expected
    drive: float                      # m


def box_could_hide(grid, resolution, cfg=None):
    """(H, W) bool: cells within `hide_radius` of a LiDAR blind spot: an unknown patch that
    touches free floor, is wide enough for part of a box (`blind_width`), isn't a small hole
    in occupied cells (the inside of a mapped box or wall is unknown too, but nothing hides
    there) and doesn't reach the grid's edge (the outside of the maze)."""
    cfg = cfg or SearchConfig()
    grid = np.asarray(grid)
    free = (grid >= 0) & (grid < cfg.free_threshold)
    occupied = grid >= cfg.occupied_threshold
    # Small holes in the occupied cells (closed over gaps up to a box side, for a box seen
    # from two sides only) are inside a box or a wall. The maze inside its outer wall is a
    # hole too, but a big one.
    closed = ndimage.binary_closing(occupied, iterations=3)
    holes, nh = ndimage.label(ndimage.binary_fill_holes(closed) & ~closed)
    small = np.zeros(nh + 1, dtype=bool)
    small[1:] = (ndimage.sum(np.ones(grid.shape), holes, index=np.arange(1, nh + 1))
                 * resolution ** 2 <= cfg.max_hole)
    small[0] = False
    unknown = (grid < 0) & ~small[holes] & ~closed
    labels, n = ndimage.label(unknown)
    if n == 0:
        return np.zeros(grid.shape, dtype=bool)
    # Unknown reaching the grid's edge is the outside of the maze.
    edge = np.unique(np.concatenate((labels[0], labels[-1], labels[:, 0], labels[:, -1])))
    w = max(int(round(cfg.blind_width / resolution)), 1)
    core = ndimage.binary_erosion(unknown, structure=np.ones((w, w), bool))
    keep = np.zeros(n + 1, dtype=bool)
    keep[np.unique(labels[core])] = True
    touch = np.zeros(n + 1, dtype=bool)
    touch[np.unique(labels[ndimage.binary_dilation(free) & unknown])] = True
    keep &= touch
    keep[edge] = False
    keep[0] = False
    spots = keep[labels]
    if not spots.any():
        return spots
    return ndimage.distance_transform_edt(~spots) * resolution <= cfg.hide_radius


def search_pose(grid, resolution, origin, unseen, passable, distance, visited=(), cfg=None):
    """Best SearchPose, or None. unseen: (H, W) bool on the map's grid, floor that matters
    the camera hasn't seen. passable, distance: frontiers.find_frontiers() masks."""
    cfg = cfg or SearchConfig()
    grid = np.asarray(grid)
    h, w = grid.shape
    if not unseen.any():
        return None
    walls = grid >= cfg.occupied_threshold
    clearance = ((ndimage.distance_transform_edt(~walls) - 0.5) * resolution if walls.any()
                 else np.full(grid.shape, np.inf))
    ok = passable & np.isfinite(distance) & (clearance >= cfg.turn_clearance)
    step = max(int(round(cfg.spacing / resolution)), 1)
    sub = np.zeros_like(ok)
    sub[::step, ::step] = True
    ii, jj = np.nonzero(ok & sub)
    if len(ii) == 0:
        return None
    x, y = cell_center(ii, jj, resolution, origin)
    keep = np.ones(len(x), dtype=bool)
    for vx, vy in visited:
        keep &= np.hypot(x - vx, y - vy) >= cfg.revisit
    ii, jj, x, y = ii[keep], jj[keep], x[keep], y[keep]
    if len(x) == 0:
        return None
    blocked = (grid < 0) | (grid >= cfg.occupied_threshold)

    yaws = np.arange(cfg.headings) * 2 * math.pi / cfg.headings
    offs = np.linspace(-cfg.half_fov, cfg.half_fov, cfg.rays)
    ds = np.arange(resolution, cfg.max_range + 1e-9, resolution)
    d_theta = 2 * cfg.half_fov / max(cfg.rays - 1, 1)
    area = ds * d_theta * resolution                           # patch per sample (m2)
    ang = yaws[:, None] + offs[None, :]                        # headings x rays
    gain = np.empty((len(x), cfg.headings))
    for a in range(0, len(x), cfg.chunk):
        sl = slice(a, a + cfg.chunk)
        # Camera positions per candidate and heading, then every sample of every ray.
        cx = x[sl, None] + cfg.camera_forward * np.cos(yaws)[None, :]
        cy = y[sl, None] + cfg.camera_forward * np.sin(yaws)[None, :]
        px = cx[:, :, None, None] + np.cos(ang)[None, :, :, None] * ds[None, None, None, :]
        py = cy[:, :, None, None] + np.sin(ang)[None, :, :, None] * ds[None, None, None, :]
        pj = np.floor((px - origin[0]) / resolution).astype(np.int32)
        pi = np.floor((py - origin[1]) / resolution).astype(np.int32)
        inside = (pi >= 0) & (pi < h) & (pj >= 0) & (pj < w)
        pi_c, pj_c = np.clip(pi, 0, h - 1), np.clip(pj, 0, w - 1)
        stop = ~inside | blocked[pi_c, pj_c]
        visible = np.cumsum(stop, axis=-1) == 0                # before the first wall/unknown
        hits = visible & unseen[pi_c, pj_c]
        gain[sl] = (hits * area).sum(axis=(-1, -2))            # candidates x headings
    drive = distance[ii, jj]
    # Only poses worth a trip compete: a pose next to the robot seeing a sliver would win on
    # score and then be rejected, hiding a far one that sees a whole corridor (maze_4: 0.20
    # m2 for 0.3 m won over ~1 m2 for 6 m, and the search stopped with 11 % unseen).
    score = np.where(gain >= cfg.min_gain, gain / (drive[:, None] + cfg.drive_offset), -1.0)
    k, hd = np.unravel_index(int(np.argmax(score)), score.shape)
    if score[k, hd] < 0:
        return None
    return SearchPose(x=float(x[k]), y=float(y[k]), yaw=float(yaws[hd]),
                      gain=float(gain[k, hd]), drive=float(drive[k]))
