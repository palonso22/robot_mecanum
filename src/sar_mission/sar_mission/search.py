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


@dataclass
class SearchPose:
    x: float
    y: float
    yaw: float
    gain: float                       # m2 of unseen floor expected
    drive: float                      # m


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
