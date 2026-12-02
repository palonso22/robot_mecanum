"""Where to look at a candidate from (Stage 7a). No ROS.

A candidate the tracker hasn't confirmed has too few detections or, usually, only one
viewpoint: the explorer drove past it once. To settle it the robot must see it again from a
**new** place. `inspection_pose()` picks that place on the SLAM map:

- a passable cell (frontiers.passable_cells: the robot fits) reachable from the robot,
  with room to **turn in place** there (the robot faces the candidate on arrival): at least
  `turn_clearance` from every wall cell (the footprint's corners sweep a 0.19 m circle);
- `min_range`-`max_range` from the candidate (the detector is best at ~1 m; nearer, the box
  overflows the image, farther it gets small);
- the camera there at least `new_view` from every viewpoint the candidate already has, so
  the tracker counts it as a second view (its viewpoint_spacing);
- a clear **line of sight**: the cells from the camera to the box's near face are known and
  free (a wall or unknown space in between: the camera wouldn't see it);
- facing the candidate.

Of those, the cheapest: metres driven plus `range_weight` x distance from `best_range`
plus `clearance_weight` x how much closer than `good_clearance` to a wall (room to spare
near wall corners).
Positions in the map frame (m); grid as /map ((H, W) int, -1 unknown, 0-100; row i = y).
"""
from dataclasses import dataclass
import math

import numpy as np

from scipy import ndimage

from sar_exploration.frontiers import cell_center


@dataclass
class InspectConfig:
    min_range: float = 0.8            # m from the camera to the candidate's centre
    max_range: float = 1.5
    best_range: float = 1.0
    range_weight: float = 2.0         # cost per m off best_range, vs per m driven
    # m from existing viewpoints: the tracker's viewpoint_spacing (0.30) plus the navigator's
    # goal_tolerance (0.15). Without the margin the robot could stop short and the view
    # wasn't new (maze_3, 7c: a real victim given up after two looks, both under 0.30 m).
    new_view: float = 0.45
    camera_forward: float = 0.055     # m, camera ahead of the robot's centre
    box_half: float = 0.20            # m; line of sight checked up to this short of the centre
    free_threshold: int = 50          # % below which a cell is free (as frontiers)
    occupied_threshold: int = 65      # % from which a cell is a wall (as frontiers)
    turn_clearance: float = 0.23      # m from walls: turning in place (0.19 m sweep + margin)
    good_clearance: float = 0.35      # m; closer than this costs `clearance_weight` per m
    clearance_weight: float = 4.0


@dataclass
class InspectionPose:
    x: float
    y: float
    yaw: float                        # facing the candidate
    range: float                      # m, camera to candidate
    drive: float                      # m of driving from the robot


def line_of_sight(grid, resolution, origin, starts, target, stop_short, free_threshold):
    """For each start (N, 2): are all cells from it to `stop_short` before `target` free?"""
    starts = np.asarray(starts, dtype=float)
    d = np.asarray(target, dtype=float) - starts
    length = np.hypot(d[:, 0], d[:, 1]) - stop_short
    n = max(int(math.ceil(max(length.max(), 0.0) / (resolution / 2))), 1)
    s = np.linspace(0.0, 1.0, n + 1)                                  # along each ray
    unit = d / np.maximum(np.hypot(d[:, 0], d[:, 1]), 1e-9)[:, None]
    pts = starts[:, None, :] + (s[None, :, None] * np.maximum(length, 0)[:, None, None]
                                * unit[:, None, :])
    j = np.floor((pts[..., 0] - origin[0]) / resolution).astype(int)
    i = np.floor((pts[..., 1] - origin[1]) / resolution).astype(int)
    h, w = grid.shape
    inside = (i >= 0) & (i < h) & (j >= 0) & (j < w)
    v = grid[np.clip(i, 0, h - 1), np.clip(j, 0, w - 1)]
    free = inside & (v >= 0) & (v < free_threshold)
    return free.all(axis=1)


def inspection_pose(grid, resolution, origin, target, viewpoints, passable, distance,
                    cfg=None):
    """Best InspectionPose to see `target` (x, y) from a new place, or None.

    viewpoints: camera positions (x, y) the candidate was already seen from. passable,
    distance: frontiers.find_frontiers()'s masks (cells the robot fits in; metres of driving
    from the robot, inf = unreachable).
    """
    cfg = cfg or InspectConfig()
    grid = np.asarray(grid)
    walls = grid >= cfg.occupied_threshold
    clearance = ((ndimage.distance_transform_edt(~walls) - 0.5) * resolution if walls.any()
                 else np.full(grid.shape, np.inf))
    ok = passable & np.isfinite(distance) & (clearance >= cfg.turn_clearance)
    ii, jj = np.nonzero(ok)
    if len(ii) == 0:
        return None
    x, y = cell_center(ii, jj, resolution, origin)
    dx, dy = target[0] - x, target[1] - y
    r_robot = np.hypot(dx, dy)
    ux, uy = dx / np.maximum(r_robot, 1e-9), dy / np.maximum(r_robot, 1e-9)
    cx, cy = x + cfg.camera_forward * ux, y + cfg.camera_forward * uy
    rng = r_robot - cfg.camera_forward
    keep = (rng >= cfg.min_range) & (rng <= cfg.max_range)
    for vx, vy in viewpoints:
        keep &= np.hypot(cx - vx, cy - vy) >= cfg.new_view
    if not keep.any():
        return None
    idx = np.nonzero(keep)[0]
    cam = np.column_stack([cx[idx], cy[idx]])
    seen = line_of_sight(grid, resolution, origin, cam, target, cfg.box_half,
                         cfg.free_threshold)
    idx = idx[seen]
    if len(idx) == 0:
        return None
    drive = distance[ii[idx], jj[idx]]
    tight = np.maximum(cfg.good_clearance - clearance[ii[idx], jj[idx]], 0.0)
    cost = (drive + cfg.range_weight * np.abs(rng[idx] - cfg.best_range)
            + cfg.clearance_weight * tight)
    k = idx[int(np.argmin(cost))]
    return InspectionPose(x=float(x[k]), y=float(y[k]),
                          yaw=float(math.atan2(dy[k], dx[k])), range=float(rng[k]),
                          drive=float(distance[ii[k], jj[k]]))
