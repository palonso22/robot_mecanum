"""Which floor the camera has seen (Stage 7b), from the depth image. No ROS.

Frontier exploration ends when the LiDAR (all round, 12 m) has seen everything; the camera
sees a 60 deg wedge, and the detector only finds boxes within ~2 m that are wholly in the
image. A box on floor the camera never looked at is never found. The **seen grid** records
the floor the camera has looked at:

- per frame, `view_rays()` turns the depth image into a fan of rays, one per sampled image
  column (`columns` across, leaving `border_px` at each side: a box there touches the image
  border and the detector rejects it). Along a column the depth pixels at box height
  (`min_height`-`box_height` above the floor) give the nearest thing that blocks the view
  that way; the ray ends there, or at `max_range`. Like a LiDAR scan made from the camera,
  so it knows exactly what the camera could see past;
- `SeenGrid.mark()` marks the cells along each ray as seen. The grid has a fixed origin and
  size (not the SLAM map's, which grows and moves), so "seen" survives map updates;
- `coverage()` compares it with the floor that matters: free cells of the SLAM map where a
  box's centre could stand (at least `wall_clearance` from walls).

Positions in the map frame; the floor is map z = 0.
"""
from dataclasses import dataclass
import math

import numpy as np
from scipy import ndimage


@dataclass
class CoverageConfig:
    resolution: float = 0.05          # m, seen grid cells
    origin: tuple = (-10.0, -10.0)    # m, the seen grid's fixed corner
    size: float = 20.0                # m, its side
    columns: int = 40                 # image columns sampled per frame
    border_px: int = 12               # columns left out at each side (~half a box at 2 m)
    row_step: int = 4                 # every n-th row read along a column
    max_range: float = 2.0            # m; the detector's useful range
    min_height: float = 0.03          # m above the floor: lower is floor, it doesn't block
    box_height: float = 0.30          # m: things up to this high block the view of a box
    wall_clearance: float = 0.13      # m; a box's centre is at least this far from walls
    free_threshold: int = 50          # % (as frontiers)
    occupied_threshold: int = 65


def view_rays(depth, intrinsics, map_from_optical, cfg=None):
    """(camera xy, ray ends (N, 2)) in the map: how far the camera sees in each sampled
    column. Columns without any usable depth reading are left out."""
    cfg = cfg or CoverageConfig()
    k = intrinsics
    h, w = depth.shape
    m = np.asarray(map_from_optical, dtype=float)
    cam = m[:2, 3]
    us = np.linspace(cfg.border_px, w - 1 - cfg.border_px, cfg.columns).round().astype(int)
    vs = np.arange(0, h, cfg.row_step)
    z = depth[np.ix_(vs, us)].astype(float)                   # rows x columns
    ok = np.isfinite(z) & (z > 0)
    z = np.where(ok, z, 0.0)                                  # no reading: masked below
    uu, vv = np.meshgrid(us, vs)
    pts = np.stack([(uu - k.cx) / k.fx * z, (vv - k.cy) / k.fy * z, z], -1)
    world = pts @ m[:3, :3].T + m[:3, 3]                      # rows x columns x 3
    dist = np.hypot(world[..., 0] - cam[0], world[..., 1] - cam[1])
    height = world[..., 2]
    blocks = ok & (height >= cfg.min_height) & (height <= cfg.box_height)
    seen_any = ok.any(axis=0)
    reach = np.where(blocks, dist, np.inf).min(axis=0)
    reach = np.minimum(reach, cfg.max_range)
    # Horizontal direction of each column: its centre-row ray, in the map.
    d = np.stack([(us - k.cx) / k.fx, np.zeros(len(us)), np.ones(len(us))], 1) @ m[:3, :3].T
    dxy = d[:, :2] / np.maximum(np.hypot(d[:, 0], d[:, 1]), 1e-9)[:, None]
    ends = cam + dxy * reach[:, None]
    return cam, ends[seen_any]


class SeenGrid:
    def __init__(self, cfg=None):
        self.cfg = cfg or CoverageConfig()
        n = int(round(self.cfg.size / self.cfg.resolution))
        self.seen = np.zeros((n, n), dtype=bool)

    def cell(self, xy):
        c = self.cfg
        xy = np.asarray(xy, dtype=float)
        j = np.floor((xy[..., 0] - c.origin[0]) / c.resolution).astype(int)
        i = np.floor((xy[..., 1] - c.origin[1]) / c.resolution).astype(int)
        return i, j

    def mark(self, cam, ends):
        """Mark every cell along the rays from `cam` to each end."""
        if len(ends) == 0:
            return
        c = self.cfg
        cam = np.asarray(cam, dtype=float)
        ends = np.asarray(ends, dtype=float)
        length = np.hypot(*(ends - cam).T)
        n = max(int(math.ceil(length.max() / (c.resolution / 2))), 1)
        s = np.linspace(0.0, 1.0, n + 1)
        pts = cam + s[None, :, None] * (ends - cam)[:, None, :]
        i, j = self.cell(pts)
        h, w = self.seen.shape
        ok = (i >= 0) & (i < h) & (j >= 0) & (j < w)
        self.seen[i[ok], j[ok]] = True

    def lookup(self, xy):
        """Seen (bool array) at map points xy (..., 2); outside the grid: False."""
        i, j = self.cell(xy)
        h, w = self.seen.shape
        ok = (i >= 0) & (i < h) & (j >= 0) & (j < w)
        out = np.zeros(i.shape, dtype=bool)
        out[ok] = self.seen[i[ok], j[ok]]
        return out


def target_cells(grid, cfg=None):
    """Mask of map cells where a box's centre could stand: free, `wall_clearance` from
    walls. grid: (data H x W, resolution, (x, y) of cell (0, 0)'s corner), as /map."""
    cfg = cfg or CoverageConfig()
    data, res, _ = grid
    data = np.asarray(data)
    free = (data >= 0) & (data < cfg.free_threshold)
    walls = data >= cfg.occupied_threshold
    if not walls.any():
        return free
    clearance = (ndimage.distance_transform_edt(~walls) - 0.5) * res
    return free & (clearance >= cfg.wall_clearance)


def cell_centres(grid):
    data, res, origin = grid
    h, w = np.asarray(data).shape
    jj, ii = np.meshgrid(np.arange(w), np.arange(h))
    return np.stack([origin[0] + (jj + 0.5) * res, origin[1] + (ii + 0.5) * res], -1)


def coverage(seen, grid, cfg=None):
    """(fraction of the target cells seen, target mask, seen mask), both on the map's grid."""
    target = target_cells(grid, cfg)
    seen_on_map = seen.lookup(cell_centres(grid)) & target
    n = int(target.sum())
    return (float(seen_on_map.sum()) / n if n else 0.0), target, seen_on_map
