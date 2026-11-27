"""Occupancy grid mapping with known poses (log-odds). No ROS.

The map is a grid of square cells. Each cell holds the log-odds of being occupied,
L = log(p / (1 - p)): 0 means "no idea" (p = 0.5), positive means wall, negative means free.
Log-odds make the Bayes update of a cell a simple sum, so evidence from many scans adds up:

- every cell a ray **passes through** gets `l_free` (< 0): the ray went through, so it is
  probably empty;
- the cell where a ray **ends** gets `l_occ` (> 0): something reflected the beam there.

Values are clamped to [l_min, l_max] so the map can still change its mind (a box that is
moved, a wrong pose) instead of becoming infinitely certain.

Ray casting is vectorised: points are sampled every half cell along all rays at once, and
each touched cell is updated **once per scan** (so a cell crossed by many nearby rays near
the sensor isn't over-counted). Sampling can skip the very corner of a cell that a long
diagonal ray only grazes; with half-cell steps that is rare and harmless for mapping.

Indexing: cell (i, j) is row i (y) and column j (x), counted from `origin`, the world
coordinates of the lower-left corner of cell (0, 0), as in nav_msgs/OccupancyGrid. The grid
grows automatically when the robot or its rays leave it.
"""
import math

import numpy as np


def prob_to_logodds(p):
    return math.log(p / (1.0 - p))


class OccupancyGrid:
    def __init__(self, resolution=0.05, l_occ=0.85, l_free=-0.4, l_min=-4.0, l_max=4.0,
                 occupied_p=0.65, free_p=0.25, grow_margin_m=2.0):
        self.res = float(resolution)
        self.l_occ, self.l_free = float(l_occ), float(l_free)
        self.l_min, self.l_max = float(l_min), float(l_max)
        # Same thresholds as Nav2 map files (occupied_thresh / free_thresh).
        self.occ_threshold = prob_to_logodds(occupied_p)
        self.free_threshold = prob_to_logodds(free_p)
        self.margin = int(math.ceil(grow_margin_m / self.res))
        self.L = np.zeros((0, 0), dtype=np.float32)
        self.origin = None                    # (x, y) of the lower-left corner of cell (0, 0)

    # Geometry ---------------------------------------------------------------------------
    @property
    def shape(self):
        return self.L.shape

    def cell_of(self, x, y):
        """(row, col) index arrays of the cells containing world points (x, y)."""
        j = np.floor((np.asarray(x) - self.origin[0]) / self.res).astype(np.int64)
        i = np.floor((np.asarray(y) - self.origin[1]) / self.res).astype(np.int64)
        return i, j

    def extent(self):
        """(x_min, x_max, y_min, y_max) of the grid in world coordinates."""
        h, w = self.shape
        return (self.origin[0], self.origin[0] + w * self.res,
                self.origin[1], self.origin[1] + h * self.res)

    def _ensure(self, x_min, y_min, x_max, y_max):
        """Grow the grid (keeping its contents) so the box [x_min, x_max] × [y_min, y_max] fits."""
        if self.origin is None:
            self.origin = (math.floor(x_min / self.res) * self.res - self.margin * self.res,
                           math.floor(y_min / self.res) * self.res - self.margin * self.res)
            w = int(math.ceil((x_max - self.origin[0]) / self.res)) + self.margin
            h = int(math.ceil((y_max - self.origin[1]) / self.res)) + self.margin
            self.L = np.zeros((h, w), dtype=np.float32)
            return
        (i0, j0), (i1, j1) = (np.array(self.cell_of(x_min, y_min)),
                              np.array(self.cell_of(x_max, y_max)))
        h, w = self.shape
        pad_bottom = self.margin + max(0, -int(i0)) if i0 < 0 else 0
        pad_left = self.margin + max(0, -int(j0)) if j0 < 0 else 0
        pad_top = self.margin + int(i1) - h + 1 if i1 >= h else 0
        pad_right = self.margin + int(j1) - w + 1 if j1 >= w else 0
        if pad_bottom or pad_left or pad_top or pad_right:
            self.L = np.pad(self.L, ((pad_bottom, pad_top), (pad_left, pad_right)))
            self.origin = (self.origin[0] - pad_left * self.res,
                           self.origin[1] - pad_bottom * self.res)

    # Update -----------------------------------------------------------------------------
    def integrate(self, sensor_pose, ranges, angles, range_min, range_max):
        """Add one scan taken from `sensor_pose` = (x, y, yaw) of the LiDAR in the world.

        `ranges[k]` is the distance measured along `angles[k]` (radians, sensor frame).
        Rays shorter than `range_min` or not finite are ignored. A ray at or beyond
        `range_max` hit nothing: its cells are marked free up to `range_max`, no wall.
        """
        ranges = np.asarray(ranges, dtype=float)
        angles = np.asarray(angles, dtype=float)
        keep = np.isfinite(ranges) | np.isposinf(ranges)
        keep &= ~(ranges < range_min)
        ranges, angles = ranges[keep], angles[keep]
        if len(ranges) == 0:
            return
        hit = ranges < range_max
        length = np.minimum(ranges, range_max)
        sx, sy, syaw = sensor_pose
        dirx, diry = np.cos(syaw + angles), np.sin(syaw + angles)
        ex, ey = sx + length * dirx, sy + length * diry
        self._ensure(min(sx, ex.min()), min(sy, ey.min()), max(sx, ex.max()), max(sy, ey.max()))

        # Free cells: samples every half cell, from the sensor up to half a cell before the
        # end of the ray (so the cell that reflected the beam is not also marked free).
        step = self.res / 2.0
        n = int(math.ceil(length.max() / step))
        d = step * np.arange(n)[None, :]                          # 1 × n
        inside = d < (length[:, None] - step)                     # rays × n
        fx = (sx + d * dirx[:, None])[inside]
        fy = (sy + d * diry[:, None])[inside]
        h, w = self.shape
        fi, fj = self.cell_of(fx, fy)
        free = np.unique(fi * w + fj)
        hi, hj = self.cell_of(ex[hit], ey[hit])
        occupied = np.unique(hi * w + hj)
        free = np.setdiff1d(free, occupied, assume_unique=True)

        flat = self.L.reshape(-1)
        flat[free] += self.l_free
        flat[occupied] += self.l_occ
        np.clip(flat, self.l_min, self.l_max, out=flat)

    # Read-out ---------------------------------------------------------------------------
    def probability(self):
        """Occupancy probability of every cell (0.5 = unknown)."""
        return 1.0 - 1.0 / (1.0 + np.exp(self.L))

    def occupied(self):
        return self.L > self.occ_threshold

    def free(self):
        return self.L < self.free_threshold

    def observed(self):
        """Cells some ray reached (free or occupied evidence, even if not yet decisive)."""
        return self.L != 0
