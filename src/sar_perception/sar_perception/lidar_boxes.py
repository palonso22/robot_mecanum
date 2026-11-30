"""Box-shaped objects in a LiDAR scan (Stage 6c, camera + LiDAR fusion). No ROS.

The boxes (victims and false victims alike) are 0.25 x 0.25 m and stand free in the maze's
passages. In a 2D scan one shows up as a short run of points, a straight face or an L round a
corner, standing in front of whatever is behind it. `find_boxes()`:

1. **clusters** the scan in angle order: a new cluster starts wherever two consecutive valid
   points are farther apart than `jump` (or than `jump_ratio` x the range, at long range,
   where points spread out) or a ray has no return;
2. keeps **box-shaped** clusters: at least `min_points`; a straight face (one side) or an L
   (two sides meeting at a corner), each side at most `max_side`, the whole cluster at least
   `min_extent` across (a 2 cm wall tip seen end-on is smaller);
3. keeps **foreground** ones: just past both ends the scan is *farther* (or empty), i.e. the
   object stands in front of what is behind it. A wall segment cut short by something nearer
   in front of it fails this on that end;
4. estimates the **centre**: a straight face's midpoint pushed half a box away from the
   sensor; an L's corner point moved half a box along both sides.

Points and results are in the scan's frame (x forward, y left).
"""
from dataclasses import dataclass
import math

import numpy as np


@dataclass
class BoxConfig:
    jump: float = 0.08               # m between consecutive points that splits a cluster
    jump_ratio: float = 0.04         # ... or this fraction of the range (long range)
    min_points: int = 3
    min_extent: float = 0.10         # m across the cluster (a wall tip end-on is ~0.02)
    max_side: float = 0.34           # m, one side of the box (0.25) plus margin
    line_tolerance: float = 0.02     # m, points this close to a line are on it
    foreground: float = 0.10         # m; the scan just past each end must be this much farther
    box_size: float = 0.25           # m
    max_range: float = 3.0           # m; farther clusters are too sparse to judge


@dataclass
class LidarBox:
    center: tuple                    # (x, y) estimated box centre
    points: np.ndarray               # (N, 2) the cluster
    kind: str                        # "face" or "corner"
    sides: tuple                     # side lengths (m)
    bearing: tuple                   # (first, last) ray angle of the cluster (rad)
    range: float                     # m, nearest point


def scan_points(ranges, angles, range_min, range_max):
    r = np.asarray(ranges, dtype=float)
    ok = np.isfinite(r) & (r >= range_min) & (r <= range_max)
    rr = np.where(ok, r, 0.0)                             # no return: a dummy point at 0
    return np.stack([rr * np.cos(angles), rr * np.sin(angles)], 1), ok


def clusters(ranges, angles, range_min, range_max, cfg):
    """Index runs (start, end inclusive) of consecutive valid rays forming one object."""
    pts, ok = scan_points(ranges, angles, range_min, range_max)
    r = np.asarray(ranges, dtype=float)
    out, start = [], None
    for i in range(len(r)):
        if not ok[i]:
            if start is not None:
                out.append((start, i - 1))
                start = None
            continue
        if start is None:
            start = i
            continue
        gap = math.hypot(*(pts[i] - pts[i - 1]))
        if gap > max(cfg.jump, cfg.jump_ratio * r[i]):
            out.append((start, i - 1))
            start = i
    if start is not None:
        out.append((start, len(r) - 1))
    return out


def _line_fit_error(p):
    """Max distance of points to the straight line through the first and last point."""
    a, b = p[0], p[-1]
    d = b - a
    n = math.hypot(*d)
    if n < 1e-9:
        return 0.0
    return float(np.abs((p[:, 0] - a[0]) * d[1] - (p[:, 1] - a[1]) * d[0]).max() / n)


def shape(p, cfg):
    """("face" | "corner" | None, sides, corner index)."""
    if _line_fit_error(p) <= cfg.line_tolerance:
        return "face", (float(math.hypot(*(p[-1] - p[0]))),), None
    # Corner: the point farthest from the chord splits the cluster into two straight sides.
    a, b = p[0], p[-1]
    d = b - a
    n = math.hypot(*d)
    dist = np.abs((p[:, 0] - a[0]) * d[1] - (p[:, 1] - a[1]) * d[0]) / max(n, 1e-9)
    k = int(np.argmax(dist))
    if k == 0 or k == len(p) - 1:
        return None, (), None
    s1, s2 = p[:k + 1], p[k:]
    if _line_fit_error(s1) > cfg.line_tolerance or _line_fit_error(s2) > cfg.line_tolerance:
        return None, (), None
    return "corner", (float(math.hypot(*(p[k] - p[0]))),
                      float(math.hypot(*(p[-1] - p[k])))), k


def centre(p, kind, k, cfg):
    half = cfg.box_size / 2
    if kind == "face":
        mid = (p[0] + p[-1]) / 2
        d = p[-1] - p[0]
        nrm = np.array([d[1], -d[0]]) / max(math.hypot(*d), 1e-9)
        if nrm @ mid < 0:                                    # away from the sensor
            nrm = -nrm
        return mid + half * nrm
    c = p[k]
    u1 = (p[0] - c) / max(math.hypot(*(p[0] - c)), 1e-9)
    u2 = (p[-1] - c) / max(math.hypot(*(p[-1] - c)), 1e-9)
    return c + half * (u1 + u2)


def _farther_beyond(ranges, ok, i, step, r_end, cfg):
    """Whether the scan just past index i (in direction step) is farther than r_end, or
    empty: the object at i stands in front."""
    j = i + step
    if j < 0 or j >= len(ranges):
        return True
    if not ok[j]:
        return True
    return ranges[j] > r_end + cfg.foreground


def find_boxes(ranges, angles, range_min, range_max, cfg=None):
    """Box-shaped foreground objects in one scan (LidarBox list, scan frame)."""
    cfg = cfg or BoxConfig()
    r = np.asarray(ranges, dtype=float)
    angles = np.asarray(angles, dtype=float)
    pts, ok = scan_points(r, angles, range_min, range_max)
    out = []
    for i0, i1 in clusters(r, angles, range_min, range_max, cfg):
        p = pts[i0:i1 + 1]
        if len(p) < cfg.min_points or r[i0:i1 + 1].min() > cfg.max_range:
            continue
        extent = float(np.hypot(*(p[:, None, :] - p[None, :, :]).reshape(-1, 2).T).max())
        if extent < cfg.min_extent:
            continue
        kind, sides, k = shape(p, cfg)
        if kind is None or max(sides) > cfg.max_side:
            continue
        if not (_farther_beyond(r, ok, i0, -1, r[i0], cfg)
                and _farther_beyond(r, ok, i1, +1, r[i1], cfg)):
            continue
        c = centre(p, kind, k, cfg)
        out.append(LidarBox(center=(float(c[0]), float(c[1])), points=p, kind=kind,
                            sides=sides, bearing=(float(angles[i0]), float(angles[i1])),
                            range=float(r[i0:i1 + 1].min())))
    return out
