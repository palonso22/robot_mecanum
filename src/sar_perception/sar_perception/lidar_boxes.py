"""Box-shaped objects in a LiDAR scan (Stage 6c, camera + LiDAR fusion). No ROS.

The boxes (victims and false victims alike) are 0.25 x 0.25 m and stand free in the maze's
passages. In a 2D scan one shows up as a short run of points, a straight face or an L round a
corner, standing in front of whatever is behind it. `find_boxes()`:

1. **clusters** the scan in angle order: a new cluster starts wherever two consecutive valid
   points are farther apart than `jump` (or than `jump_ratio` x the range, at long range,
   where points spread out) or a ray has no return;
2. keeps **box-shaped** clusters: at least `min_points`; a straight face (one side) or an L
   (two sides meeting at a corner), each side at most `max_side`, the whole cluster at least
   `min_extent` across (a 2 cm wall tip seen end-on is smaller); and **not round** (Stage
   8): a cluster that fits a circle of radius `round_min_radius`-`round_max_radius` within
   `round_max_rms` is a cylinder, whose arc otherwise passes as an L within
   `line_tolerance` (generated mazes: a red cylinder was confirmed as a victim in 4 of 6
   runs). Measured on those runs: 88 % of the cylinder's clusters are round by this test,
   1.1 % of the victim boxes' (a box corner fits a circle to ~17 mm); at 6 mm, 84 % and
   0.5 %, but the clusters left (6-7 mm) still confirmed it once;
3. keeps **foreground** ones: past at least one end the scan is *farther* by `foreground`
   (or empty): the object stands out in front of what is behind it. Past the other end it
   may be about as far (a box beside a wall) or *nearer*: a box **partly hidden** behind a
   wall edge, as the camera often sees them in the narrow passages (detector.py's hidden-box
   rule). Both ends hidden, or neither free: rejected (a stretch of far wall seen between
   nearer things);
4. estimates the **centre**: an L's corner point moved half a box along both sides; a
   straight face's midpoint pushed half a box away from the sensor or, when one end is
   hidden, half a box in from the free end (the box's real edge), kind "partial".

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
    round_min_radius: float = 0.05   # m; a cluster fitting a circle this size...
    round_max_radius: float = 0.20
    round_max_rms: float = 0.008     # m ... this well is round: not a box


@dataclass
class LidarBox:
    center: tuple                    # (x, y) estimated box centre
    points: np.ndarray               # (N, 2) the cluster
    kind: str                        # "face", "corner" or "partial" (face, one end hidden)
    sides: tuple                     # side lengths (m)
    bearing: tuple                   # (first, last) ray angle of the cluster (rad)
    range: float                     # m, nearest point
    hidden: bool = False             # one end hidden by something nearer: only part seen.
                                     # Fine to pair with a coloured blob; alone, too much like
                                     # a stretch of wall seen past a nearer edge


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


def circle_fit(p):
    """(radius, RMS distance of the points to the circle) of the least-squares circle."""
    x, y = p[:, 0], p[:, 1]
    sol, *_ = np.linalg.lstsq(np.column_stack([x, y, np.ones(len(x))]), x ** 2 + y ** 2,
                              rcond=None)
    cx, cy = sol[0] / 2, sol[1] / 2
    r = math.sqrt(max(sol[2] + cx ** 2 + cy ** 2, 0.0))
    return r, float(np.sqrt(np.mean((np.hypot(x - cx, y - cy) - r) ** 2)))


def is_round(p, cfg):
    if len(p) < 5:
        return False
    r, rms = circle_fit(p)
    return cfg.round_min_radius <= r <= cfg.round_max_radius and rms <= cfg.round_max_rms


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


def centre(p, kind, k, cfg, free_end=None):
    """free_end: for a "partial" face, 0 or -1, the index of the end that is not hidden."""
    half = cfg.box_size / 2
    if kind in ("face", "partial"):
        d = p[-1] - p[0]
        along = d / max(math.hypot(*d), 1e-9)
        nrm = np.array([along[1], -along[0]])
        mid = (p[0] + p[-1]) / 2
        if nrm @ mid < 0:                                    # away from the sensor
            nrm = -nrm
        if kind == "partial":
            mid = p[free_end] + half * (along if free_end == 0 else -along)
        return mid + half * nrm
    c = p[k]
    u1 = (p[0] - c) / max(math.hypot(*(p[0] - c)), 1e-9)
    u2 = (p[-1] - c) / max(math.hypot(*(p[-1] - c)), 1e-9)
    return c + half * (u1 + u2)


def _beyond(ranges, ok, i, step, r_end, cfg):
    """What the scan is just past index i (in direction step): "free" (farther than r_end by
    `foreground`, or empty), "hidden" (nearer: something in front of the end), or "beside"
    (about as far: another object next to it)."""
    j = i + step
    if j < 0 or j >= len(ranges) or not ok[j] or ranges[j] > r_end + cfg.foreground:
        return "free"
    return "hidden" if ranges[j] < r_end else "beside"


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
        if kind is None or max(sides) > cfg.max_side or is_round(p, cfg):
            continue
        ends = (_beyond(r, ok, i0, -1, r[i0], cfg), _beyond(r, ok, i1, +1, r[i1], cfg))
        if "free" not in ends or ends == ("hidden", "hidden"):
            continue
        free_end = None
        if "hidden" in ends and kind == "face":
            kind, free_end = "partial", 0 if ends[0] == "free" else -1
        c = centre(p, kind, k, cfg, free_end)
        out.append(LidarBox(center=(float(c[0]), float(c[1])), points=p, kind=kind,
                            sides=sides, bearing=(float(angles[i0]), float(angles[i1])),
                            range=float(r[i0:i1 + 1].min()), hidden="hidden" in ends))
    return out
