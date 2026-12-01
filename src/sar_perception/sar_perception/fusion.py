"""Camera + LiDAR fusion for victim detection (Stage 6c). No ROS.

The camera knows the colour, the LiDAR knows where solid things are. detector.py finds
box-sized coloured blobs (gates 1-4); lidar_boxes.py finds box-shaped foreground clusters in
the scan. Here a blob is **paired** with a LiDAR box:

- both are put in the map frame, each with the pose at its own timestamp (the scan's pose for
  the cluster, the image's for the camera), so the robot's motion between them cancels out;
- the cluster's points are projected into the image: a cluster **matches** a blob when some
  of its points fall in the blob's columns (plus `column_margin_px`) at a depth within
  `range_tolerance` of the blob's depth. Of several, the one with most points in the columns;
- a paired detection is placed at the **cluster's centre** (the LiDAR's range is better than
  the depth camera's at a distance); a blob with no cluster is **rejected** ("no_lidar"):
  something red with no box-shaped object under it (a reflection, a wall painted red, a
  wrong depth). This replaces the tracker's map check (gate 5), which had to wait for the
  map to show the box.

Fully visible LiDAR boxes (not `hidden`) with no colour (seen all round, also outside the
camera's view) are **proposals**:
"there may be a box here, look at it". They are tracked separately, for display (and for a
later stage to go and look).
"""
from dataclasses import dataclass

import numpy as np


@dataclass
class FusionConfig:
    max_scan_dt: float = 0.15        # s between an image and the scan paired with it
    range_tolerance: float = 0.20    # m between the blob's depth and the cluster's
    column_margin_px: int = 3        # columns beside the blob that still count
    # Votes on proposals (look_at)
    vote_min_range: float = 0.7      # m, camera to the box's centre
    vote_max_range: float = 1.6
    vote_centred: float = 0.5        # |u - cx| within this fraction of half the image width
    face_half_width: float = 0.08    # m each side of the centre: the face's middle columns
    face_heights: tuple = (0.05, 0.25)   # m above the floor: on the box's face
    above_heights: tuple = (0.34, 0.40)  # m: just above a box (0.30 m), still on a wall (0.6)
    face_tolerance: float = 0.15     # m, depth on the face vs where the LiDAR puts it
    above_gap: float = 0.15          # m; above the box farther than the face by this: a box
    max_red_fraction: float = 0.05   # red pixels on the face, above this: "red"
    box_half: float = 0.125


@dataclass
class MapBox:
    """A LiDAR box in the map frame."""
    center: tuple                    # (x, y)
    points: np.ndarray               # (N, 2)
    kind: str                        # "face" / "corner"
    stamp: float
    sensor: tuple                    # (x, y) of the LiDAR when it saw it
    hidden: bool = False             # partly hidden (lidar_boxes): not a proposal on its own


def to_map(boxes, map_from_laser, stamp):
    """lidar_boxes.LidarBox list (scan frame) -> MapBox list. map_from_laser: 4x4 (or 3x3
    2D homogeneous) pose of the scan frame in the map at the scan's time."""
    m = np.asarray(map_from_laser, dtype=float)
    if m.shape == (4, 4):
        rot, t = m[:2, :2], m[:2, 3]
    else:
        rot, t = m[:2, :2], m[:2, 2]
    out = []
    for b in boxes:
        pts = np.asarray(b.points) @ rot.T + t
        c = rot @ np.asarray(b.center) + t
        out.append(MapBox(center=(float(c[0]), float(c[1])), points=pts, kind=b.kind,
                          stamp=stamp, sensor=(float(t[0]), float(t[1])),
                          hidden=getattr(b, "hidden", False)))
    return out


def project(points_xy, z, optical_from_map, intrinsics):
    """Map points (N, 2) at height z -> (u column, depth) in the image; depth <= 0 = behind."""
    p = np.column_stack([points_xy, np.full(len(points_xy), z), np.ones(len(points_xy))])
    q = p @ np.asarray(optical_from_map).T
    depth = q[:, 2]
    with np.errstate(divide="ignore", invalid="ignore"):
        u = intrinsics.fx * q[:, 0] / depth + intrinsics.cx
    return u, depth


def pair(blob, boxes, optical_from_map, intrinsics, cfg=None, z=0.15):
    """The MapBox (from `boxes`) that matches `blob`, or None. `z`: any height (columns and
    depth don't depend on it)."""
    cfg = cfg or FusionConfig()
    u0, _, w, _ = blob.bbox
    lo, hi = u0 - cfg.column_margin_px, u0 + w + cfg.column_margin_px
    best, best_n = None, 0
    for b in boxes:
        u, depth = project(b.points, z, optical_from_map, intrinsics)
        inside = (depth > 0) & (u >= lo) & (u <= hi)
        if not inside.any():
            continue
        if abs(float(np.median(depth[inside])) - blob.depth) > cfg.range_tolerance:
            continue
        n = int(inside.sum())
        if n > best_n:
            best, best_n = b, n
    return best


def nearest_scan(scans, stamp, cfg=None):
    """From [(stamp, [MapBox])], the entry nearest `stamp` within max_scan_dt, or None."""
    cfg = cfg or FusionConfig()
    if not scans:
        return None
    s = min(scans, key=lambda e: abs(e[0] - stamp))
    return s if abs(s[0] - stamp) <= cfg.max_scan_dt else None


def look_at(xy, optical_from_map, intrinsics, depth, red, cfg=None):
    """The camera's vote on a proposal at map position `xy` in this frame: "red", "not red",
    "wall", or None (no clear view: off-centre, too near or far, hidden, out of the image).

    optical_from_map: 4x4, map -> camera optical frame (z forward), floor at map z = 0.
    depth: (H, W) metres registered to the colour image; red: (H, W) red mask (0/1).
    """
    cfg = cfg or FusionConfig()
    k = intrinsics
    h, w = depth.shape
    c = np.asarray(optical_from_map) @ np.array([xy[0], xy[1], 0.0, 1.0])
    rng = float(np.hypot(c[0], c[2]))
    if c[2] <= 0 or not cfg.vote_min_range <= rng <= cfg.vote_max_range:
        return None
    u = k.fx * c[0] / c[2] + k.cx
    if abs(u - k.cx) > cfg.vote_centred * (w / 2):
        return None
    face = rng - cfg.box_half                                 # depth of the near face, ~
    half_px = k.fx * cfg.face_half_width / c[2]
    j0, j1 = int(round(u - half_px)), int(round(u + half_px)) + 1

    def rows(z0, z1):
        """Image rows of heights z0..z1 (map) on the face, or None if out of the image."""
        out = []
        for z in (z0, z1):
            p = np.asarray(optical_from_map) @ np.array([xy[0], xy[1], z, 1.0])
            out.append(k.fy * p[1] / p[2] + k.cy)
        lo, hi = int(round(min(out))), int(round(max(out))) + 1
        return None if lo < 0 or hi > h else (lo, hi)
    if j0 < 0 or j1 > w:
        return None
    fr, ar = rows(*cfg.face_heights), rows(*cfg.above_heights)
    if fr is None or ar is None:
        return None
    d = depth[fr[0]:fr[1], j0:j1]
    d = d[np.isfinite(d) & (d > 0)]
    if len(d) == 0 or abs(float(np.median(d)) - face) > cfg.face_tolerance:
        return None                                           # hidden, or not there
    if red[fr[0]:fr[1], j0:j1].mean() > cfg.max_red_fraction:
        return "red"
    a = depth[ar[0]:ar[1], j0:j1]
    a = a[np.isfinite(a) & (a > 0)]
    if len(a) and float(np.median(a)) < face + cfg.above_gap:
        return "wall"
    return "not red"


@dataclass
class StandConfig:
    seed_radius: float = 0.20        # m; occupied cells this near the proposal are "it"
    max_reach: float = 0.35          # m from the proposal's centre; a box (half-diagonal
                                     # 0.18 m, drawn a cell or two fatter) stays within this
    window: float = 1.0              # m; the search looks this far
    occupied: int = 65               # % from which a map cell is occupied


def free_standing(grid, xy, cfg=None):
    """Whether the object at `xy` stands free in the map (a box) or is the tip of a wall:
    True, False, or None (nothing occupied there in the map yet).

    The occupied cells within seed_radius of xy and everything 8-connected to them (in a
    window round xy): a box is a small blob, all of it within max_reach of its centre; a wall
    end goes on, farther. A box touching a wall in the map (closer than a cell) looks like a
    wall here too; the red path doesn't use this.
    grid: (data H x W, resolution, (x, y) of cell (0, 0)'s corner), as /map.
    """
    from scipy import ndimage
    cfg = cfg or StandConfig()
    data, res, origin = grid
    h, w = data.shape
    ci = int(np.floor((xy[1] - origin[1]) / res))
    cj = int(np.floor((xy[0] - origin[0]) / res))
    r = int(np.ceil(cfg.window / res))
    i0, i1, j0, j1 = max(ci - r, 0), min(ci + r + 1, h), max(cj - r, 0), min(cj + r + 1, w)
    if i0 >= i1 or j0 >= j1:
        return None
    occ = np.asarray(data[i0:i1, j0:j1]) >= cfg.occupied
    ii, jj = np.mgrid[i0:i1, j0:j1]
    dist = np.hypot(origin[0] + (jj + 0.5) * res - xy[0], origin[1] + (ii + 0.5) * res - xy[1])
    seed = occ & (dist <= cfg.seed_radius)
    if not seed.any():
        return None
    labels, _ = ndimage.label(occ, structure=np.ones((3, 3)))
    blob = np.isin(labels, np.unique(labels[seed]))
    return bool(dist[blob].max() <= cfg.max_reach)
