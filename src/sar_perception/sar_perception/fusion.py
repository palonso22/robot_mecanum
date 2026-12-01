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
