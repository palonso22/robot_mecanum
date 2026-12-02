"""Victim tracker (Stage 6b): from single-frame detections to confirmed victims. No ROS.

detector.py (gates 1-4) says "a red box seems to be here" for one frame. A single frame can
be wrong; the tracker adds two gates that need more than one frame:

5. **map check**: a candidate is only confirmed while an occupied cell of the latest SLAM map
   lies within `map_radius` of its position. A real box is solid, so the LiDAR sees it too;
   a candidate with no object under it (a red reflection, a wrong depth) is "floating".
   Checked on the *candidate*, and again on every map update (`update_map`), not on single
   detections: live, a box glimpsed for the first time is often not in the map yet (our SLAM
   draws it from keyframe scans, published once a second), and rejecting those detections
   threw away exactly the rare first glimpses (46 % of them in a maze_3 run).
6. **multi-view confirmation**: detections within `assoc_radius` of a candidate's position
   join it (the nearest one); otherwise they start a new **candidate**. A candidate becomes
   a **victim** once it has `min_detections` detections, seen from `min_viewpoints` robot
   (camera) positions at least `viewpoint_spacing` apart, with a spread (median distance of
   its detections to its position) under `max_spread`. Standing still in front of one box
   gives many frames from one place: the second viewpoint is what rules out a one-off.

A candidate's position is the median of its detections (robust to the odd bad one).
Candidates that end up closer than `assoc_radius` (each built from a different side of the
same box) are merged. A victim stays confirmed.

**Anchoring to SLAM keyframes** (Stage 7c): a loop closure moves the keyframes, and with
them the map; detections placed before it would stay where the old estimate put them. So,
once `keyframes` is set (the SLAM keyframe poses, /slam/keyframes), each detection and each
viewpoint is also stored relative to the newest keyframe (the one SLAM was tracking from
when it was placed), and `move_keyframes()` recomputes them from the new keyframe poses (and
merges candidates that now overlap).

Positions are in the map frame, metres. The grid is the occupancy map as /map publishes it:
(int array H x W, -1 unknown or 0-100 %; resolution; (x, y) of cell (0, 0)'s corner).
"""
from dataclasses import dataclass, field
import math

import numpy as np


@dataclass
class TrackerConfig:
    map_radius: float = 0.20          # m from the detection to an occupied map cell
    occupied: int = 65                # % from which a map cell is occupied (as Nav2)
    assoc_radius: float = 0.35        # m; detections this close join a candidate
    min_detections: int = 5
    min_viewpoints: int = 2
    viewpoint_spacing: float = 0.30   # m between camera positions counted as different views
    max_spread: float = 0.15          # m, median distance of detections to the position
    # Detections kept per candidate (the oldest dropped), 0 = all. The LiDAR proposals get a
    # box from every scan: with all kept, each update re-took medians over thousands of
    # points for every proposal (perception at 86 % CPU). A box doesn't move.
    max_points: int = 0


@dataclass
class Candidate:
    id: int
    points: list = field(default_factory=list)       # (x, y) of each detection
    stamps: list = field(default_factory=list)
    viewpoints: list = field(default_factory=list)   # distinct camera positions (x, y)
    anchors: list = field(default_factory=list)      # per point: (keyframe, (x, y) in it) or None
    view_anchors: list = field(default_factory=list)  # the same per viewpoint
    in_map: bool = None                              # gate 5 on the latest map; None = no map
    confirmed: bool = False
    confirmed_at: float = None                       # stamp of confirmation

    @property
    def position(self):
        p = np.asarray(self.points)
        return float(np.median(p[:, 0])), float(np.median(p[:, 1]))

    @property
    def spread(self):
        x, y = self.position
        p = np.asarray(self.points)
        return float(np.median(np.hypot(p[:, 0] - x, p[:, 1] - y)))

    def add_viewpoint(self, camera, spacing, anchor=None):
        if all(math.hypot(camera[0] - v[0], camera[1] - v[1]) >= spacing
               for v in self.viewpoints):
            self.viewpoints.append(tuple(camera))
            self.view_anchors.append(anchor)


def to_keyframe(pose, xy):
    """xy (map) in the frame of the keyframe at pose (x, y, yaw)."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    dx, dy = xy[0] - pose[0], xy[1] - pose[1]
    return (c * dx + s * dy, -s * dx + c * dy)


def from_keyframe(pose, rel):
    """Inverse of to_keyframe: a point in a keyframe's frame, in the map."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return (pose[0] + c * rel[0] - s * rel[1], pose[1] + s * rel[0] + c * rel[1])


def near_occupied(grid, xy, radius, occupied=65):
    """Whether an occupied cell lies within `radius` of xy."""
    data, res, origin = grid
    h, w = data.shape
    r = int(math.ceil(radius / res))
    ci = int(math.floor((xy[1] - origin[1]) / res))
    cj = int(math.floor((xy[0] - origin[0]) / res))
    i0, i1, j0, j1 = max(ci - r, 0), min(ci + r + 1, h), max(cj - r, 0), min(cj + r + 1, w)
    if i0 >= i1 or j0 >= j1:
        return False
    ii, jj = np.nonzero(data[i0:i1, j0:j1] >= occupied)
    if len(ii) == 0:
        return False
    cx = origin[0] + (jj + j0 + 0.5) * res
    cy = origin[1] + (ii + i0 + 0.5) * res
    return bool(np.hypot(cx - xy[0], cy - xy[1]).min() <= radius)


class Tracker:
    def __init__(self, cfg=None):
        self.cfg = cfg or TrackerConfig()
        self.candidates = []
        self.grid = None
        self.keyframes = []           # SLAM keyframe poses (x, y, yaw); empty: no anchoring
        self._next_id = 1

    def anchor(self, xy):
        """(newest keyframe, xy in its frame), or None without keyframes."""
        if not self.keyframes:
            return None
        k = len(self.keyframes) - 1
        return k, to_keyframe(self.keyframes[k], xy)

    def move_keyframes(self, poses):
        """New keyframe poses (all of them, in order): recompute every anchored detection
        and viewpoint, then merge candidates that now overlap (a merged one may now be
        ready). Returns (largest move of a candidate's position in m, candidates this
        confirmed)."""
        self.keyframes = [tuple(p) for p in poses]
        moved = 0.0
        for c in self.candidates:
            before = c.position if c.points else None
            for lst, anchors in ((c.points, c.anchors), (c.viewpoints, c.view_anchors)):
                for n, a in enumerate(anchors):
                    if a is not None and a[0] < len(self.keyframes):
                        lst[n] = from_keyframe(self.keyframes[a[0]], a[1])
            if before is not None:
                x, y = c.position
                moved = max(moved, math.hypot(x - before[0], y - before[1]))
        done = []
        for c in list(self.candidates):
            if c in self.candidates:
                self._merge(c)
                self._check_map(c)
        for c in self.candidates:
            if not c.confirmed and self._ready(c):
                c.confirmed, c.confirmed_at = True, max(c.stamps)
                done.append(c)
        return moved, done

    @property
    def victims(self):
        return [c for c in self.candidates if c.confirmed]

    @property
    def floating(self):
        """Unconfirmed candidates with nothing solid under them in the latest map."""
        return [c for c in self.candidates if not c.confirmed and c.in_map is False]

    def update_map(self, grid):
        """A new map: re-check gate 5 for every unconfirmed candidate. Returns the
        candidates this confirmed."""
        self.grid = grid
        done = []
        for c in self.candidates:
            if not c.confirmed:
                self._check_map(c)
                if self._ready(c):
                    c.confirmed = True
                    c.confirmed_at = c.stamps[-1]
                    done.append(c)
        return done

    def _check_map(self, c):
        if self.grid is not None:
            c.in_map = near_occupied(self.grid, c.position, self.cfg.map_radius,
                                     self.cfg.occupied)

    def add(self, stamp, xy, camera_xy, grid=None):
        """One accepted detection (map frame). `grid`: the latest map, if it changed.
        Returns (candidate, what happened): "new", "joined", "confirmed" (this detection
        confirmed it)."""
        cfg = self.cfg
        if grid is not None:
            self.grid = grid
        best, best_d = None, cfg.assoc_radius
        for c in self.candidates:
            px, py = c.position
            d = math.hypot(px - xy[0], py - xy[1])
            if d <= best_d:
                best, best_d = c, d
        if best is None:
            best = Candidate(id=self._next_id)
            self._next_id += 1
            self.candidates.append(best)
            what = "new"
        else:
            what = "joined"
        best.points.append((float(xy[0]), float(xy[1])))
        best.stamps.append(stamp)
        best.anchors.append(self.anchor(xy))
        if cfg.max_points and len(best.points) > cfg.max_points:
            del best.points[:-cfg.max_points], best.stamps[:-cfg.max_points]
            del best.anchors[:-cfg.max_points]
        best.add_viewpoint(camera_xy, cfg.viewpoint_spacing, self.anchor(camera_xy))
        self._merge(best)
        self._check_map(best)
        if not best.confirmed and self._ready(best):
            best.confirmed, best.confirmed_at = True, stamp
            what = "confirmed"
        return best, what

    def _ready(self, c):
        cfg = self.cfg
        return (len(c.points) >= cfg.min_detections
                and len(c.viewpoints) >= cfg.min_viewpoints
                and c.spread <= cfg.max_spread
                and c.in_map is not False)                  # no map yet: not checked

    def _merge(self, c):
        """Fold any other candidate now within assoc_radius of c into c."""
        for other in list(self.candidates):
            if other is c:
                continue
            ox, oy = other.position
            cx, cy = c.position
            if math.hypot(ox - cx, oy - cy) <= self.cfg.assoc_radius:
                c.points += other.points
                c.stamps += other.stamps
                c.anchors += other.anchors
                for v, a in zip(other.viewpoints, other.view_anchors):
                    c.add_viewpoint(v, self.cfg.viewpoint_spacing, a)
                if other.confirmed and not c.confirmed:
                    c.confirmed, c.confirmed_at = True, other.confirmed_at
                self.candidates.remove(other)
