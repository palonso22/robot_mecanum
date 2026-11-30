"""Victim detector for one RGB-D frame (Stage 6a): red boxes, not anything else. No ROS.

Victims are red boxes 0.25 x 0.25 x 0.30 m standing on the floor; the false victims in the
worlds are boxes of the same size in other colours (blue). One colour image plus the depth
image registered to it (Gazebo renders both from the colour camera, as the real Astra
registers depth to colour, so pixel (u, v) is the same point in both) go through four
gates. Each blob that fails one is kept with the name of that gate, so a frame can be
explained ("why wasn't that a victim?"):

1. **colour**: HSV mask of red (hue near 0 and near 180, i.e. both ends of OpenCV's 0-179
   circle, with enough saturation and brightness), a morphological opening against speckle,
   connected components, a minimum area in pixels. Blue/other colours never get here.
2. **border**: a blob touching the image border is a box only partly in view, so its size
   would be wrong; rejected here, it will be seen whole from somewhere else.
3. **depth / position**: median depth of the blob's pixels (robust to edge pixels that fall
   on the wall behind); must be within [min_range, max_range]. The blob centre at that depth,
   pushed back half a box along the ray (the camera sees the front face, not the centre),
   is the box centre in the camera's optical frame (x right, y down, z forward).
4. **size**: width and height in metres = pixels x depth / focal length must match a box
   (a face is 0.25 m wide, up to 0.35 m seen across a corner; 0.30 m tall); the blob must
   fill most of its bounding box (a solid face, not a thin reflection); and, if the camera's
   pose on the robot is given, the blob's bottom must be near the floor.
   **Partly hidden boxes**: a blob too narrow for a box is accepted if something nearer
   (a wall edge) is right beside it on its left or right, i.e. the box continues behind it.
   Then only the height, fill and floor are checked, and the box centre is placed half a
   box in from the edge that *is* visible (not at the visible part's centre). In the
   narrow-passage worlds the camera often sees a box only like that.

What can't be checked in one frame (is there really an object there in the map? seen from
several places?) is gate 5 and 6, in tracker.py.
"""
from dataclasses import dataclass

import cv2
import numpy as np


@dataclass
class Intrinsics:
    fx: float
    fy: float
    cx: float
    cy: float

    @classmethod
    def from_k(cls, k):
        """From a CameraInfo's row-major 3x3 K."""
        return cls(fx=k[0], fy=k[4], cx=k[2], cy=k[5])


@dataclass
class DetectorConfig:
    # 1. colour (OpenCV HSV: hue 0-179, saturation and value 0-255)
    red_hue_low: int = 10             # hue <= this ...
    red_hue_high: int = 170           # ... or hue >= this is red
    min_saturation: int = 120
    min_value: int = 50
    open_px: int = 3                  # opening kernel size
    min_area_px: int = 40
    # 2. border
    border_px: int = 2
    # 3. depth
    min_range: float = 0.3            # m
    max_range: float = 2.5            # m; the box is ~20 px wide at 2.5 m (320 x 240 image)
    box_width: float = 0.25           # m; width of a face
    box_depth: float = 0.25           # m; the centre is this/2 behind the visible face
    # 4. size
    min_width: float = 0.17           # m; 0.25 face, minus a margin for blur and edges
    max_width: float = 0.42           # m; 0.35 diagonal seen across a corner, plus margin
    min_height: float = 0.20          # m; 0.30 tall, the bottom may be cut by the floor
    max_height: float = 0.40
    min_fill: float = 0.6             # blob area / bounding-box area
    occluder_gap: float = 0.15        # m; beside the blob, this much nearer = hiding it
    occluder_px: int = 3              # columns beside the blob where that is checked
    min_visible_width: float = 0.04   # m; narrower slivers of a hidden box are ignored
    max_bottom_height: float = 0.10   # m above the floor, when the camera pose is known


@dataclass
class Blob:
    bbox: tuple                       # (u0, v0, width, height) pixels
    area: int                         # pixels
    centroid: tuple                   # (u, v) pixels
    rejected_by: str = None           # None = detection; else the gate that failed
    depth: float = float("nan")       # m, median over the blob
    point: np.ndarray = None          # box centre, optical frame (m)
    size: tuple = None                # (width, height) m
    fill: float = float("nan")
    bottom: float = float("nan")      # height of the blob's bottom above the floor, m
    hidden: str = None                # "left" / "right" / "both": side hidden by a nearer thing

    @property
    def accepted(self):
        return self.rejected_by is None


def red_mask(bgr, cfg):
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    h, s, v = hsv[..., 0], hsv[..., 1], hsv[..., 2]
    mask = (((h <= cfg.red_hue_low) | (h >= cfg.red_hue_high))
            & (s >= cfg.min_saturation) & (v >= cfg.min_value)).astype(np.uint8)
    if cfg.open_px > 1:
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN,
                                np.ones((cfg.open_px, cfg.open_px), np.uint8))
    return mask


def other_mask(bgr, cfg):
    """Strongly coloured pixels that are *not* red (e.g. the blue false victims). Only to show
    what the robot sees and ignores: a box-sized blob of this mask that passes gates 2-4 is a
    **non-victim** (a box, but not red)."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    h, s, v = hsv[..., 0], hsv[..., 1], hsv[..., 2]
    red = (h <= cfg.red_hue_low) | (h >= cfg.red_hue_high)
    mask = ((s >= cfg.min_saturation) & (v >= cfg.min_value) & ~red).astype(np.uint8)
    if cfg.open_px > 1:
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN,
                                np.ones((cfg.open_px, cfg.open_px), np.uint8))
    return mask


def colour_name(bgr, bbox):
    """Rough colour name of a blob from its median hue: for labels."""
    u0, v0, w, h = bbox
    hsv = cv2.cvtColor(bgr[v0:v0 + h, u0:u0 + w], cv2.COLOR_BGR2HSV)
    hue = float(np.median(hsv[..., 0]))
    for top, name in ((10, "red"), (25, "orange"), (35, "yellow"), (85, "green"),
                      (100, "cyan"), (130, "blue"), (160, "purple"), (180, "red")):
        if hue <= top:
            return name
    return "red"


def other_colour_blobs(bgr, cfg=None):
    """Bounding boxes (u0, v0, w, h) of other_mask blobs (display)."""
    cfg = cfg or DetectorConfig()
    n, _, stats, _ = cv2.connectedComponentsWithStats(other_mask(bgr, cfg), connectivity=8)
    return [tuple(int(x) for x in stats[i][:4]) for i in range(1, n)
            if stats[i][4] >= cfg.min_area_px]


def _hidden_side(depth, bbox, box_depth, cfg):
    """Which side of blob i has something nearer right beside it: None/left/right/both."""
    u0, v0, w, h = bbox
    rows = slice(v0, v0 + h)
    sides = []
    for side, cols in (("left", slice(max(u0 - cfg.occluder_px, 0), u0)),
                       ("right", slice(u0 + w, u0 + w + cfg.occluder_px))):
        d = depth[rows, cols]
        d = d[np.isfinite(d) & (d > 0)]
        if len(d) and np.median(d) < box_depth - cfg.occluder_gap:
            sides.append(side)
    return {0: None, 1: sides[0] if sides else None, 2: "both"}[len(sides)]


def detect(bgr, depth, intrinsics, cfg=None, base_from_optical=None, mask=None):
    """All red blobs of one frame, accepted ones with `rejected_by` None.

    bgr: (H, W, 3) uint8. depth: (H, W) float metres (0, NaN or inf = no reading), registered
    to the colour image. base_from_optical: optional 4x4 transform from the camera's optical
    frame to the robot's base_footprint (z up, z = 0 on the floor), for the floor check.
    mask: another colour mask instead of red (other_mask: find the non-victim boxes with
    the same geometry gates).
    """
    cfg = cfg or DetectorConfig()
    k = intrinsics
    height, width = depth.shape
    if mask is None:
        mask = red_mask(bgr, cfg)
    n, labels, stats, centroids = cv2.connectedComponentsWithStats(mask, connectivity=8)
    blobs = []
    for i in range(1, n):
        u0, v0, w, h, area = (int(x) for x in stats[i])
        if area < cfg.min_area_px:
            continue                                  # speckle: not even worth logging
        b = Blob(bbox=(u0, v0, w, h), area=area, centroid=tuple(centroids[i]))
        blobs.append(b)
        # 2. border
        if (u0 < cfg.border_px or v0 < cfg.border_px or u0 + w > width - cfg.border_px
                or v0 + h > height - cfg.border_px):
            b.rejected_by = "border"
            continue
        # 3. depth
        d = depth[labels == i]
        d = d[np.isfinite(d) & (d > 0)]
        if len(d) < area // 2:
            b.rejected_by = "no_depth"
            continue
        b.depth = float(np.median(d))
        if not cfg.min_range <= b.depth <= cfg.max_range:
            b.rejected_by = "range"
            continue
        # 4. size
        b.size = (w * b.depth / k.fx, h * b.depth / k.fy)
        b.fill = area / float(w * h)
        u, v = b.centroid
        if b.size[0] < cfg.min_width:
            b.hidden = _hidden_side(depth, b.bbox, b.depth, cfg)
            if b.hidden is None or b.size[0] < cfg.min_visible_width:
                b.rejected_by = "width"
                continue
            # The visible edge is the box's real edge: its centre is half a face inside.
            half = cfg.box_width / 2 * k.fx / b.depth
            if b.hidden == "left":
                u = u0 + w - half
            elif b.hidden == "right":
                u = u0 + half
        elif b.size[0] > cfg.max_width:
            b.rejected_by = "width"
            continue
        ray = np.array([(u - k.cx) / k.fx, (v - k.cy) / k.fy, 1.0])
        b.point = ray * b.depth + ray / np.linalg.norm(ray) * cfg.box_depth / 2
        if not cfg.min_height <= b.size[1] <= cfg.max_height:
            b.rejected_by = "height"
            continue
        if b.fill < cfg.min_fill:
            b.rejected_by = "fill"
            continue
        if base_from_optical is not None:
            bottom_cam = np.array([(u - k.cx) / k.fx * b.depth,
                                   (v0 + h - k.cy) / k.fy * b.depth, b.depth, 1.0])
            b.bottom = float((base_from_optical @ bottom_cam)[2])
            if abs(b.bottom) > cfg.max_bottom_height:
                b.rejected_by = "floor"
                continue
    return blobs
