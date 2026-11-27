"""How good is a built occupancy map, compared with the world's true map. No ROS.

The reference is a Nav2 map (`.yaml` + `.pgm`, e.g. yahboom_rosmaster_gazebo/maps): pixel 0 =
wall, 254 = free, 205 = unknown. Both maps are in the world frame, so they are compared cell
by cell (the reference is looked up at the centre of every built cell).

Only what the robot could see counts, so an unexplored corner is not an error:

- **wall precision**: of the cells the built map calls wall, the fraction that are within
  `tolerance` cells of a real wall. Low = phantom or smeared walls.
- **wall recall**: of the real wall cells next to space the robot observed (wall faces it
  could see), the fraction with a built wall within `tolerance` cells. Low = missing walls.
- **free IoU**: over the observed area, intersection-over-union of "free" in the built map
  and in the reference. Low = free space where walls are, or walls where free space is.

The tolerance (1 cell = 5 cm by default) absorbs the half-cell quantisation of both maps.
"""
import os
import re

import numpy as np

WALL, FREE = 0, 254


def load_nav2_map(yaml_path):
    """(image with row 0 at the BOTTOM (y up), resolution, (origin_x, origin_y))."""
    import yaml
    with open(yaml_path, encoding="utf-8") as f:
        meta = yaml.safe_load(f)
    image_path = os.path.join(os.path.dirname(yaml_path), meta["image"])
    raw = open(image_path, "rb").read()
    tokens = re.findall(rb"\S+", raw[:64])
    if tokens[0] != b"P5":
        raise ValueError(f"{image_path}: only binary PGM (P5) is supported")
    w, h = int(tokens[1]), int(tokens[2])
    img = np.frombuffer(raw[-w * h:], np.uint8).reshape(h, w)
    return img[::-1].copy(), float(meta["resolution"]), tuple(meta["origin"][:2])


def dilate(mask, cells=1):
    """Binary dilation with a (2·cells+1)² square, numpy only."""
    out = mask.copy()
    h, w = mask.shape
    padded = np.pad(mask, cells)
    for di in range(-cells, cells + 1):
        for dj in range(-cells, cells + 1):
            out |= padded[cells + di:cells + di + h, cells + dj:cells + dj + w]
    return out


def reference_on_grid(ref_img, ref_res, ref_origin, shape, res, origin):
    """Reference pixel value at the centre of every built cell (205 = unknown outside)."""
    h, w = shape
    xs = origin[0] + (np.arange(w) + 0.5) * res
    ys = origin[1] + (np.arange(h) + 0.5) * res
    rj = np.floor((xs - ref_origin[0]) / ref_res).astype(int)
    ri = np.floor((ys - ref_origin[1]) / ref_res).astype(int)
    rh, rw = ref_img.shape
    out = np.full(shape, 205, dtype=np.uint8)
    vi, vj = (ri >= 0) & (ri < rh), (rj >= 0) & (rj < rw)
    out[np.ix_(vi, vj)] = ref_img[np.ix_(ri[vi], rj[vj])]
    return out


def score(occupied, free, observed, res, origin, ref_img, ref_res, ref_origin, tolerance=1):
    """Map-quality numbers for a built map given as boolean masks on its own grid."""
    ref = reference_on_grid(ref_img, ref_res, ref_origin, occupied.shape, res, origin)
    ref_wall, ref_free = ref == WALL, ref == FREE
    near_ref_wall = dilate(ref_wall, tolerance)
    near_built_wall = dilate(occupied, tolerance)
    # Real wall cells the robot could have seen: next to cells with free evidence.
    visible_walls = ref_wall & dilate(free, tolerance)
    built_free_obs = free & observed
    ref_free_obs = ref_free & observed
    union = (built_free_obs | ref_free_obs).sum()
    n_occ = int(occupied.sum())
    n_vis = int(visible_walls.sum())
    return {
        "wall_precision": float((occupied & near_ref_wall).sum() / n_occ) if n_occ else float("nan"),
        "wall_recall": float((visible_walls & near_built_wall).sum() / n_vis) if n_vis else float("nan"),
        "free_iou": float((built_free_obs & ref_free_obs).sum() / union) if union else float("nan"),
        "built_wall_cells": n_occ,
        "visible_true_wall_cells": n_vis,
        "observed_cells": int(observed.sum()),
    }
