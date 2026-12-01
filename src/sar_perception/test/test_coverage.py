"""Tests for sar_perception.coverage: synthetic depth images from a camera looking along +x."""
import math

import numpy as np
import pytest

from sar_perception.coverage import CoverageConfig, SeenGrid, coverage, target_cells, view_rays
from sar_perception.detector import Intrinsics

K = Intrinsics(fx=277.0, fy=277.0, cx=160.0, cy=120.0)
H, W = 240, 320
CAM_Z = 0.15
# Optical frame (x right, y down, z forward) in the map: z = map x, x = map -y, y = map -z.
MAP_FROM_OPTICAL = np.array([[0, 0, 1, 0], [-1, 0, 0, 0], [0, -1, 0, CAM_Z], [0, 0, 0, 1.0]])


def render(objects=(), far=6.0):
    """Depth image of the floor plus upright faces (x_face, y_centre, half_width, height)."""
    v, u = np.mgrid[0:H, 0:W].astype(float)
    depth = np.full((H, W), np.inf)
    below = v > K.cy + 0.5                                   # rays that reach the floor
    floor = CAM_Z * K.fy / (v - K.cy + 1e-9)
    depth[below] = np.where(floor[below] < far, floor[below], np.inf)
    for x, y, half, height in sorted(objects, key=lambda o: -o[0]):
        my = -(u - K.cx) * x / K.fx
        mz = CAM_Z - (v - K.cy) * x / K.fy
        hit = (np.abs(my - y) <= half) & (mz >= 0) & (mz <= height)
        depth[hit] = np.minimum(depth[hit], x)
    return depth


def test_open_floor_is_seen_to_the_detector_range():
    cam, ends = view_rays(render(), K, MAP_FROM_OPTICAL)
    r = np.hypot(*(ends - cam).T)
    assert len(ends) == CoverageConfig().columns
    assert r == pytest.approx(np.full(len(r), 2.0), abs=1e-6)


def test_a_box_blocks_the_view_behind_it():
    cam, ends = view_rays(render([(1.0, 0.0, 0.125, 0.30)]), K, MAP_FROM_OPTICAL)
    r = np.hypot(*(ends - cam).T)
    ahead = np.abs(ends[:, 1]) < 0.08                        # columns that hit the box
    assert ahead.any() and np.all(np.abs(r[ahead] - 1.0) < 0.03)
    assert np.all(r[~ahead & (np.abs(ends[:, 1]) > 0.3)] > 1.9)


def test_the_view_is_narrower_than_the_image():
    # Border columns are left out: a box there would touch the image border.
    cam, ends = view_rays(render(), K, MAP_FROM_OPTICAL)
    half_fov = math.atan2(W / 2, K.fx)
    widest = np.max(np.abs(np.arctan2(ends[:, 1] - cam[1], ends[:, 0] - cam[0])))
    assert widest < half_fov - math.radians(1.5)


def test_seen_grid_and_coverage():
    cfg = CoverageConfig()
    seen = SeenGrid(cfg)
    cam, ends = view_rays(render(), K, MAP_FROM_OPTICAL)
    seen.mark(cam, ends)
    assert seen.lookup(np.array([[1.0, 0.0]]))[0]           # in front: seen
    assert not seen.lookup(np.array([[-1.0, 0.0]]))[0]      # behind: not
    # A free 4 x 4 m room around the camera, walls round it: roughly the front wedge seen.
    n = 80
    data = np.zeros((n, n), np.int16)
    data[0, :] = data[-1, :] = data[:, 0] = data[:, -1] = 100
    grid = (data, 0.05, (-2.0, -2.0))
    frac, target, seen_map = coverage(seen, grid, cfg)
    assert 0.05 < frac < 0.25 and seen_map.sum() <= target.sum()


def test_target_cells_keep_off_walls():
    data = np.zeros((40, 40), np.int16)
    data[:, 0] = 100
    t = target_cells((data, 0.05, (0.0, 0.0)))
    assert not t[:, 1:3].any() and t[:, 5:].all()
