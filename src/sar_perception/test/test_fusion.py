"""Tests for sar_perception.fusion: a camera at the map origin looking along +x."""
import math

import numpy as np
import pytest

from sar_perception.detector import Blob, Intrinsics
from sar_perception.fusion import (FusionConfig, MapBox, free_standing, look_at, nearest_scan,
                                   pair, to_map)
from sar_perception.lidar_boxes import LidarBox

K = Intrinsics(fx=277.0, fy=277.0, cx=160.0, cy=120.0)
# Optical frame (x right, y down, z forward) in the map: z = map x, x = map -y, y = map -z.
MAP_FROM_OPTICAL = np.array([[0, 0, 1, 0], [-1, 0, 0, 0], [0, -1, 0, 0.15], [0, 0, 0, 1.0]])
OPTICAL_FROM_MAP = np.linalg.inv(MAP_FROM_OPTICAL)


def face(x, y, half=0.125, n=8):
    """A box face seen face-on: points along y at distance x, as a MapBox."""
    pts = np.column_stack([np.full(n, x), np.linspace(y - half, y + half, n)])
    return MapBox(center=(x + half, y), points=pts, kind="face", stamp=0.0, sensor=(0, 0))


def blob_of(x, y, half=0.125):
    """The camera blob of a box face at distance x, centre y (map)."""
    u_left = K.cx - K.fx * (y + half) / x            # map +y is image left
    w = K.fx * 2 * half / x
    return Blob(bbox=(int(u_left), 100, int(w), 40), area=int(w) * 40,
                centroid=(u_left + w / 2, 120), depth=x)


def test_blob_pairs_with_the_box_in_front():
    b = face(1.5, 0.0)
    assert pair(blob_of(1.5, 0.0), [b], OPTICAL_FROM_MAP, K) is b


def test_cluster_at_another_depth_does_not_pair():
    # Same columns, but the cluster is a wall 1 m behind the blob's depth.
    wall = face(2.5, 0.0, half=0.4)
    assert pair(blob_of(1.5, 0.0), [wall], OPTICAL_FROM_MAP, K) is None


def test_cluster_in_other_columns_does_not_pair():
    assert pair(blob_of(1.5, 0.0), [face(1.5, 0.8)], OPTICAL_FROM_MAP, K) is None


def test_cluster_behind_the_camera_does_not_pair():
    assert pair(blob_of(1.5, 0.0), [face(-1.5, 0.0)], OPTICAL_FROM_MAP, K) is None


def test_of_two_clusters_the_one_in_the_blob_wins():
    near_edge = face(1.5, 0.3)                          # only its edge in the margin
    right = face(1.5, 0.0)
    assert pair(blob_of(1.5, 0.0), [near_edge, right], OPTICAL_FROM_MAP, K) is right


def test_to_map_moves_and_turns_the_cluster():
    lb = LidarBox(center=(1.0, 0.0), points=np.array([[0.875, -0.1], [0.875, 0.1]]),
                  kind="face", sides=(0.2,), bearing=(0, 0), range=0.88)
    c, s = math.cos(math.pi / 2), math.sin(math.pi / 2)
    m = np.array([[c, -s, 0, 2.0], [s, c, 0, 1.0], [0, 0, 1, 0], [0, 0, 0, 1]])
    (mb,) = to_map([lb], m, 7.0)
    assert mb.center == pytest.approx((2.0, 2.0))
    assert mb.points[0] == pytest.approx((2.1, 1.875))
    assert mb.sensor == (2.0, 1.0) and mb.stamp == 7.0


def test_nearest_scan_within_the_time_limit():
    scans = [(1.0, ["a"]), (1.1, ["b"]), (1.2, ["c"])]
    assert nearest_scan(scans, 1.12)[1] == ["b"]
    assert nearest_scan(scans, 1.5, FusionConfig(max_scan_dt=0.15)) is None
    assert nearest_scan([], 1.0) is None


# --- votes on proposals (look_at) ----------------------------------------------------------

H, W = 240, 320


def render(objects, background=3.0):
    """Depth image and red mask from the camera of MAP_FROM_OPTICAL (0.15 m above the floor,
    looking along +x) of upright objects: (x_face, y_centre, half_width, height, red)."""
    depth = np.full((H, W), background)
    red = np.zeros((H, W), np.uint8)
    v, u = np.mgrid[0:H, 0:W]
    for x, y, half, height, is_red in sorted(objects, key=lambda o: -o[0]):
        # Pixel (u, v) sees the plane x = x_face at map y = -(u - cx) x / fx, z = 0.15 -
        # (v - cy) x / fy.
        my = -(u - K.cx) * x / K.fx
        mz = 0.15 - (v - K.cy) * x / K.fy
        hit = (np.abs(my - y) <= half) & (mz >= 0) & (mz <= height)
        depth[hit] = x
        red[hit] = 1 if is_red else 0
    return depth, red


def test_vote_not_red_on_a_blue_box():
    depth, red = render([(1.0 - 0.125, 0.0, 0.125, 0.30, False)])
    assert look_at((1.0, 0.0), OPTICAL_FROM_MAP, K, depth, red) == "not red"


def test_vote_red_on_a_red_box():
    depth, red = render([(1.0 - 0.125, 0.0, 0.125, 0.30, True)])
    assert look_at((1.0, 0.0), OPTICAL_FROM_MAP, K, depth, red) == "red"


def test_vote_wall_on_a_wall_end():
    # A wall seen end-on that the LiDAR took for a box: as tall as a wall (0.6 m).
    depth, red = render([(1.0 - 0.125, 0.0, 0.125, 0.60, False)])
    assert look_at((1.0, 0.0), OPTICAL_FROM_MAP, K, depth, red) == "wall"


def test_no_vote_when_hidden_or_off_centre_or_far():
    hidden, red = render([(1.0 - 0.125, 0.0, 0.125, 0.30, False), (0.5, 0.0, 0.3, 0.6, False)])
    assert look_at((1.0, 0.0), OPTICAL_FROM_MAP, K, hidden, red) is None
    depth, red = render([(1.0 - 0.125, 0.5, 0.125, 0.30, False)])
    assert look_at((1.0, 0.5), OPTICAL_FROM_MAP, K, depth, red) is None      # off-centre
    depth, red = render([(2.5, 0.0, 0.125, 0.30, False)])
    assert look_at((2.625, 0.0), OPTICAL_FROM_MAP, K, depth, red) is None    # too far


# --- free_standing: a box or the tip of a wall, in the map --------------------------------

def _grid(size=4.0, res=0.05):
    n = int(size / res)
    return np.zeros((n, n), np.int16), res, (0.0, 0.0)


def _fill(g, x0, y0, x1, y1):
    data, res, _ = g
    data[int(y0 / res):int(y1 / res) + 1, int(x0 / res):int(x1 / res) + 1] = 100


def test_free_standing_box():
    g = _grid()
    _fill(g, 1.875, 1.875, 2.125, 2.125)                  # a 0.25 m box at (2, 2)
    _fill(g, 0.0, 3.0, 4.0, 3.02)                          # a wall 0.85 m away
    assert free_standing(g, (2.0, 2.0)) is True


def test_wall_end_is_not_free_standing():
    g = _grid()
    _fill(g, 1.99, 0.0, 2.01, 2.0)                        # a wall ending at (2, 2)
    assert free_standing(g, (2.0, 1.9)) is False


def test_nothing_in_the_map_yet():
    assert free_standing(_grid(), (2.0, 2.0)) is None
