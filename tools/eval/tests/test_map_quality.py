"""Tests for tools/eval/map_quality.py on small synthetic maps."""
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from map_quality import FREE, WALL, dilate, reference_on_grid, score  # noqa: E402

RES = 0.05


def room(size=40, wall_col=20):
    """Reference: free room with one vertical wall at column `wall_col` (row 0 = bottom)."""
    img = np.full((size, size), FREE, dtype=np.uint8)
    img[:, wall_col] = WALL
    return img


def masks_from(img):
    occ = img == WALL
    free = img == FREE
    return occ, free, occ | free


def test_perfect_map_scores_one():
    ref = room()
    occ, free, obs = masks_from(ref)
    s = score(occ, free, obs, RES, (0.0, 0.0), ref, RES, (0.0, 0.0))
    assert s["wall_precision"] == pytest.approx(1.0)
    assert s["wall_recall"] == pytest.approx(1.0)
    assert s["free_iou"] == pytest.approx(1.0)


def test_one_cell_offset_is_tolerated_three_cells_is_not():
    ref = room(wall_col=20)
    near = score(*masks_from(room(wall_col=21)), RES, (0.0, 0.0), ref, RES, (0.0, 0.0))
    assert near["wall_precision"] == pytest.approx(1.0)
    assert near["wall_recall"] == pytest.approx(1.0)
    far = score(*masks_from(room(wall_col=23)), RES, (0.0, 0.0), ref, RES, (0.0, 0.0))
    assert far["wall_precision"] == pytest.approx(0.0)
    assert far["wall_recall"] == pytest.approx(0.0)
    # Built free = all columns but 23, true free = all but 20: they share 38 of 40 columns.
    assert far["free_iou"] == pytest.approx(38 / 40)


def test_unobserved_area_does_not_count():
    ref = room(wall_col=20)
    occ, free, obs = masks_from(ref)
    # The robot only saw the left half (columns 0..21): the right part is unknown.
    occ[:, 22:] = False
    free[:, 22:] = False
    obs[:, 22:] = False
    s = score(occ, free, obs, RES, (0.0, 0.0), ref, RES, (0.0, 0.0))
    assert s["wall_recall"] == pytest.approx(1.0)
    assert s["free_iou"] == pytest.approx(1.0)


def test_phantom_wall_lowers_precision():
    ref = room(wall_col=20)
    occ, free, obs = masks_from(ref)
    occ[:, 5] = True                                  # a wall that isn't there
    free[:, 5] = False
    s = score(occ, free, obs, RES, (0.0, 0.0), ref, RES, (0.0, 0.0))
    assert s["wall_precision"] == pytest.approx(0.5)
    assert s["wall_recall"] == pytest.approx(1.0)


def test_reference_is_looked_up_in_world_coordinates():
    ref = room(wall_col=20)                           # wall at x in [1.00, 1.05)
    # Built grid with another origin: its column 10 is x in [1.00, 1.05).
    on_grid = reference_on_grid(ref, RES, (0.0, 0.0), (40, 40), RES, (0.5, 0.0))
    assert (on_grid[:, 10] == WALL).all()
    assert (on_grid[:, 31:] == 205).all()             # beyond the reference: unknown


def test_dilate():
    m = np.zeros((5, 5), bool)
    m[2, 2] = True
    assert dilate(m, 1).sum() == 9
    assert dilate(m, 2).sum() == 25
