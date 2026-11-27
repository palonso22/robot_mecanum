"""Tests for mecanum_slam.grid: cases whose map is known exactly."""
import math

import numpy as np
import pytest

from mecanum_slam.grid import OccupancyGrid
from mecanum_slam.se2 import compose, transform_points


def test_single_ray_marks_free_cells_and_a_hit():
    g = OccupancyGrid(resolution=0.1, grow_margin_m=0.5)
    # Sensor at the origin looking along +x; one ray hits at 1.05 m.
    g.integrate((0.0, 0.0, 0.0), [1.05], [0.0], 0.05, 12.0)
    i, j = g.cell_of(np.array([0.05, 0.55, 0.95, 1.05]), np.zeros(4))
    assert g.L[i[0], j[0]] == pytest.approx(g.l_free)       # at the sensor
    assert g.L[i[1], j[1]] == pytest.approx(g.l_free)       # middle of the ray
    assert g.L[i[2], j[2]] == pytest.approx(g.l_free)       # just before the hit
    assert g.L[i[3], j[3]] == pytest.approx(g.l_occ)        # the hit cell
    bi, bj = g.cell_of(1.35, 0.0)
    assert g.L[bi, bj] == 0                                  # behind the wall: unknown


def test_each_cell_updated_once_per_scan():
    g = OccupancyGrid(resolution=0.1, grow_margin_m=0.5)
    angles = np.linspace(-0.01, 0.01, 50)            # 50 nearly identical rays
    g.integrate((0.0, 0.0, 0.0), np.full(50, 1.0), angles, 0.05, 12.0)
    assert g.L.min() >= g.l_free - 1e-6               # no cell got more than one free update
    assert g.L.max() <= g.l_occ + 1e-6


def test_no_hit_ray_clears_but_marks_no_wall():
    g = OccupancyGrid(resolution=0.1, grow_margin_m=0.5)
    g.integrate((0.0, 0.0, 0.0), [math.inf], [0.0], 0.05, 2.0)
    assert not g.occupied().any()
    i, j = g.cell_of(1.5, 0.0)
    assert g.L[i, j] == pytest.approx(g.l_free)


def test_short_and_nan_rays_are_ignored():
    g = OccupancyGrid(resolution=0.1, grow_margin_m=0.5)
    g.integrate((0.0, 0.0, 0.0), [0.01, math.nan], [0.0, 1.0], 0.05, 12.0)
    assert g.origin is None                           # nothing integrated, no grid yet


def test_repeated_scans_converge_and_saturate():
    g = OccupancyGrid(resolution=0.1, grow_margin_m=0.5)
    for _ in range(20):
        g.integrate((0.0, 0.0, 0.0), [1.05], [0.0], 0.05, 12.0)
    i, j = g.cell_of(1.05, 0.0)
    assert g.L[i, j] == pytest.approx(g.l_max)
    assert g.occupied()[i, j]
    fi, fj = g.cell_of(0.55, 0.0)
    assert g.L[fi, fj] == pytest.approx(g.l_min)
    assert g.free()[fi, fj]


def test_grid_grows_and_keeps_its_contents():
    g = OccupancyGrid(resolution=0.1, grow_margin_m=0.2)
    g.integrate((0.0, 0.0, 0.0), [1.05], [0.0], 0.05, 12.0)
    wall_before = g.cell_of(1.05, 0.0)
    world_wall = (g.origin[0] + (wall_before[1] + 0.5) * g.res,
                  g.origin[1] + (wall_before[0] + 0.5) * g.res)
    # A ray far to the lower-left forces the grid to grow in -x and -y.
    g.integrate((0.0, 0.0, 0.0), [5.05], [math.radians(225)], 0.05, 12.0)
    i, j = g.cell_of(*world_wall)
    assert g.L[i, j] == pytest.approx(g.l_occ)       # same world cell, still a wall
    xmin, _, ymin, _ = g.extent()
    assert xmin < -3.5 and ymin < -3.5


def test_square_room_from_known_poses():
    # A 4 m × 4 m room (walls at ±2 m) seen from three poses: every wall cell the rays hit
    # must be within one cell of the true wall, and the middle of the room must be free.
    g = OccupancyGrid(resolution=0.05)
    angles = np.linspace(-math.pi, math.pi, 720, endpoint=False)
    for pose in [(0.0, 0.0, 0.0), (0.8, -0.5, 1.0), (-1.0, 0.7, -2.0)]:
        ranges = []
        for a in angles:
            dx, dy = math.cos(pose[2] + a), math.sin(pose[2] + a)
            tx = (2.0 - pose[0]) / dx if dx > 0 else (-2.0 - pose[0]) / dx if dx < 0 else math.inf
            ty = (2.0 - pose[1]) / dy if dy > 0 else (-2.0 - pose[1]) / dy if dy < 0 else math.inf
            ranges.append(min(tx, ty))
        g.integrate(pose, ranges, angles, 0.05, 12.0)
    occ_i, occ_j = np.nonzero(g.occupied())
    x = g.origin[0] + (occ_j + 0.5) * g.res
    y = g.origin[1] + (occ_i + 0.5) * g.res
    dist_to_wall = np.minimum(np.abs(np.abs(x) - 2.0), np.abs(np.abs(y) - 2.0))
    assert len(x) > 200
    assert dist_to_wall.max() <= g.res + 1e-9
    ci, cj = g.cell_of(0.3, 0.3)
    assert g.free()[ci, cj]


def test_compose_laser_mount():
    # Laser mounted 0.043 m ahead, rotated 180° (as on the ROSMASTER X3).
    robot = (1.0, 2.0, math.pi / 2)
    laser = compose(robot, (0.043, 0.0, math.pi))
    assert laser[0] == pytest.approx(1.0)
    assert laser[1] == pytest.approx(2.043)
    assert abs(laser[2] + math.pi / 2) < 1e-9 or abs(laser[2] - 3 * math.pi / 2) < 1e-9
    p = transform_points(laser, [[1.0, 0.0]])        # 1 m along the laser's +x = robot's back
    assert p[0, 0] == pytest.approx(1.0)
    assert p[0, 1] == pytest.approx(1.043)
