"""Tests for sar_mission.inspection on synthetic maps with an obvious answer."""
import math

import numpy as np
import pytest

from sar_exploration.frontiers import FrontierConfig, find_frontiers
from sar_mission.inspection import InspectConfig, inspection_pose, line_of_sight

RES = 0.05
ORIGIN = (0.0, 0.0)


def room(w=4.0, h=3.0):
    """A free room with walls round it; (0, 0) at its lower-left corner."""
    g = np.zeros((int(h / RES), int(w / RES)), dtype=np.int16)
    g[0, :] = g[-1, :] = g[:, 0] = g[:, -1] = 100
    return g


def put_box(g, x, y, half=0.125):
    i0, i1 = int((y - half) / RES), int((y + half) / RES)
    j0, j1 = int((x - half) / RES), int((x + half) / RES)
    g[i0:i1 + 1, j0:j1 + 1] = 100


def plan(g, robot, target, viewpoints=(), cfg=None):
    r = find_frontiers(g, RES, ORIGIN, robot, FrontierConfig())
    return inspection_pose(g, RES, ORIGIN, target, list(viewpoints), r.passable, r.distance,
                           cfg)


def test_line_of_sight_blocked_by_a_wall():
    g = room()
    g[:, 40] = 100                                       # a wall at x = 2.0
    ok = line_of_sight(g, RES, ORIGIN, [(1.0, 1.5), (2.5, 1.5)], (3.5, 1.5), 0.2, 50)
    assert list(ok) == [False, True]


def test_pose_faces_the_box_at_about_a_metre():
    g = room()
    put_box(g, 3.0, 1.5)
    p = plan(g, (1.0, 1.5), (3.0, 1.5))
    assert p is not None
    assert 0.8 <= p.range <= 1.5 and abs(p.range - 1.0) < 0.15
    assert math.atan2(1.5 - p.y, 3.0 - p.x) == pytest.approx(p.yaw)


def test_pose_is_a_new_view():
    # The box was already seen from the robot's side (west); the new pose must be 0.45 m
    # away from that camera position.
    g = room()
    put_box(g, 3.0, 1.5)
    seen_from = (2.0, 1.5)
    p = plan(g, (1.0, 1.5), (3.0, 1.5), viewpoints=[seen_from])
    cam = (p.x + 0.055 * math.cos(p.yaw), p.y + 0.055 * math.sin(p.yaw))
    assert math.hypot(cam[0] - seen_from[0], cam[1] - seen_from[1]) >= 0.45


def test_no_pose_behind_a_wall():
    # The box sits in a closed-off corner: the robot can't reach anywhere that sees it.
    g = room()
    put_box(g, 3.5, 0.5)
    g[:30, 50] = 100                                     # wall x = 2.5, y < 1.5
    g[30, 50:] = 100                                     # wall y = 1.5, x > 2.5
    assert plan(g, (1.0, 2.5), (3.5, 0.5)) is None


def test_unknown_space_blocks_the_view():
    g = room()
    put_box(g, 3.0, 1.5)
    g[:, 45:50] = -1                                     # unknown strip x 2.25-2.5
    g[:, 55:] = np.where(g[:, 55:] == 100, 100, 0)
    p = plan(g, (1.0, 1.5), (3.0, 1.5), cfg=InspectConfig(max_range=1.5))
    assert p is None or p.x > 2.5                        # never from the west, across it


def test_pose_has_room_to_turn():
    # A corridor 0.5 m wide leads past the box: its centre line is only 0.25 m from the
    # walls, enough to drive but tight to turn; the pose is in the open room instead.
    g = room(4.0, 3.0)
    g[:, 40] = 100                                       # wall x = 2.0 ...
    g[25:35, 40] = 0                                     # ... with a 0.5 m door at y 1.25-1.75
    put_box(g, 3.0, 1.5)
    p = plan(g, (1.0, 1.5), (3.0, 1.5))
    assert p is not None
    walls = np.argwhere(g >= 65)
    wx, wy = (walls[:, 1] + 0.5) * RES, (walls[:, 0] + 0.5) * RES
    assert np.min(np.hypot(wx - p.x, wy - p.y)) - RES / 2 >= 0.23 - 1e-9
