"""Tests for sar_mission.search on synthetic maps with an obvious answer."""
import math

import numpy as np

from sar_exploration.frontiers import FrontierConfig, find_frontiers
from sar_mission.search import SearchConfig, box_could_hide, search_pose

RES = 0.05
ORIGIN = (0.0, 0.0)


def room(w=4.0, h=3.0):
    g = np.zeros((int(h / RES), int(w / RES)), dtype=np.int16)
    g[0, :] = g[-1, :] = g[:, 0] = g[:, -1] = 100
    return g


def unseen_box(g, x0, y0, x1, y1):
    u = np.zeros(g.shape, dtype=bool)
    u[int(y0 / RES):int(y1 / RES), int(x0 / RES):int(x1 / RES)] = True
    return u


def plan(g, robot, unseen, visited=(), cfg=None):
    r = find_frontiers(g, RES, ORIGIN, robot, FrontierConfig())
    return search_pose(g, RES, ORIGIN, unseen, r.passable, r.distance, visited, cfg)


def test_looks_at_the_unseen_corner():
    g = room()
    u = unseen_box(g, 3.0, 2.0, 3.9, 2.9)                    # top-right corner unseen
    p = plan(g, (0.5, 0.5), u)
    assert p is not None and p.gain > 0.25
    # Facing roughly toward the corner from where it stands.
    to_corner = math.atan2(2.45 - p.y, 3.45 - p.x)
    assert abs(math.atan2(math.sin(p.yaw - to_corner), math.cos(p.yaw - to_corner))) < 0.8
    assert math.hypot(3.45 - p.x, 2.45 - p.y) < 2.2


def test_nothing_unseen_nothing_to_do():
    g = room()
    assert plan(g, (0.5, 0.5), np.zeros(g.shape, dtype=bool)) is None


def test_walls_block_the_view():
    # The unseen corner is behind a wall with no way round: nothing can see it.
    g = room()
    g[:, 55] = 100                                           # wall at x = 2.75, full height
    u = unseen_box(g, 3.0, 2.0, 3.9, 2.9)
    assert plan(g, (0.5, 0.5), u) is None


def test_a_tiny_unseen_patch_is_not_worth_a_trip():
    g = room()
    u = unseen_box(g, 3.0, 2.0, 3.2, 2.2)                    # 0.04 m2
    assert plan(g, (0.5, 0.5), u) is None


def test_visited_poses_are_not_chosen_again():
    g = room()
    u = unseen_box(g, 3.0, 2.0, 3.9, 2.9)
    p = plan(g, (0.5, 0.5), u)
    q = plan(g, (0.5, 0.5), u, visited=[(p.x, p.y)])
    assert q is None or math.hypot(q.x - p.x, q.y - p.y) >= SearchConfig().revisit


def test_a_far_pose_seeing_a_lot_beats_a_near_one_seeing_a_sliver():
    # A sliver of unseen floor next to the robot (worth less than min_gain) and a big unseen
    # area far away: the search goes to the far one instead of giving up.
    g = room(6.0, 3.0)
    u = unseen_box(g, 0.9, 0.3, 1.0, 0.5) | unseen_box(g, 4.5, 0.2, 5.9, 2.8)
    p = plan(g, (0.5, 0.5), u)
    assert p is not None and p.gain >= SearchConfig().min_gain and p.x > 2.5


def test_a_box_can_only_hide_next_to_lidar_blind_spots():
    g = np.full((80, 80), -1, dtype=np.int16)
    g[10:70, 10:70] = 0
    g[10, 10:70] = g[69, 10:70] = g[10:70, 10] = g[10:70, 69] = 100   # a mapped room
    g[30:35, 30:35] = 100
    g[31:34, 31:34] = -1                                  # a mapped box: unknown inside
    assert not box_could_hide(g, RES).any()               # nothing left for the camera
    shadow = g.copy()
    shadow[50:60, 50:62] = -1                             # 0.5 x 0.6 m the LiDAR never saw
    hide = box_could_hide(shadow, RES)
    assert hide[55, 45] and not hide[20, 20]              # next to it, not across the room
    gap = g.copy()
    gap[40, 69] = 0
    gap[40, 70:] = -1                                     # a gap to the outside of the maze
    assert not box_could_hide(gap, RES).any()
    strip = g.copy()
    strip[20:60, 11] = -1                                 # one cell along a wall: map noise
    assert not box_could_hide(strip, RES).any()
