"""Tests for sar_exploration.frontiers on hand-drawn maps whose answer is obvious.

Maps are drawn as text, top row = highest y: '#' wall, '.' free, '?' unknown, 'R' the
robot (free). Each character becomes CHAR x CHAR cells at RES, i.e. 0.2 m: a corridor four
characters wide is 0.8 m, like the mazes.
"""
import math

import numpy as np
import pytest

from sar_exploration.frontiers import FrontierConfig, find_frontiers

RES = 0.05
CHAR = 4
STEP = RES * CHAR          # 0.2 m per character


def draw(text, origin=(0.0, 0.0)):
    """(grid, origin, robot_xy) from a text map."""
    rows = [r for r in text.strip("\n").splitlines()]
    width = max(len(r) for r in rows)
    value = {"#": 100, ".": 0, "R": 0, "?": -1, " ": -1}
    small = np.full((len(rows), width), -1, dtype=np.int16)
    robot = None
    for r, line in enumerate(rows):
        i = len(rows) - 1 - r                      # top text row = highest y
        for j, ch in enumerate(line):
            small[i, j] = value[ch]
            if ch == "R":
                robot = (origin[0] + (j + 0.5) * STEP, origin[1] + (i + 0.5) * STEP)
    grid = np.kron(small, np.ones((CHAR, CHAR), dtype=np.int16))
    return grid, origin, robot


def run(text, origin=(0.0, 0.0), **kw):
    grid, origin, robot = draw(text, origin)
    return find_frontiers(grid, RES, origin, robot, **kw), robot


def test_closed_room_has_no_frontier():
    result, _ = run("""
##########
#........#
#...R....#
#........#
#........#
##########
""")
    assert result.frontiers == []
    assert result.best is None                     # mapping complete


def test_open_corridor_end_is_the_goal():
    result, robot = run("""
##############
#.......??????
#.R.....??????
#.......??????
#.......??????
##############
""")
    best = result.best
    assert best is not None and len(result.frontiers) == 1
    assert best.size == pytest.approx(0.8)          # the opening is 4 characters = 0.8 m
    # Goal on the frontier column (x of the last free character), near the opening's middle.
    assert best.goal[0] == pytest.approx(7 * STEP + STEP - RES / 2, abs=RES)
    assert abs(best.goal[1] - 0.6) < 0.25           # middle of the corridor, y in [0.2, 1.0]
    straight = math.hypot(best.goal[0] - robot[0], best.goal[1] - robot[1])
    assert straight <= best.distance < straight * 1.15


def test_nearer_of_two_equal_openings_wins():
    result, robot = run("""
?????######################
?????...R..............????
?????..................????
?????..................????
?????..................????
?????######################
""")
    assert len(result.frontiers) == 2
    best = result.best
    assert best.goal[0] < robot[0]                   # the left opening is nearer
    other = result.frontiers[1]
    assert other.distance > best.distance and other.score < best.score


def test_bigger_opening_wins_at_similar_distance():
    # Robot in the middle; left: 0.8 m opening, right: 0.4 m opening, same distance.
    result, robot = run("""
#########################
???.........R........####
???..................????
???..................????
???..................####
#########################
""")
    best = result.best
    assert best.goal[0] < robot[0]
    assert best.size == pytest.approx(0.8)
    assert result.frontiers[1].size == pytest.approx(0.4)


def test_frontier_behind_a_wall_counts_as_far():
    # A pocket on the right, open to unknown space; straight across a wall from the robot,
    # reachable only by going down round the wall's end and back up.
    result, robot = run("""
##################
#.R.........#....?
#...........#....?
#...........#....?
#...........#....?
#................#
#................#
#................#
#................#
##################
""")
    best = result.best
    straight = math.hypot(best.goal[0] - robot[0], best.goal[1] - robot[1])
    assert best.goal[1] > 1.0                        # in the pocket, beside the wall
    assert best.distance > straight + 0.5            # goes round the wall's end


def test_small_hole_is_ignored():
    result, _ = run("""
##########
#........#
#..R.....#
#.....?..#
#........#
##########
""")
    assert result.frontiers == []                    # a 0.2 m hole isn't an opening


def test_passage_narrower_than_robot_is_unreachable():
    # 0.8 m room, robot fits; a 0.2 m wide passage (its middle cells are 0.075 m from the
    # wall edges, less than the 0.15 m robot radius) into a second room open to unknown space.
    result, _ = run("""
##############
#....###....??
#.R.........??
#....###....??
#....###....??
##############
""")
    assert len(result.frontiers) == 1
    f = result.frontiers[0]
    assert not f.reachable
    assert result.best is None


def test_blacklisted_goal_is_skipped():
    text = """
?????######################
?????...R..............????
?????..................????
?????..................????
?????..................????
?????######################
"""
    first, _ = run(text)
    near = first.best.goal
    second, robot = run(text, blacklist=[near])
    assert second.best is not None
    assert second.best.goal[0] > robot[0]             # now the far (right) opening
    assert any(f.blacklisted for f in second.frontiers)


def test_robot_next_to_a_wall_still_finds_its_way():
    # Robot centre 0.1 m from a wall: inside the 0.2 m no-go band, so the search starts from
    # the nearest passable cell instead of giving up.
    grid, origin, _ = draw("""
##############
#.......??????
#.......??????
#.......??????
#.......??????
##############
""")
    robot = (0.2 + 0.1, 0.6)                          # wall cells end at x = 0.2
    result = find_frontiers(grid, RES, origin, robot)
    assert result.best is not None and result.best.reachable


def test_origin_shift_moves_everything_with_it():
    text = """
##############
#.......??????
#.R.....??????
#.......??????
#.......??????
##############
"""
    a, _ = run(text)
    b, _ = run(text, origin=(-3.15, 2.4))
    # Two cells can be equally near the centroid; rounding may pick the other one.
    assert b.best.goal[0] == pytest.approx(a.best.goal[0] - 3.15, abs=RES + 1e-9)
    assert b.best.goal[1] == pytest.approx(a.best.goal[1] + 2.4, abs=RES + 1e-9)
    assert b.best.distance == pytest.approx(a.best.distance, abs=2 * RES)


def test_cells_seen_once_count_as_free():
    grid, origin, robot = draw("""
##############
#.R.....??????
#.......??????
#.......??????
#.......??????
##############
""")
    grid = grid.copy()
    grid[grid == 0] = 40                             # one laser pass: 50 % -> 40 %
    result = find_frontiers(grid, RES, origin, robot)
    assert result.best is not None                   # the edge of what was just seen


def test_uncertain_cells_are_neither_free_nor_wall():
    grid, origin, robot = draw("""
##############
#.R.....??????
#.......??????
#.......??????
#.......??????
##############
""")
    grid = grid.copy()
    grid[grid == 0] = 55                             # p = 0.55: seen, more wall than free
    result = find_frontiers(grid, RES, origin, robot, FrontierConfig())
    assert result.frontiers == []                    # no free cells: no frontier
