"""Tests for sar_navigation.follower on synthetic LiDAR points with an obvious answer.

Walls are drawn as dense points (what the LiDAR would return, in the robot's frame); the
robot is a 0.32 x 0.22 m rectangle with a 3 cm margin.
"""
import math

import numpy as np
import pytest

from sar_navigation.follower import (FollowerConfig, back_off_direction, carrot_point,
                                     find_gap, follow, footprint_clearance,
                                     trajectory_clearance)

CFG = FollowerConfig()


def wall(x0, y0, x1, y1, step=0.01):
    n = max(2, int(math.hypot(x1 - x0, y1 - y0) / step))
    return np.stack([np.linspace(x0, x1, n), np.linspace(y0, y1, n)], 1)


def seen_from(pts, pose):
    """World-frame points as the LiDAR of a robot at `pose` sees them (robot frame)."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    d = np.asarray(pts) - np.asarray(pose[:2])
    return np.stack([c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]], 1)


def straight_path(x0=0.0, x1=3.0, y=0.0):
    xs = np.arange(x0, x1 + 1e-9, 0.05)
    return np.stack([xs, np.full_like(xs, y)], 1)


def test_carrot_is_lookahead_along_the_path():
    p, heading, left = carrot_point(straight_path(), 0, 0.4)
    assert p == pytest.approx((0.4, 0.0), abs=1e-6)
    assert heading == pytest.approx(0.0)
    assert left == pytest.approx(3.0)


def test_carrot_stops_at_the_goal():
    p, _, left = carrot_point(straight_path(0, 0.2), 0, 0.4)
    assert p == pytest.approx((0.2, 0.0))
    assert left == pytest.approx(0.2)


def test_open_space_drives_straight_at_full_speed():
    cmd, _ = follow(straight_path(), (0.0, 0.0, 0.0), np.empty((0, 2)))
    assert not cmd.blocked
    assert cmd.vx == pytest.approx(CFG.max_speed) and cmd.vy == pytest.approx(0.0)
    assert cmd.wz == pytest.approx(0.0)


def test_path_to_the_side_slides_without_turning_first():
    # Path straight to the robot's left, robot facing +x: it moves left at once (sideways)
    # and turns toward the path's direction at the same time, instead of turning first.
    path = np.stack([np.zeros(40), np.arange(0, 2, 0.05)], 1)
    cmd, _ = follow(path, (0.0, 0.0, 0.0), np.empty((0, 2)))
    assert cmd.vy > 0.2 and abs(cmd.vx) < 0.02
    assert cmd.wz > 0


def test_aligned_in_slot_moves_along_it_and_does_not_turn():
    # Slot 0.33 m wide along x, robot aligned with it; the path then bends to +y beyond the
    # slot. Inside the slot any turn hits a wall: the follower keeps going straight.
    slot = np.concatenate([wall(-1, 0.165, 1, 0.165), wall(-1, -0.165, 1, -0.165)])
    path = np.concatenate([straight_path(0, 0.3), np.stack([np.full(30, 0.3),
                                                            np.arange(0.05, 1.55, 0.05)], 1)])
    cmd, _ = follow(path, (0.0, 0.0, 0.0), slot)
    assert not cmd.blocked
    assert abs(cmd.wz) < 1e-9                                   # no turning in the slot
    # Keeps the margin to both walls all along the projected motion.
    assert footprint_clearance(slot, CFG) > CFG.margin
    assert trajectory_clearance(slot[np.hypot(*slot.T) < 1], cmd.vx, cmd.vy, cmd.wz, CFG) \
        >= CFG.margin


def test_squeezed_closer_than_the_margin_only_moves_that_do_not_get_closer():
    # Slot 0.25 m wide: 1.5 cm each side, less than the 3 cm margin. Straight along the slot
    # keeps the clearance; anything turning or sliding toward a wall would reduce it.
    slot = np.concatenate([wall(-1, 0.125, 1, 0.125), wall(-1, -0.125, 1, -0.125)])
    cmd, _ = follow(straight_path(), (0.0, 0.0, 0.0), slot)
    assert not cmd.blocked and cmd.vx > 0 and abs(cmd.vy) < 1e-9 and cmd.wz == 0.0


def test_wall_ahead_blocks():
    pts = np.concatenate([wall(0.20, -1, 0.20, 1),                     # 4 cm ahead
                          wall(-1, 0.14, 0.2, 0.14), wall(-1, -0.14, 0.2, -0.14)])
    cmd, _ = follow(straight_path(), (0.0, 0.0, 0.0), pts)
    assert cmd.blocked


def test_obstacle_ahead_is_passed_sideways():
    # A box 0.25 m wide right on the path 0.45 m ahead, open space beside it: the wish
    # (straight on) fails within the horizon only at full speed; the follower slows or
    # slides, never drives into it.
    box = np.concatenate([wall(0.45, -0.125, 0.45, 0.125), wall(0.45, 0.125, 0.7, 0.125),
                          wall(0.45, -0.125, 0.7, -0.125)])
    cmd, _ = follow(straight_path(), (0.0, 0.0, 0.0), box)
    assert not cmd.blocked
    assert trajectory_clearance(box, cmd.vx, cmd.vy, cmd.wz, CFG) >= CFG.margin


def test_slows_down_near_the_goal():
    cmd, _ = follow(straight_path(0, 0.1), (0.0, 0.0, 0.0), np.empty((0, 2)))
    assert CFG.min_speed <= math.hypot(cmd.vx, cmd.vy) < CFG.max_speed


def test_back_off_goes_away_from_the_wall():
    pts = wall(0.18, -1, 0.18, 1)                                   # wall just ahead
    a = back_off_direction(pts)
    assert a is not None and math.cos(a) < -0.5                     # backwards


def test_progress_index_only_moves_forward():
    # A U-shaped path: the robot on the first leg must not snap to the second leg nearby.
    leg1 = straight_path(0, 1.0, 0.0)
    leg2 = straight_path(0, 1.0, 0.3)[::-1]
    path = np.concatenate([leg1, np.array([[1.0, 0.15]]), leg2])
    _, idx = follow(path, (0.2, 0.0, 0.0), np.empty((0, 2)), start_index=0)
    assert idx < len(leg1)


def gap(width, x0=0.25, x1=0.9):
    """Two walls along x from x0 to x1, `width` apart, centred on y = 0."""
    return np.concatenate([wall(x0, width / 2, x1, width / 2),
                           wall(x0, -width / 2, x1, -width / 2)])


def test_drives_into_a_box_to_wall_gap_when_lined_up():
    # The 0.275 m gap between a box and a wall leaves 2.75 cm a side: just over the 2 cm.
    cmd, _ = follow(straight_path(), (0.0, 0.0, 0.0), gap(0.275))
    assert not cmd.blocked and cmd.vx > 0 and abs(cmd.wz) < 1e-9


def test_lines_up_before_entering_a_gap_at_an_angle():
    # Robot 15 degrees off the gap's direction, its front 6 cm short of the gap: driving in
    # at that angle would put its corners into the walls; turning to line up is safe.
    pose = (0.0, 0.0, math.radians(15))
    cmd, _ = follow(straight_path(), pose, seen_from(gap(0.30, x0=0.22), pose))
    assert not cmd.blocked
    assert cmd.reason in ("line up",) or abs(cmd.wz) > 0      # it turns toward the path
    assert cmd.wz < 0                                           # clockwise, back to 0 deg


def test_turns_to_face_the_gap_before_reaching_it():
    # Path goes 0.3 m ahead then turns left into a gap; the heading already turns toward the
    # gap's direction (face_lookahead 0.8 m) while the robot is still in the open.
    path = np.concatenate([straight_path(0, 0.3), np.stack([np.full(20, 0.3),
                                                            np.arange(0.05, 1.05, 0.05)], 1)])
    cmd, _ = follow(path, (0.0, 0.0, 0.0), np.empty((0, 2)))
    # Turning toward it as fast as allowed at this speed (max_turn_speed: 0.5 rad/s at 0.5 m/s;
    # it was > 0.5 before that cap).
    assert cmd.wz >= CFG.max_turn_speed / math.hypot(cmd.vx, cmd.vy) - 1e-9


def test_lines_up_first_when_heading_into_a_tight_spot_at_an_angle():
    # 40 degrees off, a 0.30 m gap 0.1 m ahead: line up on the spot before going on.
    pose = (0.0, 0.0, math.radians(40))
    cmd, _ = follow(straight_path(), pose, seen_from(gap(0.30, x0=0.26), pose))
    assert cmd.reason in ("line up", "gap: line up at the entry") and cmd.wz < 0
    assert cmd.vx == 0.0 and cmd.vy == 0.0



def box_and_tip(gap_w=0.30, at=0.6):
    """A box corner and a wall tip facing each other across the path at x = `at`, gap_w
    apart, like the box-to-wall-tip gaps in the victim worlds."""
    half = gap_w / 2
    box = np.concatenate([wall(at - 0.125, half, at + 0.125, half),
                          wall(at - 0.125, half, at - 0.125, half + 0.25)])
    tip = np.concatenate([wall(at - 0.01, -half, at - 0.01, -half - 0.8),
                          wall(at + 0.01, -half, at + 0.01, -half - 0.8)])
    return np.concatenate([box, tip])


@pytest.mark.parametrize("width", [0.275, 0.33])
def test_gap_is_measured_from_the_scan(width):
    pts = gap(width, x0=0.5, x1=0.9)
    g = find_gap(straight_path(), 0, (0.0, 0.0, 0.0), pts, CFG)
    assert g is not None
    assert g.width == pytest.approx(width, abs=0.015)
    assert g.center[1] == pytest.approx(0.0, abs=0.01)
    assert g.axis == pytest.approx(0.0, abs=0.05)


def test_wide_corridor_is_not_a_gap():
    assert find_gap(straight_path(), 0, (0.0, 0.0, 0.0), gap(0.8, x0=0.3), CFG) is None


def test_gap_off_the_path_centre_is_found_where_it_really_is():
    # The planned path runs 4 cm left of the gap's real centre (SLAM walls are thicker on
    # one side): the gap's centre comes from the scan, not from the path.
    pts = gap(0.30, x0=0.5, x1=0.9) + np.array([0.0, -0.04])
    g = find_gap(straight_path(), 0, (0.0, 0.0, 0.0), pts, CFG)
    assert g.center[1] == pytest.approx(-0.04, abs=0.01)


def test_box_corner_and_wall_tip_gap():
    g = find_gap(straight_path(), 0, (0.0, 0.0, 0.0), box_and_tip(0.30), CFG)
    assert g is not None and g.width == pytest.approx(0.30, abs=0.02)


def test_approaching_a_gap_at_an_angle_heads_for_the_entry_and_turns():
    # 0.30 m gap 0.8 m ahead, robot 40 degrees off: it heads for the entry point before the
    # gap and turns toward the gap's axis on the way, rather than entering diagonally.
    pose = (0.0, 0.0, math.radians(40))
    cmd, _ = follow(straight_path(), pose, seen_from(gap(0.30, x0=0.7, x1=1.1), pose))
    assert cmd.gap is not None and cmd.reason == "gap: approach"
    assert cmd.wz < 0


def test_passing_a_gap_keeps_to_its_centre_line():
    # Lined up, inside a 0.30 m gap but 3 cm left of its centre: forward along the axis and
    # sideways to the right, back toward the centre line, no turning.
    pose = (0.0, 0.03, 0.0)
    cmd, _ = follow(straight_path(y=0.0), pose, seen_from(gap(0.30, x0=-0.3, x1=0.5), pose))
    assert cmd.reason.startswith("gap: pass")
    assert cmd.vx > 0 and cmd.vy < 0 and abs(cmd.wz) < 0.05


def test_slows_down_near_a_wall():
    # 4 cm from a wall on the left: turning and speed are capped (scan latency).
    pts = wall(-1, 0.15, 1, 0.15)
    path = np.stack([np.arange(0, 2, 0.05), np.zeros(40)], 1)
    cmd, _ = follow(path, (0.0, 0.0, 0.0), pts)
    assert math.hypot(cmd.vx, cmd.vy) <= CFG.near_max_speed + 1e-9
    assert abs(cmd.wz) <= CFG.near_max_turn + 1e-9


def test_slides_along_a_wall_corner_instead_of_blocking():
    # Recorded live (maze_2): stopped 2-3 cm from a wall corner, every move toward the carrot
    # coming closer than the margin. A translation fanned out from the carrot direction
    # (sliding along the wall) keeps it and gets on.
    pts = np.concatenate([wall(-0.5, 0.135, 0.3, 0.135),           # wall 2.5 cm to the left
                          wall(0.3, 0.135, 0.3, 0.6)])              # ... turning away ahead
    path = np.array([[0.0, 0.0], [0.15, 0.08], [0.3, 0.16], [0.45, 0.24], [0.6, 0.32]])
    cmd, _ = follow(path, (0.0, 0.0, 0.0), pts)
    assert not cmd.blocked


def test_no_room_to_turn_means_no_turning():
    # Walls 3 cm from both sides: the corners would hit them turning; the wish wants to turn
    # (path heading 30 deg off) but the command only translates.
    pts = np.concatenate([wall(-1, 0.14, 1, 0.14), wall(-1, -0.14, 1, -0.14)])
    path = np.array([[0.0, 0.0], [0.4, 0.0], [0.8, 0.23], [1.2, 0.46]])
    cmd, _ = follow(path, (0.0, 0.0, 0.0), pts)
    assert not cmd.blocked and cmd.wz == 0.0


def test_tight_heading_uses_the_axis_backwards():
    # The path runs backwards (behind the robot) in a tight passage: the robot drives
    # backwards along it instead of turning round 180 deg.
    pts = np.concatenate([wall(-1, 0.17, 1, 0.17), wall(-1, -0.17, 1, -0.17)])
    path = np.array([[0.0, 0.0], [-0.3, 0.0], [-0.6, 0.0], [-0.9, 0.0]])
    cmd, _ = follow(path, (0.0, 0.0, 0.0), pts)
    assert not cmd.blocked and cmd.vx < 0 and abs(cmd.wz) < 0.05


def test_full_speed_in_the_open_capped_near_walls():
    path = np.array([[0.0, 0.0], [1.0, 0.0], [2.0, 0.0], [3.0, 0.0]])
    cmd, _ = follow(path, (0.0, 0.0, 0.0), np.array([[5.0, 5.0]]))
    assert math.hypot(cmd.vx, cmd.vy) == pytest.approx(0.5, abs=0.01)
    # Walls 0.25 m to each side: room to turn, but under tight_turn_room.
    pts = np.concatenate([wall(-1, 0.25, 3, 0.25), wall(-1, -0.25, 3, -0.25)])
    cmd, _ = follow(path, (0.0, 0.0, 0.0), pts)
    assert not cmd.blocked and math.hypot(cmd.vx, cmd.vy) <= 0.25 + 1e-9


def test_lined_up_at_the_entry_passes_even_if_the_path_bends_after_the_gap():
    # Recorded on maze_1: lined up with a gap at its entry point while the path, past the
    # gap, bends away. Gap mode used to hand back there; the normal candidates turned toward
    # the bend, gap mode turned back, for 30 s. Lined up means pass.
    path = np.array([[0.0, 0.0], [0.35, 0.0], [0.6, 0.0], [0.8, -0.2], [1.0, -0.5],
                     [1.1, -0.9]])
    pose = (0.0, 0.0, 0.0)
    cmd, _ = follow(path, pose, seen_from(gap(0.32, x0=0.3, x1=0.4), pose))
    assert cmd.reason.startswith("gap: pass") and cmd.vx > 0 and abs(cmd.wz) < 0.05


def test_needed_clearance_grows_with_speed_above_the_near_wall_speed():
    from sar_navigation.follower import needed
    far = 1.0                                               # nothing near: plain rule
    assert needed(far, 0.10, 0.0, CFG) == pytest.approx(CFG.margin)
    assert needed(far, 0.15, 0.0, CFG) == pytest.approx(CFG.margin)
    assert needed(far, 0.5, 0.0, CFG) == pytest.approx(CFG.margin + 0.1 * 0.35)
    # Already closer than needed (squeezed through a gap): don't get closer.
    assert needed(0.015, 0.1, 0.0, CFG) == pytest.approx(0.013)


def test_path_end_decision():
    from sar_navigation.follower import path_end_decision as d
    # Not at the end of the path, or already at the goal: nothing to decide (follow on).
    assert d(to_goal=0.5, to_end=0.3, has_heading=False, waited=0.0) is None
    assert d(to_goal=0.1, to_end=0.02, has_heading=False, waited=0.0) is None
    # A frontier goal (no heading) 15 cm away, the robot 6 cm from an end it can't reach in a
    # tight corner: reached at once, no waiting while the follower dithers.
    assert d(to_goal=0.15 + 1e-3, to_end=0.06, has_heading=False, waited=0.0) == "succeed"
    # ... but not when the path ends far from it.
    assert d(to_goal=0.4, to_end=0.02, has_heading=False, waited=0.0) == "wait"
    assert d(to_goal=0.4, to_end=0.02, has_heading=False, waited=2.0) == "abort"
    # A goal with a heading (an inspection pose) is never "near enough": wait, then abort.
    assert d(to_goal=0.2, to_end=0.02, has_heading=True, waited=1.0) == "wait"
    assert d(to_goal=0.2, to_end=0.02, has_heading=True, waited=2.0) == "abort"


def test_braking_takes_room():
    """At 0.45 m/s with a wall 8 cm in front, stopping is not safe: at 1 m/s^2 the robot
    needs ~10 cm. Checked as an instant change (no velocity given), it was."""
    from sar_navigation.follower import is_safe
    pts = wall(CFG.length / 2 + 0.08, -0.5, CFG.length / 2 + 0.08, 0.5)
    assert trajectory_clearance(pts, 0.0, 0.0, 0.0, CFG) == pytest.approx(0.08, abs=0.005)
    assert trajectory_clearance(pts, 0.0, 0.0, 0.0, CFG, velocity=(0.45, 0.0, 0.0)) < 0.005
    assert is_safe(pts, 0.0, 0.0, 0.0, CFG)
    assert not is_safe(pts, 0.0, 0.0, 0.0, CFG, velocity=(0.45, 0.0, 0.0))
    # Standing still, the same stop is fine; and 20 cm is enough room to brake from 0.45.
    assert is_safe(pts, 0.0, 0.0, 0.0, CFG, velocity=(0.0, 0.0, 0.0))
    far = wall(CFG.length / 2 + 0.20, -0.5, CFG.length / 2 + 0.20, 0.5)
    assert is_safe(far, 0.0, 0.0, 0.0, CFG, velocity=(0.45, 0.0, 0.0))


def test_a_command_must_leave_room_to_brake():
    """Driving at 0.5 m/s toward a wall 0.6 m ahead: holding full speed for the horizon
    (0.3 m) passes an instant check, but then ~12 cm of braking won't fit. With the velocity
    known the follower slows down instead (and never chooses a command it can't stop from)."""
    pts = wall(CFG.length / 2 + 0.45, -1.0, CFG.length / 2 + 0.45, 1.0)
    path = straight_path(0.0, 3.0)
    fast, _ = follow(path, (0.0, 0.0, 0.0), pts, CFG)
    assert fast.vx == pytest.approx(CFG.max_speed, abs=1e-6)
    v0 = (0.5, 0.0, 0.0)
    cmd, _ = follow(path, (0.0, 0.0, 0.0), pts, CFG, velocity=v0)
    assert not cmd.blocked and cmd.vx < CFG.max_speed - 1e-6
    assert trajectory_clearance(pts, cmd.vx, cmd.vy, cmd.wz, CFG, v0) >= CFG.margin


def test_turning_is_capped_while_translating_fast():
    """Path straight ahead, robot 60 deg off it, open space: at full speed it turns at most
    max_turn_speed / speed (0.5 rad/s), not max_turn."""
    path = straight_path(0.0, 3.0)
    cmd, _ = follow(path, (0.0, 0.0, -1.05), np.empty((0, 2)), CFG)
    v = math.hypot(cmd.vx, cmd.vy)
    assert v == pytest.approx(CFG.max_speed, abs=1e-6)
    assert abs(cmd.wz) <= CFG.max_turn_speed / v + 1e-9
    assert cmd.wz > 0.3                                     # still turning toward the path


def test_axis_side_has_hysteresis_near_walls():
    """In a 0.5 m corridor (tight: no room for a free turn), the robot at 95 deg to the path:
    without memory it lines up backwards (the nearer side of the axis); with memory, coming
    from facing forward, it keeps facing forward until the error passes 90 + 20 deg."""
    pts = np.vstack([wall(-1.0, 0.25, 3.0, 0.25), wall(-1.0, -0.25, 3.0, -0.25)])
    path = straight_path(-1.0, 3.0)
    pose = (0.0, 0.0, -math.radians(95))
    local = seen_from(pts, pose)
    plain, _ = follow(path, pose, local, CFG)
    memory = {"backwards": False}
    kept, _ = follow(path, pose, local, CFG, memory=memory)
    assert memory["backwards"] is False
    assert np.sign(kept.wz) != np.sign(plain.wz) or kept.wz == 0.0 or plain.wz == 0.0
    pose2 = (0.0, 0.0, -math.radians(115))
    follow(path, pose2, seen_from(pts, pose2), CFG, memory=memory)
    assert memory["backwards"] is True
    pose3 = (0.0, 0.0, -math.radians(80))                  # back under 90: stays backwards
    follow(path, pose3, seen_from(pts, pose3), CFG, memory=memory)
    assert memory["backwards"] is True
