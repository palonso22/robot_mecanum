"""Tests for sar_perception.lidar_boxes on synthetic scans (ray-cast against segments)."""
import math

import numpy as np
import pytest

from sar_perception.lidar_boxes import BoxConfig, find_boxes

N = 720
ANGLES = np.linspace(-math.pi, math.pi, N, endpoint=False)


def raycast(segments, max_range=8.0):
    """Ranges of a scan from the origin against line segments ((x1, y1), (x2, y2))."""
    ranges = np.full(N, np.inf)
    d = np.stack([np.cos(ANGLES), np.sin(ANGLES)], 1)
    for (x1, y1), (x2, y2) in segments:
        e = np.array([x2 - x1, y2 - y1])
        den = d[:, 0] * (-e[1]) - d[:, 1] * (-e[0])
        with np.errstate(divide="ignore", invalid="ignore"):
            t = (x1 * (-e[1]) - y1 * (-e[0])) / den          # along the ray
            s = (d[:, 0] * y1 - d[:, 1] * x1) / den          # along the segment
        hit = (np.abs(den) > 1e-12) & (t > 0) & (s >= 0) & (s <= 1)
        ranges = np.where(hit & (t < ranges), t, ranges)
    ranges[ranges > max_range] = np.inf
    return ranges


def box(cx, cy, half=0.125, yaw=0.0):
    c, s = math.cos(yaw), math.sin(yaw)
    corners = [(cx + c * x - s * y, cy + s * x + c * y)
               for x, y in ((half, half), (-half, half), (-half, -half), (half, -half))]
    return [(corners[i], corners[(i + 1) % 4]) for i in range(4)]


def corridor(width=0.8, length=6.0):
    """Two long walls along x, `width` apart, centred on the sensor."""
    h = width / 2
    return [((-1.0, h), (length, h)), ((-1.0, -h), (length, -h))]


def run(segments, **kw):
    return find_boxes(raycast(segments), ANGLES, 0.05, 8.0, BoxConfig(**kw))


def test_walls_alone_are_not_boxes():
    assert run(corridor()) == []


def test_box_seen_face_on():
    boxes = run(corridor() + box(1.5, 0.0))
    assert len(boxes) == 1 and boxes[0].kind == "face"
    assert boxes[0].center == pytest.approx((1.5, 0.0), abs=0.02)


def test_box_seen_on_a_corner():
    boxes = run(corridor(1.2) + box(1.2, 0.0, yaw=math.radians(45)))
    assert len(boxes) == 1 and boxes[0].kind == "corner"
    assert boxes[0].center == pytest.approx((1.2, 0.0), abs=0.03)


def test_box_off_to_the_side_shows_two_faces():
    boxes = run(corridor(1.2) + box(1.0, 0.35))
    assert len(boxes) == 1
    assert boxes[0].center == pytest.approx((1.0, 0.35), abs=0.03)


def test_wall_tip_end_on_is_not_a_box():
    # A 2 cm thick wall ending 1 m ahead, seen end-on, in an open area.
    tip = [((1.0, -0.01), (3.0, -0.01)), ((1.0, 0.01), (3.0, 0.01)), ((1.0, -0.01), (1.0, 0.01))]
    boxes = run(tip + [((-1, 2), (5, 2)), ((-1, -2), (5, -2))])
    assert all(b.center[0] > 2.9 for b in boxes)                # nothing at the tip


def test_wall_segment_cut_by_a_nearer_object_is_not_a_box():
    # A short stretch of far wall visible between two nearer pillars: its ends are hidden
    # by nearer things, not standing in front: not a foreground object.
    far = [((3.0, -2.0), (3.0, 2.0))]
    pillars = box(1.5, 0.35, half=0.05) + box(1.5, -0.35, half=0.05)
    boxes = run(far + pillars)
    assert all(abs(b.center[0] - 3.0) > 0.3 for b in boxes)


def test_long_wall_piece_is_not_a_box():
    # A free-standing 0.6 m wall segment: too long for a box.
    assert run([((1.0, -0.3), (1.0, 0.3)), ((1.02, -0.3), (1.02, 0.3))]) == []


def test_two_boxes():
    boxes = run(corridor(1.6) + box(1.2, 0.4) + box(2.2, -0.4))
    assert sorted(round(b.center[0], 1) for b in boxes) == [1.2, 2.2]


def test_box_beside_a_wall():
    # A box 10 cm from a wall ending level with its face: past that end the scan hits the
    # wall's end at about the same range. Its other end stands out: still a box.
    wall = [((1.375, 0.235), (4.0, 0.235))]
    boxes = run(wall + box(1.5, 0.0) + [((3.0, -2.0), (3.0, 2.0))])
    assert len(boxes) == 1 and boxes[0].kind == "face"
    assert boxes[0].center == pytest.approx((1.5, 0.0), abs=0.02)


def test_box_partly_hidden_behind_a_wall_edge():
    # A wall from the left ends at y = 0.05, 0.6 m ahead; the box behind it, centred on the
    # axis 1.5 m ahead, shows only part of its face. The centre comes from the visible edge.
    wall = [((0.6, 0.05), (0.6, 2.0)), ((0.62, 0.05), (0.62, 2.0))]
    boxes = run(wall + box(1.5, 0.0) + [((3.0, -2.0), (3.0, 2.0))])
    (b,) = [b for b in boxes if b.center[0] > 1.0]
    assert b.kind == "partial"
    assert b.center == pytest.approx((1.5, 0.0), abs=0.03)


def cylinder(cx, cy, r=0.12, n=48):
    pts = [(cx + r * math.cos(2 * math.pi * k / n), cy + r * math.sin(2 * math.pi * k / n))
           for k in range(n)]
    return [(pts[k], pts[(k + 1) % n]) for k in range(n)]


def test_a_cylinder_is_not_a_box():
    # Generated mazes: a red cylinder 0.24 m wide was confirmed as a victim. At some ranges
    # its arc passes as an L within the 2 cm line tolerance (more often with real LiDAR
    # noise); the round test rejects it there, and a box corner at the same place still
    # counts.
    scene = corridor(1.2)
    places = [(d, y) for d in (1.0, 1.3, 1.5, 1.8, 2.2, 2.6) for y in (-0.15, 0.0, 0.1)]
    passed = [q for q in places if run(scene + cylinder(*q), round_max_rms=0.0)]
    assert len(passed) >= 3                                # the bug: a box without the test
    assert all(run(scene + cylinder(*q)) == [] for q in places)
    for q in passed:
        boxes = run(scene + box(*q, yaw=math.radians(35)))
        assert len(boxes) == 1, q
