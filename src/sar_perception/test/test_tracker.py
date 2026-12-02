"""Tests for sar_perception.tracker: synthetic detections with an obvious answer."""
import numpy as np
import pytest

from sar_perception.tracker import Tracker, TrackerConfig, near_occupied

RES = 0.05


def grid_with_box(x, y, half=0.125, size=6.0):
    """A map with one occupied square (a box) centred at (x, y), origin at (-3, -3)."""
    n = int(size / RES)
    data = np.zeros((n, n), dtype=np.int16)
    origin = (-size / 2, -size / 2)
    i0, i1 = int((y - half - origin[1]) / RES), int((y + half - origin[1]) / RES)
    j0, j1 = int((x - half - origin[0]) / RES), int((x + half - origin[0]) / RES)
    data[i0:i1 + 1, j0:j1 + 1] = 100
    return data, RES, origin


def feed(tracker, xy, camera, n, grid=None, t0=0.0, noise=0.0, seed=0):
    rng = np.random.default_rng(seed)
    out = []
    for k in range(n):
        p = (xy[0] + rng.normal(0, noise), xy[1] + rng.normal(0, noise)) if noise else xy
        out.append(tracker.add(t0 + k * 0.1, p, camera, grid))
    return out


def test_near_occupied():
    g = grid_with_box(1.0, 0.0)
    assert near_occupied(g, (1.0, 0.0), 0.2)
    assert near_occupied(g, (1.3, 0.0), 0.2)           # 0.175 m from the box's edge
    assert not near_occupied(g, (1.6, 0.0), 0.2)
    assert not near_occupied(g, (10.0, 10.0), 0.2)     # outside the grid


def test_one_viewpoint_stays_a_candidate():
    tr = Tracker()
    feed(tr, (1.0, 0.0), (0.2, 0.0), 30)
    assert len(tr.candidates) == 1 and tr.victims == []


def test_two_viewpoints_confirm():
    tr = Tracker()
    feed(tr, (1.0, 0.0), (0.2, 0.0), 3)
    results = feed(tr, (1.0, 0.0), (0.2, 0.5), 3, t0=5.0)
    assert [w for _, w in results][-2] == "confirmed"   # 5th detection, 2nd viewpoint
    v = tr.victims
    assert len(v) == 1 and v[0].position == pytest.approx((1.0, 0.0))


def test_viewpoints_closer_than_the_spacing_count_once():
    tr = Tracker()
    feed(tr, (1.0, 0.0), (0.2, 0.0), 5)
    feed(tr, (1.0, 0.0), (0.2, 0.2), 5)                 # only 0.2 m apart
    assert tr.victims == []


def test_floating_candidate_is_not_confirmed():
    # Red detections where the map has nothing solid: a candidate, never a victim.
    g = grid_with_box(1.0, 0.0)
    tr = Tracker()
    feed(tr, (1.0, 1.5), (0.0, 0.0), 5, grid=g)
    feed(tr, (1.0, 1.5), (0.0, 0.6), 5, grid=g, t0=5.0)
    (c,) = tr.candidates
    assert not c.confirmed and c.in_map is False and tr.floating == [c]


def test_box_drawn_into_the_map_later_confirms_the_candidate():
    # Live, a box glimpsed for the first time is often not in the map yet: the candidate
    # waits, and the map update that draws the box confirms it.
    empty = grid_with_box(5.0, 5.0)                    # box far away: nothing at (1, 0)
    tr = Tracker()
    feed(tr, (1.0, 0.0), (0.0, 0.0), 3, grid=empty)
    feed(tr, (1.0, 0.0), (0.0, 0.6), 3, grid=empty, t0=5.0)
    assert tr.victims == []
    done = tr.update_map(grid_with_box(1.0, 0.0))
    assert len(done) == 1 and tr.victims == done


def test_two_boxes_two_candidates():
    tr = Tracker()
    feed(tr, (1.0, 0.0), (0.0, 0.0), 5)
    feed(tr, (1.0, 1.0), (0.0, 0.0), 5)
    assert len(tr.candidates) == 2


def test_position_is_robust_to_an_outlier():
    tr = Tracker()
    feed(tr, (1.0, 0.0), (0.0, 0.0), 6, noise=0.01)
    tr.add(9.0, (1.3, 0.0), (0.0, 0.5))                 # one bad detection, 0.3 m off
    (c,) = tr.candidates
    assert c.position[0] == pytest.approx(1.0, abs=0.03)


def test_scattered_detections_are_not_confirmed():
    # Detections all over a 0.35 m disc, from two viewpoints: too spread to be one box.
    tr = Tracker(TrackerConfig(assoc_radius=0.5))
    rng = np.random.default_rng(1)
    for k in range(20):
        a, r = rng.uniform(0, 2 * np.pi), rng.uniform(0.2, 0.35)
        tr.add(k, (1.0 + r * np.cos(a), r * np.sin(a)), (0.0, 0.5 * (k % 2)))
    assert all(not c.confirmed for c in tr.candidates)


def test_candidates_from_two_sides_merge():
    # The same box seen first from one side and later from another; the first detections
    # sit 0.4 m from the later ones (beyond assoc_radius), then detections in between
    # bring the two candidates close: they become one.
    tr = Tracker()
    feed(tr, (1.0, 0.0), (0.0, 0.0), 3)
    feed(tr, (1.4, 0.0), (2.0, 0.0), 3, t0=5.0)
    assert len(tr.candidates) == 2
    feed(tr, (1.2, 0.0), (1.0, 1.0), 6, t0=9.0)
    assert len(tr.candidates) == 1 and tr.candidates[0].confirmed


def test_max_points_keeps_the_latest():
    tr = Tracker(TrackerConfig(max_points=10))
    feed(tr, (1.0, 0.0), (0.0, 0.0), 30)
    (c,) = tr.candidates
    assert len(c.points) == 10 and len(c.stamps) == 10 and c.stamps[0] == pytest.approx(2.0)


def test_victims_move_with_the_keyframes_they_were_seen_from():
    # A box at (2, 0) seen before a loop closure from keyframe 1 at (1, 0). The closure moves
    # keyframe 1 by 0.1 m and turns it 5 deg: the victim, its detections and its viewpoints
    # move rigidly with it. Keyframe 0 (no detections) stays put.
    t = Tracker()
    t.keyframes = [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0)]
    feed(t, (2.0, 0.0), (1.0, 0.0), 3)
    feed(t, (2.0, 0.0), (1.0, 0.5), 3, t0=1.0)
    (v,) = t.victims
    a = np.radians(5)
    t.move_keyframes([(0.0, 0.0, 0.0), (1.1, 0.0, a)])
    assert v.position == pytest.approx((1.1 + np.cos(a), np.sin(a)), abs=1e-9)
    assert v.viewpoints[1] == pytest.approx((1.1 - 0.5 * np.sin(a), 0.5 * np.cos(a)), abs=1e-9)


def test_a_loop_closure_merges_two_candidates_of_one_box():
    # Drift: the same box placed 0.5 m apart before and after a long loop (keyframes 0 and 1).
    # The closure moves keyframe 1 back by 0.5 m: one candidate, with both sets of detections.
    t = Tracker()
    t.keyframes = [(0.0, 0.0, 0.0)]
    feed(t, (1.0, 0.0), (0.0, 0.0), 3)
    t.keyframes = [(0.0, 0.0, 0.0), (0.5, 1.0, 0.0)]
    feed(t, (1.5, 0.0), (0.5, 0.5), 3, t0=1.0)
    assert len(t.candidates) == 2
    moved, done = t.move_keyframes([(0.0, 0.0, 0.0), (0.0, 1.0, 0.0)])
    assert moved == pytest.approx(0.5)
    (c,) = t.candidates
    assert done == [c]
    assert len(c.points) == 6 and c.position == pytest.approx((1.0, 0.0))
    assert len(c.viewpoints) == 2 and c.confirmed


def test_without_keyframes_nothing_is_anchored():
    t = Tracker()
    feed(t, (1.0, 0.0), (0.0, 0.0), 3)
    assert t.candidates[0].anchors == [None] * 3
    t.move_keyframes([(0.5, 0.0, 0.0)])                   # keyframes arriving late: no-op
    assert t.candidates[0].position == pytest.approx((1.0, 0.0))
