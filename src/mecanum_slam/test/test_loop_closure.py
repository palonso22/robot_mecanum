"""Tests for loop_closure.py and slam.py on synthetic scans with known poses."""
import math

import numpy as np

from mecanum_slam.lidar_odometry import Config
from mecanum_slam.loop_closure import LoopCloser, LoopConfig, correlative_search
from mecanum_slam.se2 import compose, relative, transform_points
from mecanum_slam.slam import Slam, SlamConfig
from test_scan_matching import CORRIDOR, ROOM, points_of, raycast

# 8 m × 6 m with a block in the middle, so the robot can drive a loop around it, plus a few
# asymmetric walls so no two places look the same.
LOOP_WORLD = [((-4, -3), (4, -3)), ((4, -3), (4, 3)), ((4, 3), (-4, 3)), ((-4, 3), (-4, -3)),
              ((-2, -1), (2, -1)), ((2, -1), (2, 1)), ((2, 1), (-2, 1)), ((-2, 1), (-2, -1)),
              ((-4, 0.5), (-3.2, 0.5)), ((1, -3), (1, -2.4)), ((3.3, 1.5), (4, 1.5)),
              ((-1, 3), (-1, 2.2))]


def test_correlative_search_finds_a_far_pose():
    """Estimate 0.5 m and 11° off: too far for plain ICP, found by the search."""
    ref = points_of(raycast(ROOM, (0, 0, 0)))
    true = (0.3, 0.2, 0.1)
    guess = (true[0] + 0.45, true[1] - 0.25, true[2] + 0.2)
    pose, score, ambiguity = correlative_search(points_of(raycast(ROOM, true)), ref, guess,
                                                LoopConfig())
    assert math.hypot(pose[0] - true[0], pose[1] - true[1]) < 0.06
    assert abs(pose[2] - true[2]) < math.radians(1.5)
    assert score > 0.8
    assert ambiguity < 0.9


def test_verify_accepts_a_true_revisit():
    scans = [points_of(raycast(ROOM, (0, 0, 0)))] + [None] * 24
    true = (0.3, 0.2, 0.1)
    scans[24] = points_of(raycast(ROOM, true))
    poses = [(0.0, 0.0, 0.0)] * 24 + [(0.7, -0.1, 0.25)]     # drifted estimate of k = 24
    cfg = LoopConfig(submap_half=0)
    attempt, closure = LoopCloser(cfg).verify(0, 24, poses, scans)
    assert attempt.accepted, attempt.reason
    end = compose(poses[0], closure.z)
    assert math.hypot(end[0] - true[0], end[1] - true[1]) < 0.01
    assert abs(end[2] - true[2]) < math.radians(0.5)


def test_verify_rejects_a_corridor():
    scans = [points_of(raycast(CORRIDOR, (0, 0, 0)))] + [None] * 24
    scans[24] = points_of(raycast(CORRIDOR, (1.0, 0.1, 0.0)))
    poses = [(0.0, 0.0, 0.0)] * 24 + [(1.2, 0.0, 0.0)]
    attempt, closure = LoopCloser(LoopConfig(submap_half=0)).verify(0, 24, poses, scans)
    assert closure is None
    assert not attempt.accepted


def test_verify_rejects_a_different_place():
    scans = [points_of(raycast(ROOM, (0, 0, 0)))] + [None] * 24
    scans[24] = points_of(raycast(LOOP_WORLD, (3.0, 2.0, 0.0)))
    poses = [(0.0, 0.0, 0.0)] * 25
    _, closure = LoopCloser(LoopConfig(submap_half=0)).verify(0, 24, poses, scans)
    assert closure is None


def loop_path(step=0.1):
    """True poses driving once around the central block of LOOP_WORLD and a bit further."""
    corners = [(-3, -2), (3, -2), (3, 2), (-3, 2), (-3, -2), (-1, -2)]
    poses = []
    for (x0, y0), (x1, y1) in zip(corners, corners[1:]):
        n = int(round(math.hypot(x1 - x0, y1 - y0) / step))
        th = math.atan2(y1 - y0, x1 - x0)
        poses += [(x0 + (x1 - x0) * s / n, y0 + (y1 - y0) * s / n, th) for s in range(n)]
    return poses


def run(true_poses, yaw_drift_per_step, config):
    """Feed scans along the path with odometry that turns too much every step."""
    slam = Slam(config, initial_pose=true_poses[0])
    odom, prev = true_poses[0], true_poses[0]
    for true in true_poses:
        d = relative(prev, true)
        odom = compose(odom, (d[0], d[1], d[2] + yaw_drift_per_step))
        prev = true
        slam.update(points_of(raycast(LOOP_WORLD, true)), odom)
    return slam


def end_error(slam, true_poses):
    est = slam.trajectory()
    return max(math.hypot(e[0] - t[0], e[1] - t[1]) for e, t in zip(est[-20:], true_poses[-20:]))


def test_slam_closes_the_loop_on_odometry_only():
    """Weak front end (odometry only, 0.08°/step heading drift, ~1 m off by the time it is back
    at the start): loop closure fixes the end."""
    true = loop_path()
    drift = math.radians(0.08)
    config = SlamConfig(front_end=Config(match_scans=False))
    without = run(true, drift, SlamConfig(front_end=Config(match_scans=False),
                                          loop_closure=False))
    with_lc = run(true, drift, config)
    assert end_error(without, true) > 0.5
    assert len(with_lc.closures) >= 1
    assert end_error(with_lc, true) < 0.1
    # Every accepted closure agrees with the true relative pose of its two keyframes.
    for c in with_lc.closures:
        tj = true[with_lc.keyframe_scans[c.j]]
        tk = true[with_lc.keyframe_scans[c.k]]
        z = relative(tj, tk)
        assert math.hypot(c.z[0] - z[0], c.z[1] - z[1]) < 0.05


def test_scans_points_helper_roundtrip():
    # transform_points/relative consistency used by slam.trajectory()
    a, b = (1.0, 2.0, 0.3), (1.5, 1.0, -0.4)
    pts = np.array([[1.0, 0.0], [0.0, 2.0]])
    np.testing.assert_allclose(transform_points(b, pts),
                               transform_points(a, transform_points(relative(a, b), pts)))
