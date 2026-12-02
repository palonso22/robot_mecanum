"""Tests for icp.py and lidar_odometry.py on synthetic scans with known poses."""
import math

import numpy as np
import pytest

from mecanum_slam.icp import Reference, icp, neighbours_for
from mecanum_slam.lidar_odometry import Config, LidarOdometry
from mecanum_slam.se2 import compose, inverse, relative, transform_points

ANGLES = np.linspace(-math.pi, math.pi, 720, endpoint=False)

# A 6 m × 4 m room with two interior walls, so no direction is unconstrained.
ROOM = [((-3, -2), (3, -2)), ((3, -2), (3, 2)), ((3, 2), (-3, 2)), ((-3, 2), (-3, -2)),
        ((-1, -2), (-1, 0)), ((1, 2), (1, 0.5))]
# A long corridor: walls only along x. Nothing tells where you are along it.
CORRIDOR = [((-20, -0.5), (20, -0.5)), ((-20, 0.5), (20, 0.5))]


def raycast(walls, pose, angles=ANGLES, noise=0.0, rng=None):
    """Exact ranges from `pose` to the nearest wall segment along each angle."""
    px, py, th = pose
    ranges = np.full(len(angles), np.inf)
    for k, a in enumerate(angles):
        dx, dy = math.cos(th + a), math.sin(th + a)
        for (x1, y1), (x2, y2) in walls:
            ex, ey = x2 - x1, y2 - y1
            den = dx * ey - dy * ex
            if abs(den) < 1e-12:
                continue
            t = ((x1 - px) * ey - (y1 - py) * ex) / den      # along the ray
            u = ((x1 - px) * dy - (y1 - py) * dx) / den      # along the wall
            if t > 1e-6 and 0.0 <= u <= 1.0:
                ranges[k] = min(ranges[k], t)
    if noise:
        ranges = ranges + (rng or np.random.default_rng(0)).normal(0, noise, len(ranges))
    return ranges


def points_of(ranges, angles=ANGLES):
    ok = np.isfinite(ranges)
    return np.column_stack((ranges[ok] * np.cos(angles[ok]), ranges[ok] * np.sin(angles[ok])))


def test_inverse_and_relative():
    a, b = (1.0, -2.0, 0.7), (0.3, 0.5, -2.0)
    np.testing.assert_allclose(compose(a, inverse(a)), (0, 0, 0), atol=1e-12)
    np.testing.assert_allclose(compose(a, relative(a, b)), b, atol=1e-12)


def test_icp_recovers_a_known_pose():
    reference = Reference(transform_points((0.0, 0.0, 0.0), points_of(raycast(ROOM, (0, 0, 0)))))
    true = (0.35, -0.25, 0.2)
    scan = points_of(raycast(ROOM, true))
    guess = (true[0] + 0.12, true[1] - 0.1, true[2] - 0.08)    # 16 cm and 4.6° off
    r = icp(scan, reference, guess)
    assert r.converged
    assert math.hypot(r.pose[0] - true[0], r.pose[1] - true[1]) < 0.01
    assert abs(r.pose[2] - true[2]) < math.radians(0.5)
    assert r.inlier_ratio > 0.8
    assert r.rmse < 0.01


def test_icp_with_sensor_noise():
    rng = np.random.default_rng(1)
    reference = Reference(points_of(raycast(ROOM, (0, 0, 0), noise=0.005, rng=rng)))
    true = (0.2, 0.1, -0.15)
    r = icp(points_of(raycast(ROOM, true, noise=0.005, rng=rng)), reference, (0.3, 0.0, -0.1))
    assert math.hypot(r.pose[0] - true[0], r.pose[1] - true[1]) < 0.02
    assert abs(r.pose[2] - true[2]) < math.radians(1.0)


def test_a_new_wall_next_to_a_known_one_does_not_turn_the_match():
    # maze_3, Stage 7c: a wall seen for the first time where a known wall ends. Its dots
    # paired with the known wall's last dots (a line the other way) and turned the match
    # by ~1 deg; the normal check and robust weights keep it out.
    angles = np.linspace(-math.pi, math.pi, 1080, endpoint=False)
    known = [((0.5, 0.5), (2.5, 0.5)), ((2.5, 0.5), (2.5, 2.4)), ((-0.5, 1.5), (1.5, 1.5)),
             ((-0.5, -0.5), (-0.5, 1.5)), ((-0.5, -0.5), (0.5, -0.5))]
    new_wall = [((1.6, 2.5), (2.5, 2.5))]
    true = (1.1, 1.0, 0.3)
    rng = np.random.default_rng(0)
    stack = np.vstack([points_of(raycast(known, true, angles, 0.005, rng), angles)
                       for _ in range(10)])                    # 10 keyframes, as live
    reference = Reference(transform_points(true, stack), neighbours_for(10))
    scan = points_of(raycast(known + new_wall, true, angles, 0.005, rng), angles)
    old = icp(scan, Reference(transform_points(true, stack), 6), true,
              normal_check_deg=None, huber=None, scan_k_normal=6)
    r = icp(scan, reference, true)
    assert abs(math.degrees(old.pose[2] - true[2])) > 0.5        # the failure, reproduced
    assert abs(math.degrees(r.pose[2] - true[2])) < 0.1
    assert math.hypot(r.pose[0] - true[0], r.pose[1] - true[1]) < 0.005


def test_corridor_is_uncertain_along_its_length():
    reference = Reference(points_of(raycast(CORRIDOR, (0, 0, 0))))
    r = icp(points_of(raycast(CORRIDOR, (0.0, 0.1, 0.0))), reference, (0.0, 0.05, 0.0))
    var_x, var_y = r.covariance[0, 0], r.covariance[1, 1]
    assert var_x > 100 * var_y                 # along the corridor ≫ across it
    assert abs(r.pose[1] - 0.1) < 0.01         # across: still found exactly


def drive(walls, true_poses, odom_drift_per_step, matcher):
    """Feed scans along `true_poses`, with odometry whose heading drifts every step."""
    odom = true_poses[0]
    prev_true = true_poses[0]
    estimates = []
    for true in true_poses:
        step = relative(prev_true, true)
        odom = compose(odom, (step[0], step[1], step[2] + odom_drift_per_step))
        prev_true = true
        estimates.append(matcher.update(points_of(raycast(walls, true)), odom).pose)
    return estimates, odom


def test_lidar_odometry_beats_drifting_odometry():
    # Drive 2 m along x through the room, a pose every 5 cm; odometry heading drifts 0.5°/step.
    true_poses = [(-2.0 + 0.05 * k, -1.0 + 0.02 * k, 0.01 * k) for k in range(41)]
    matcher = LidarOdometry(Config(), initial_pose=true_poses[0])
    estimates, odom_end = drive(ROOM, true_poses, math.radians(0.5), matcher)
    end_true, end_est = true_poses[-1], estimates[-1]
    odom_err = math.hypot(odom_end[0] - end_true[0], odom_end[1] - end_true[1])
    lo_err = math.hypot(end_est[0] - end_true[0], end_est[1] - end_true[1])
    assert odom_err > 0.2                      # odometry is well off by the end
    assert lo_err < 0.03                       # scan matching stays within 3 cm
    assert abs(end_est[2] - end_true[2]) < math.radians(1.0)
    assert len(matcher.keyframes) >= 8         # ~2.1 m / 0.25 m


def test_bad_match_falls_back_to_odometry():
    matcher = LidarOdometry(Config(), initial_pose=(0.0, 0.0, 0.0))
    matcher.update(points_of(raycast(ROOM, (0, 0, 0))), (0.0, 0.0, 0.0))
    # A scan of a completely different place: nothing lines up.
    other = [((5, 5), (5.3, 5.1))]
    step = matcher.update(points_of(raycast(other, (0, 0, 0))), (0.05, 0.0, 0.0))
    assert not step.matched
    assert step.pose == pytest.approx((0.05, 0.0, 0.0))
