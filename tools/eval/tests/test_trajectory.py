"""Tests for tools/eval/trajectory.py: cases whose answer is known exactly."""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from trajectory import (Trajectory, align_best, align_first, ate, interpolate,  # noqa: E402
                        rpe, transform, wrap)


def square_loop(n=400, side=2.0):
    """A closed square loop, driving forward and turning at the corners, at 10 Hz."""
    per = n // 4
    xs, ys, yaws = [], [], []
    corners = [(0, 0, 0.0), (side, 0, math.pi / 2), (side, side, math.pi), (0, side, -math.pi / 2)]
    for k, (x0, y0, yaw) in enumerate(corners):
        for i in range(per):
            f = i / per
            xs.append(x0 + side * f * math.cos(yaw))
            ys.append(y0 + side * f * math.sin(yaw))
            yaws.append(yaw)
    t = np.arange(len(xs)) * 0.1
    return Trajectory(t, xs, ys, yaws)


def test_identical_trajectories_have_zero_error():
    gt = square_loop()
    for align in ("none", "first", "best"):
        r = ate(gt, gt, align=align)
        assert r["rmse_m"] == pytest.approx(0.0, abs=1e-9)
        assert r["final_yaw_deg"] == pytest.approx(0.0, abs=1e-9)
    rel = rpe(gt, gt, delta_m=1.0)
    assert rel["trans_rmse_m"] == pytest.approx(0.0, abs=1e-9)
    assert rel["rot_deg_per_m"] == pytest.approx(0.0, abs=1e-9)


def test_rigid_offset_is_removed_by_both_alignments():
    gt = square_loop()
    # The estimate is the truth seen from another frame (as /odom vs world).
    est = transform(gt, 0.7, -1.3, 2.4)
    assert ate(est, gt, align="none")["rmse_m"] > 1.0
    for align in ("first", "best"):
        assert ate(est, gt, align=align)["rmse_m"] == pytest.approx(0.0, abs=1e-9)
    theta, tx, ty = align_best(est, gt)
    back = transform(est, theta, tx, ty)
    np.testing.assert_allclose(back.xy, gt.xy, atol=1e-9)
    assert align_first(est, gt)[0] == pytest.approx(-0.7)


def test_rpe_is_independent_of_the_frame():
    gt = square_loop()
    est = transform(gt, 1.1, 5.0, -3.0)
    assert rpe(est, gt)["trans_rmse_m"] == pytest.approx(0.0, abs=1e-9)


def test_constant_heading_drift_gives_expected_rpe():
    # Straight line along x at 0.1 m/s; the estimate's heading drifts by k rad per metre,
    # integrated like odometry would. Over 1 m the estimated motion is rotated ~k rad.
    k = math.radians(2.0)
    t = np.arange(0, 200) * 0.1
    s = 0.01 * np.arange(len(t))              # 1 cm per step
    gt = Trajectory(t, s, np.zeros_like(s), np.zeros_like(s))
    yaw = k * s
    step = 0.01
    ex = np.concatenate(([0.0], np.cumsum(step * np.cos(yaw[:-1]))))
    ey = np.concatenate(([0.0], np.cumsum(step * np.sin(yaw[:-1]))))
    est = Trajectory(t, ex, ey, yaw)
    rel = rpe(est, gt, delta_m=1.0)
    assert rel["rot_deg_per_m"] == pytest.approx(2.0, rel=0.02)
    # Turning at k rad/m bends 1 m of travel sideways by about k/2 m.
    assert rel["trans_rmse_m"] == pytest.approx(k / 2, rel=0.05)


def test_final_error_is_drift_with_first_alignment():
    gt = square_loop()
    est = Trajectory(gt.t, gt.x + 0.001 * np.arange(len(gt)), gt.y, gt.yaw)
    r = ate(est, gt, align="first")
    assert r["errors_m"][0] == pytest.approx(0.0, abs=1e-12)
    assert r["final_m"] == pytest.approx(0.001 * (len(gt) - 1))


def test_yaw_interpolation_takes_the_short_way_across_pi():
    traj = Trajectory([0.0, 1.0], [0, 0], [0, 0], [math.pi - 0.1, -math.pi + 0.1])
    mid = interpolate(traj, [0.5])
    assert abs(wrap(mid.yaw[0] - math.pi)) == pytest.approx(0.0, abs=1e-9)


def test_unsorted_and_repeated_stamps_are_cleaned():
    traj = Trajectory([2.0, 0.0, 1.0, 1.0], [2, 0, 1, 9], [0, 0, 0, 0], [0, 0, 0, 0])
    np.testing.assert_array_equal(traj.t, [0.0, 1.0, 2.0])
    np.testing.assert_array_equal(traj.x, [0, 1, 2])


def test_estimate_outside_truth_time_span_is_rejected():
    gt = square_loop()
    est = Trajectory(gt.t + 1000.0, gt.x, gt.y, gt.yaw)
    with pytest.raises(ValueError):
        ate(est, gt)
