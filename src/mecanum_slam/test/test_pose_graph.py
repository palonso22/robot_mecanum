"""Tests for pose_graph.py: known graphs with injected drift."""
import math

import numpy as np

from mecanum_slam.pose_graph import PoseGraph
from mecanum_slam.se2 import compose, relative


def square_loop(n_side=10, side=4.0):
    """True poses around a square, facing the direction of travel."""
    poses, p = [], (0.0, 0.0, 0.0)
    step = side / n_side
    for s in range(4):
        for _ in range(n_side):
            poses.append(p)
            p = compose(p, (step, 0.0, 0.0))
        p = compose(p, (0.0, 0.0, math.pi / 2))
    return poses


def drifting_chain(true, yaw_drift, std_xy=0.02, std_theta=0.01):
    """Graph whose sequential edges each turn `yaw_drift` too much (like slipping wheels);
    nodes start at the dead-reckoned poses."""
    g = PoseGraph()
    est = true[0]
    g.add_node(est)
    info = np.diag([1 / std_xy ** 2, 1 / std_xy ** 2, 1 / std_theta ** 2])
    for a in range(1, len(true)):
        z = relative(true[a - 1], true[a])
        z = (z[0], z[1], z[2] + yaw_drift)
        est = compose(est, z)
        g.add_node(est)
        g.add_edge(a - 1, a, z, info)
    return g


def max_position_error(g, true):
    return max(math.hypot(p[0] - t[0], p[1] - t[1]) for p, t in zip(g.poses, true))


def test_no_loop_closure_changes_nothing():
    true = square_loop()
    g = drifting_chain(true, math.radians(1.0))
    before = list(g.poses)
    g.optimize()
    np.testing.assert_allclose(g.poses, before, atol=1e-6)   # every edge already satisfied


def test_loop_closure_pulls_drift_back():
    true = square_loop()
    g = drifting_chain(true, math.radians(1.0))
    assert max_position_error(g, true) > 0.5                 # dead reckoning is well off
    last = len(true) - 1
    g.add_edge(0, last, relative(true[0], true[last]),
               np.diag([1 / 0.01 ** 2, 1 / 0.01 ** 2, 1 / 0.005 ** 2]), kind="loop", robust=True)
    result = g.optimize()
    # The drifted edges can't all be satisfied together with the closure: some cost remains.
    assert result["cost_after"] < 0.2 * result["cost_before"]
    assert g.poses[0] == true[0]                             # node 0 is fixed
    assert max_position_error(g, true) < 0.15
    end = g.poses[last]
    assert math.hypot(end[0] - true[last][0], end[1] - true[last][1]) < 0.03


def test_robust_kernel_limits_a_wrong_closure():
    true = square_loop()
    info_loop = np.diag([1 / 0.01 ** 2, 1 / 0.01 ** 2, 1 / 0.005 ** 2])
    last = len(true) - 1
    errors = {}
    for robust in (False, True):
        # Perfect chain, as stiff as scan matching (5 mm, 0.1° per edge).
        g = drifting_chain(true, 0.0, std_xy=0.005, std_theta=0.002)
        good = relative(true[0], true[last])
        g.add_edge(0, last, good, info_loop, kind="loop", robust=robust)
        # A wrong closure: node 20 "recognised" 1 m away from where it really is.
        bad = compose(relative(true[0], true[20]), (1.0, 0.0, 0.0))
        g.add_edge(0, 20, bad, info_loop, kind="loop", robust=robust)
        g.optimize()
        errors[robust] = max_position_error(g, true)
    assert errors[True] < 0.5 * errors[False]
