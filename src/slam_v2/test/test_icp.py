import numpy as np
from scipy.spatial import cKDTree

from slam_v2.icp import best_fit_transform, find_correspondences, icp


def rot(deg):
    th = np.deg2rad(deg)
    return np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]])


def angle_deg(R):
    return np.degrees(np.arctan2(R[1, 0], R[0, 0]))


def wall(a, b, step=0.02):
    """Points every `step` m along the segment a -> b (a LiDAR's view of a wall)."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    n = int(np.linalg.norm(b - a) / step)
    u = np.linspace(0, 1, n, endpoint=False)[:, None]
    return a + u * (b - a)


def room():
    """A 6 m x 4 m room with a box in it. The box breaks the room's symmetry: an empty
    rectangle looks the same turned by 180 degrees, so ICP could not tell the two apart."""
    c = [(-2, -1.5), (4, -1.5), (4, 2.5), (-2, 2.5)]
    walls = [wall(c[i], c[(i + 1) % 4]) for i in range(4)]
    box = [wall((1, 0.5), (1.5, 0.5)), wall((1.5, 0.5), (1.5, 1.0))]
    return np.vstack(walls + box)


def seen_from(points, R, t):
    """The points as seen by a scan whose pose is (R, t): R @ s + t = point."""
    return (points - t) @ R


# ---------------------------------------------------------------------------
# best_fit_transform
# ---------------------------------------------------------------------------
def test_recovers_known_transform():
    rng = np.random.default_rng(0)
    R_true, t_true = rot(20), np.array([0.5, -0.3])
    A = rng.random((50, 2)) * 5
    B = A @ R_true.T + t_true
    R, t = best_fit_transform(A, B)
    assert np.allclose(R, R_true) and np.allclose(t, t_true)


def test_never_returns_a_reflection():
    rng = np.random.default_rng(0)
    A = np.column_stack([np.linspace(0, 4, 20), rng.normal(0, 0.01, 20)])   # a wall
    B = A * np.array([1, -1])                                                # its mirror
    R, _ = best_fit_transform(A, B)
    assert np.isclose(np.linalg.det(R), 1.0)


# ---------------------------------------------------------------------------
# find_correspondences
# ---------------------------------------------------------------------------
def test_pairs_each_point_with_its_nearest_neighbour():
    target = np.array([[0.0, 0.0], [1.0, 0.0], [0.0, 1.0]])
    source = np.array([[0.9, 0.1], [0.1, 0.05], [0.05, 0.9]])     # near target 1, 0, 2
    src_idx, tgt_idx, dists = find_correspondences(source, cKDTree(target))
    assert list(src_idx) == [0, 1, 2]
    assert list(tgt_idx) == [1, 0, 2]
    assert np.allclose(dists, np.linalg.norm(source - target[tgt_idx], axis=1))


def test_drops_pairs_farther_than_max_dist():
    target = np.array([[0.0, 0.0], [1.0, 0.0]])
    source = np.array([[0.1, 0.0], [5.0, 5.0], [1.0, 0.2]])      # the middle one is far
    src_idx, tgt_idx, dists = find_correspondences(source, cKDTree(target), max_dist=0.5)
    assert list(src_idx) == [0, 2]            # indices into source, the far one skipped
    assert list(tgt_idx) == [0, 1]
    assert np.all(dists < 0.5)


def test_no_pairs_when_everything_is_far():
    target = np.array([[0.0, 0.0], [1.0, 0.0]])
    source = target + 10.0
    src_idx, tgt_idx, dists = find_correspondences(source, cKDTree(target), max_dist=0.5)
    assert len(src_idx) == len(tgt_idx) == len(dists) == 0


# ---------------------------------------------------------------------------
# icp
# ---------------------------------------------------------------------------
def test_identical_scans_need_no_move():
    target = room()
    R, t, converged, inlier_ratio, rmse = icp(target.copy(), target)
    assert converged
    assert np.allclose(R, np.eye(2)) and np.allclose(t, 0.0)
    assert inlier_ratio == 1.0 and rmse < 1e-9


def test_recovers_a_small_robot_move():
    # The robot moved 5 degrees and 11 cm between the scans; ICP starts from no guess.
    R_true, t_true = rot(5), np.array([0.1, -0.05])
    target = room()
    R, t, converged, inlier_ratio, rmse = icp(seen_from(target, R_true, t_true), target)
    assert converged
    # Point-to-point ICP stops within about half the point spacing (2 cm here): sliding a
    # scan along a wall by less than that doesn't change which points pair up. Hence a
    # tolerance of 0.5 degrees and 1 cm, not an exact result.
    assert abs(angle_deg(R) - 5.0) < 0.5
    assert np.linalg.norm(t - t_true) < 0.01
    assert inlier_ratio > 0.9 and rmse < 0.02


def test_initial_guess_is_used():
    # Too far for ICP alone (30 degrees, 94 cm), but fine from a guess near the truth,
    # as odometry would give it.
    R_true, t_true = rot(30), np.array([0.8, 0.5])
    target = room()
    source = seen_from(target, R_true, t_true)
    R, t, converged, inlier_ratio, rmse = icp(source, target, R0=rot(28), t0=np.array([0.75, 0.48]))
    assert converged
    assert abs(angle_deg(R) - 30.0) < 0.5
    assert np.linalg.norm(t - t_true) < 0.01


def test_gives_up_with_too_few_pairs():
    target = room()
    source = target + np.array([10.0, 0.0])          # nowhere near: nothing pairs up
    R, t, converged, inlier_ratio, rmse = icp(source, target)
    assert not converged
    assert inlier_ratio == 0.0 and rmse == np.inf
    assert np.allclose(R, np.eye(2)) and np.allclose(t, 0.0)     # the guess, unchanged
