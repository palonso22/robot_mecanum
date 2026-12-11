import numpy as np
from slam_v2.icp import best_fit_transform


def rot(deg):
    th = np.deg2rad(deg)
    return np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]])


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