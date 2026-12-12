import numpy as np

from slam_v2.pose_graph import pose_error


def test_error_is_zero_when_consistent():
    xi, xj = np.array([2, 1, np.pi/2]), np.array([2, 3, np.pi/2])
    assert np.allclose(pose_error(xi, xj, np.array([2, 0, 0])), 0)      # exercise 3.2(a)


def test_error_from_exercise_3_2b():
    xi, xj = np.array([2, 1, np.pi/2]), np.array([2, 3, np.pi/2])
    e = pose_error(xi, xj, np.array([1.9, 0.1, 0]))
    assert np.allclose(e, [0.1, -0.1, 0])
