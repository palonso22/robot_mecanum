import numpy as np

from slam_v2.geometry import normalize_angle, t2v, v2t


def test_roundtrip():
    pose = np.array([1.0, -2.0, 0.5])
    assert np.allclose(t2v(v2t(pose)), pose)


def test_relative_pose_from_sheet_3():
    # Exercise 3.1: from x_i to x_j should be (2, 0, 0)
    xi, xj = np.array([2, 1, np.pi/2]), np.array([2, 3, np.pi/2])
    rel = t2v(np.linalg.inv(v2t(xi)) @ v2t(xj))
    assert np.allclose(rel, [2, 0, 0])


def test_normalize_angle():
    assert np.isclose(normalize_angle(3 * np.pi / 2), -np.pi / 2)
    assert np.isclose(normalize_angle(-3 * np.pi / 2), np.pi / 2)
