import numpy as np

from slam_v2.geometry import normalize_angle
from slam_v2.pose_graph import PoseGraph, pose_error


def test_new_graph_is_empty():
    g = PoseGraph()
    assert g.poses == [] and g.edges == []


def test_add_node_returns_consecutive_indices():
    g = PoseGraph()
    assert [g.add_node([0, 0, 0]), g.add_node([1, 0, 0]), g.add_node([2, 0, 0])] == [0, 1, 2]
    assert len(g.poses) == 3


def test_add_node_stores_the_pose_as_a_float_array():
    g = PoseGraph()
    i = g.add_node([1, 2, 0])                      # a list of ints
    assert isinstance(g.poses[i], np.ndarray)
    assert g.poses[i].dtype == float
    assert np.allclose(g.poses[i], [1, 2, 0])


def test_add_edge_stores_the_constraint():
    g = PoseGraph()
    a, b = g.add_node([0, 0, 0]), g.add_node([1, 0, 0])
    z, omega = np.array([1.0, 0.0, 0.0]), np.diag([100.0, 100.0, 400.0])
    g.add_edge(a, b, z, omega)
    assert len(g.edges) == 1
    i, j, z_stored, omega_stored = g.edges[0]
    assert (i, j) == (a, b)
    assert np.allclose(z_stored, z) and np.allclose(omega_stored, omega)


def test_edges_keep_their_order():
    g = PoseGraph()
    for _ in range(3):
        g.add_node([0, 0, 0])
    omega = np.eye(3)
    g.add_edge(0, 1, np.array([1.0, 0, 0]), omega)    # odometry
    g.add_edge(1, 2, np.array([1.0, 0, 0]), omega)    # odometry
    g.add_edge(0, 2, np.array([2.0, 0, 0]), omega)    # loop closure
    assert [(i, j) for i, j, _, _ in g.edges] == [(0, 1), (1, 2), (0, 2)]


def test_error_is_zero_when_consistent():
    xi, xj = np.array([2, 1, np.pi/2]), np.array([2, 3, np.pi/2])
    assert np.allclose(pose_error(xi, xj, np.array([2, 0, 0])), 0)      # exercise 3.2(a)


def test_error_from_exercise_3_2b():
    xi, xj = np.array([2, 1, np.pi/2]), np.array([2, 3, np.pi/2])
    e = pose_error(xi, xj, np.array([1.9, 0.1, 0]))
    assert np.allclose(e, [0.1, -0.1, 0])


def test_square():
    g = PoseGraph()
    for pose in [(0, 0, 0), (1.1, 0.1, 1.6), (1.2, 1.1, 3.2), (0.1, 1.2, -1.4), (0.1, 0.1, 0.1)]:
        g.add_node(np.array(pose))                       # noisy initial guesses
    z = np.array([1.0, 0.0, np.pi / 2])                  # 1 m forward, then turn 90 deg
    omega = np.eye(3) * 100
    for i in range(4):
        g.add_edge(i, i + 1, z, omega)
    g.add_edge(4, 0, np.array([0.0, 0.0, 0.0]), omega)  # loop closure: node 4 = node 0
    g.optimize()

    expected = [(0, 0, 0), (1, 0, np.pi/2), (1, 1, np.pi), (0, 1, -np.pi/2), (0, 0, 0)]
    for pose, exp in zip(g.poses, expected):
        assert np.allclose(pose[:2], exp[:2], atol=1e-4)
        assert abs(normalize_angle(pose[2] - exp[2])) < 1e-4
