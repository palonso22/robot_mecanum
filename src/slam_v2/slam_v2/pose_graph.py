import numpy as np
from slam_v2.geometry import normalize_angle, t2v, v2t, inv_pose_matrix




class PoseGraph:
    def __init__(self):
        self.poses = []      # list of np.array([x, y, theta]), one per node
        self.edges = []      # list of (i, j, z_ij, omega_ij)

    def add_node(self, pose):
        """Add a node with an initial guess. Return its index."""

        self.poses.append(np.asarray(pose, dtype=float))

        return len(self.poses) - 1

    def add_edge(self, i, j, z, omega):
        """Add a constraint: 'node j, seen from node i, is at z', with information omega (3x3)."""
        self.edges.append((i, j, z, omega))


def pose_error(xi, xj, zij):
    """Error of one edge: t2v(Z_ij^-1 @ X_i^-1 @ X_j), with the angle normalized.

    Zero when the estimated poses agree exactly with the measurement.
    """


    E = inv_pose_matrix(v2t(zij)) @ inv_pose_matrix(v2t(xi)) @ v2t(xj)
    e = np.array(t2v(E))
    e[2] = normalize_angle(e[2])
    return e



