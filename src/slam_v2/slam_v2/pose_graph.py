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



        
    def optimize(self, max_iter=20, tol=1e-6):
            """Gauss-Newton: adjust all poses to minimize sum of e^T Omega e.

            Node 0 stays fixed (it anchors the graph).
            Returns the number of iterations done.
            """

            n = len(self.poses)

            for it in range(max_iter):
                H = np.zeros((3 * n, 3 * n))
                b = np.zeros(3 * n)

                for (i, j, z, omega) in self.edges:
                    e = pose_error(self.poses[i], self.poses[j], z)
                    Ji, Jj = numeric_jacobians(self.poses[i], self.poses[j], z)

                    si = slice(3 * i, 3 * i + 3)          # where node i lives in H and b
                    sj = slice(3 * j, 3 * j + 3)

                    H[si, si] += Ji.T @ omega @ Ji
                    H[si, sj] += Ji.T @ omega @ Jj
                    H[sj, si] += Jj.T @ omega @ Ji
                    H[sj, sj] += Jj.T @ omega @ Jj
                    b[si] += Ji.T @ omega @ e
                    b[sj] += Jj.T @ omega @ e

                dx = np.zeros(3 * n)
                dx[3:] = np.linalg.solve(H[3:, 3:], -b[3:])

                for k in range(n):
                    self.poses[k] = self.poses[k] + dx[3 * k : 3 * k + 3]
                    self.poses[k][2] = normalize_angle(self.poses[k][2])

                if np.abs(dx).max() < tol:            # the correction is tiny: converged
                    return it + 1

            return max_iter


def pose_error(xi, xj, zij):
    """Error of one edge: t2v(Z_ij^-1 @ X_i^-1 @ X_j), with the angle normalized.

    Zero when the estimated poses agree exactly with the measurement.
    """


    E = inv_pose_matrix(v2t(zij)) @ inv_pose_matrix(v2t(xi)) @ v2t(xj)
    e = np.array(t2v(E))
    e[2] = normalize_angle(e[2])
    return e


def numeric_jacobians(xi, xj, zij, eps=1e-6):
    """Jacobians of pose_error with respect to xi and xj, by central differences.

    Returns Ji, Jj: two (3, 3) arrays. Column k = d(error) / d(component k).
    """
    Ji = np.zeros((3, 3))
    Jj = np.zeros((3, 3))
    
    for k in range(3):
        d = np.zeros(3)
        d[k] = eps                                    # nudge component k

       # column k of Ji: nudge xi
        diff = pose_error(xi + d, xj, zij) - pose_error(xi - d, xj, zij)
        diff[2] = normalize_angle(diff[2])
        Ji[:, k] = diff / (2 * eps)

        # column k of Jj: nudge xj
        diff = pose_error(xi, xj + d, zij) - pose_error(xi, xj - d, zij)
        diff[2] = normalize_angle(diff[2])
        Jj[:, k] = diff / (2 * eps)

    return Ji, Jj

