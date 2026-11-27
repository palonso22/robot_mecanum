"""Pose graph: keyframe poses tied together by measured relative poses. No ROS.

- **Nodes** are keyframe poses x_i = (x, y, θ) in the map frame.
- **Edges** are measurements z_ij: "from node i, node j was seen at relative pose z_ij", with
  an information matrix Ω_ij (inverse covariance: large = trusted). Two kinds:
  consecutive keyframes (from the front end: scan matching or odometry), and loop closures
  (an old keyframe recognised again).

Each edge has an error: how far the current poses are from agreeing with the measurement,

    e_ij = [ R_z^T (R_i^T (t_j − t_i) − t_z) ;  wrap(θ_j − θ_i − θ_z) ]

(zero when relative(x_i, x_j) = z_ij). Optimising = moving all nodes to minimise
Σ e_ij^T Ω_ij e_ij. Without loop closures every edge can be satisfied exactly; a loop closure
contradicts the accumulated drift, and the optimiser spreads that contradiction over the
whole loop, mostly onto the edges with the least information.

Solved with Gauss–Newton: linearise each error around the current poses (Jacobians A_ij,
B_ij), build the sparse normal equations H Δx = −b, solve, update, repeat. Node 0 is held
fixed (otherwise the whole map could slide freely). Edges marked `robust` (loop closures)
use a Huber kernel: beyond `huber` standard deviations their weight drops as 1/error, so a
single wrong loop closure cannot bend the whole map as much as a squared error would.
"""
from dataclasses import dataclass
import math

import numpy as np
import scipy.sparse as sp
import scipy.sparse.linalg as spla

from mecanum_slam.se2 import wrap


@dataclass
class Edge:
    i: int
    j: int
    z: tuple                  # measured pose of j seen from i
    information: np.ndarray   # 3×3, in the error's frame (≈ node j's frame)
    kind: str                 # "sequential" or "loop"
    robust: bool


def _error_and_jacobians(xi, xj, z):
    ci, si = math.cos(xi[2]), math.sin(xi[2])
    cz, sz = math.cos(z[2]), math.sin(z[2])
    RiT = np.array([[ci, si], [-si, ci]])
    dRiT = np.array([[-si, ci], [-ci, -si]])            # d(R_i^T)/dθ_i
    RzT = np.array([[cz, sz], [-sz, cz]])
    dt = np.array([xj[0] - xi[0], xj[1] - xi[1]])
    e = np.empty(3)
    e[:2] = RzT @ (RiT @ dt - np.array(z[:2]))
    e[2] = wrap(xj[2] - xi[2] - z[2])
    A = np.zeros((3, 3))
    A[:2, :2] = -RzT @ RiT
    A[:2, 2] = RzT @ dRiT @ dt
    A[2, 2] = -1.0
    B = np.zeros((3, 3))
    B[:2, :2] = RzT @ RiT
    B[2, 2] = 1.0
    return e, A, B


class PoseGraph:
    def __init__(self):
        self.poses = []           # list of (x, y, θ)
        self.edges = []

    def add_node(self, pose):
        self.poses.append(tuple(float(v) for v in pose))
        return len(self.poses) - 1

    def add_edge(self, i, j, z, information, kind="sequential", robust=False):
        self.edges.append(Edge(i, j, tuple(z), np.asarray(information, dtype=float), kind,
                               robust))

    def edge_errors(self):
        """Mahalanobis length sqrt(e^T Ω e) of every edge at the current poses."""
        out = []
        for ed in self.edges:
            e, _, _ = _error_and_jacobians(self.poses[ed.i], self.poses[ed.j], ed.z)
            out.append(math.sqrt(max(e @ ed.information @ e, 0.0)))
        return np.array(out)

    def _cost(self, huber):
        total = 0.0
        for ed, chi in zip(self.edges, self.edge_errors()):
            if ed.robust and chi > huber:
                total += 2 * huber * chi - huber ** 2        # Huber: linear beyond the knee
            else:
                total += chi ** 2
        return total

    def optimize(self, max_iterations=20, tolerance=1e-5, huber=3.0):
        """Gauss–Newton with node 0 fixed. Returns a summary dict."""
        n = len(self.poses)
        cost_before = self._cost(huber)
        if n < 2 or not self.edges:
            return {"iterations": 0, "cost_before": cost_before, "cost_after": cost_before}
        x = np.array(self.poses, dtype=float)
        it = 0
        for it in range(1, max_iterations + 1):
            rows, cols, vals = [], [], []
            b = np.zeros(3 * n)
            for ed in self.edges:
                e, A, B = _error_and_jacobians(x[ed.i], x[ed.j], ed.z)
                omega = ed.information
                if ed.robust:
                    chi = math.sqrt(max(e @ omega @ e, 0.0))
                    if chi > huber:
                        omega = omega * (huber / chi)
                blocks = ((ed.i, A), (ed.j, B))
                for a, Ja in blocks:
                    b[3 * a:3 * a + 3] += Ja.T @ omega @ e
                    for c, Jc in blocks:
                        block = Ja.T @ omega @ Jc
                        r, q = np.meshgrid(np.arange(3 * a, 3 * a + 3),
                                           np.arange(3 * c, 3 * c + 3), indexing="ij")
                        rows.append(r.ravel())
                        cols.append(q.ravel())
                        vals.append(block.ravel())
            H = sp.csc_matrix((np.concatenate(vals), (np.concatenate(rows),
                                                      np.concatenate(cols))), shape=(3 * n, 3 * n))
            # Node 0 fixed: drop its rows/columns; a tiny damping keeps H invertible when some
            # direction has no information at all (it then just doesn't move).
            Hf = H[3:, 3:] + 1e-9 * sp.identity(3 * n - 3, format="csc")
            dx = spla.spsolve(Hf, -b[3:])
            x[1:] += dx.reshape(-1, 3)
            x[:, 2] = wrap(x[:, 2])
            if np.max(np.abs(dx)) < tolerance:
                break
        self.poses = [tuple(p) for p in x]
        return {"iterations": it, "cost_before": cost_before, "cost_after": self._cost(huber)}
