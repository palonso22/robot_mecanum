"""Point-to-line ICP: find the pose at which a scan lines up with known walls. No ROS.

Picture the new scan as a cloud of dots (in the robot's own frame) and the reference as dots
from earlier scans, already placed in the world. ICP (Iterative Closest Point) repeats:

1. Put the scan dots in the world with the current pose guess.
2. Pair each dot with the nearest reference dot, and only keep pairs closer than a gate
   distance (far pairs are probably different walls). The gate shrinks every iteration.
3. "Point-to-line": instead of pulling a dot onto its partner dot, pull it onto the partner's
   **wall line** (the line through the partner with its normal `n`). The error of a pair is
   n · (dot − partner), the distance to that line. Sliding along a wall costs nothing, which
   is right: two scans of a straight wall don't say where along the wall you are.
4. Find the small move (dx, dy, dθ) that best reduces all those errors at once (a 3×3
   least-squares problem, Gauss–Newton), apply it, repeat until the move is tiny.

Besides the pose it reports how much to trust it:
- `inlier_ratio`: fraction of scan dots that found a partner within the final gate;
- `rmse`: typical distance of those dots to their wall lines;
- `covariance` (3×3, x/y/θ): uncertainty from the geometry. In a straight corridor it is large
  along the corridor (walls can't pin that direction) and small across it.
"""
from dataclasses import dataclass

import numpy as np
from scipy.spatial import cKDTree

from mecanum_slam.se2 import wrap


@dataclass
class IcpResult:
    pose: tuple            # (x, y, yaw) of the scan's frame in the reference's frame
    covariance: np.ndarray  # 3×3, from the final iteration's geometry
    inlier_ratio: float
    rmse: float
    iterations: int
    converged: bool


class Reference:
    """Reference dots with a normal (wall direction) each, and a search tree, built once."""

    def __init__(self, points, k_normal=6, max_normal_spread=0.05):
        """`points`: N×2 in the world. Each normal is fitted to its `k_normal` nearest dots;
        dots whose neighbourhood isn't line-like (corners, clutter: spread across the fitted
        line above `max_normal_spread` m) are dropped, they have no single wall direction."""
        points = np.asarray(points, dtype=float)
        tree = cKDTree(points)
        k = min(k_normal, len(points))
        _, idx = tree.query(points, k=k)
        nbrs = points[idx]                                     # N × k × 2
        centred = nbrs - nbrs.mean(axis=1, keepdims=True)
        cov = np.einsum("nki,nkj->nij", centred, centred) / k   # N × 2 × 2
        evals, evecs = np.linalg.eigh(cov)                     # ascending eigenvalues
        normals = evecs[:, :, 0]                               # direction of least spread
        line_like = np.sqrt(np.maximum(evals[:, 0], 0.0)) <= max_normal_spread
        self.points = points[line_like]
        self.normals = normals[line_like]
        self.tree = cKDTree(self.points) if len(self.points) else None

    def __len__(self):
        return len(self.points)


def icp(scan, reference, initial, max_iterations=30, gate_start=0.5, gate_end=0.1,
        min_pairs=30, tolerance=1e-4):
    """Pose (x, y, yaw) that puts `scan` (M×2, own frame) onto `reference` walls."""
    scan = np.asarray(scan, dtype=float)
    x, y, th = (float(v) for v in initial)
    gates = np.geomspace(gate_start, gate_end, max_iterations)
    H = np.eye(3)
    rmse, inliers, converged, it = float("inf"), 0, False, 0
    for it in range(max_iterations):
        c, s = np.cos(th), np.sin(th)
        world = np.column_stack((x + c * scan[:, 0] - s * scan[:, 1],
                                 y + s * scan[:, 0] + c * scan[:, 1]))
        dist, idx = reference.tree.query(world, distance_upper_bound=gates[it])
        ok = np.isfinite(dist)
        inliers = int(ok.sum())
        if inliers < min_pairs:
            break
        p, q, n = scan[ok], world[ok], reference.normals[idx[ok]]
        r = np.einsum("ij,ij->i", n, q - reference.points[idx[ok]])   # distance to the line
        # d(world point)/dθ = R'(θ) p = (−s·px − c·py, c·px − s·py)
        dq_dth = np.column_stack((-s * p[:, 0] - c * p[:, 1], c * p[:, 0] - s * p[:, 1]))
        J = np.column_stack((n[:, 0], n[:, 1], np.einsum("ij,ij->i", n, dq_dth)))
        H = J.T @ J
        try:
            delta = -np.linalg.solve(H + 1e-9 * np.eye(3), J.T @ r)
        except np.linalg.LinAlgError:
            break
        x, y, th = x + delta[0], y + delta[1], float(wrap(th + delta[2]))
        rmse = float(np.sqrt(np.mean(r ** 2)))
        if abs(delta[0]) < tolerance and abs(delta[1]) < tolerance and abs(delta[2]) < tolerance:
            converged = True
            break
    sigma2 = max(rmse, 1e-3) ** 2 if np.isfinite(rmse) else 1.0
    try:
        covariance = sigma2 * np.linalg.inv(H)
    except np.linalg.LinAlgError:
        covariance = np.full((3, 3), np.inf)
    return IcpResult((x, y, th), covariance, inliers / max(len(scan), 1), rmse, it + 1, converged)
