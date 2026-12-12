"""Step 2 of the SLAM system: ICP (Iterative Closest Point) scan matching.

best_fit_transform:   the rotation and translation that best align two point sets whose
                      pairs are already known (closed form, with an SVD).
find_correspondences: pair each point with its nearest neighbour in the other scan.
icp:                  repeat pairing + best fit until the alignment stops improving.
"""
import numpy as np
from scipy.spatial import cKDTree


def best_fit_transform(A, B):
    """Find R (2x2) and t (2,) that minimize sum ||R @ a_i + t - b_i||^2.

    A, B: (N, 2) arrays, with A[i] corresponding to B[i].
    Returns R, t.

    """

    a_mean = A.mean(axis=0)          # (2,)
    b_mean = B.mean(axis=0)          # (2,)

    A_c = A - a_mean     # (N, 2)
    B_c = B - b_mean     # (N, 2)
    S = A_c.T @ B_c              # (2, N) @ (N, 2) → (2, 2)
    U, _, Vt = np.linalg.svd(S)
    R = Vt.T @ U.T

    # The SVD can return a reflection (det = -1) instead of a rotation, especially
    # when the points are almost on a line (e.g. a single wall). A robot can't be
    # mirrored, so flip the direction with the smallest singular value (the last
    # row of Vt), the one that matters least for the fit, to get a proper rotation.
    if np.linalg.det(R) < 0:
        Vt[-1, :] *= -1          # flip the last row of Vt
        R = Vt.T @ U.T
        
    T = b_mean - R @ a_mean
    return R, T



def find_correspondences(source, target_tree, max_dist=0.5):
    """Match each source point with its nearest target point.

    source:      (N, 2) points to align
    target_tree: cKDTree built on the target points (built once, outside)
    max_dist:    ignore pairs farther apart than this (probably not real matches)

    Returns:
        src_idx: indices into `source` of the accepted pairs
        tgt_idx: indices into the target points, same length
        dists:   distance of each accepted pair
    """


    dists, idx = target_tree.query(source, k=1)

    mask = dists < max_dist

    return np.nonzero(mask)[0], idx[mask], dists[mask]



def icp(source, target, R0=np.eye(2), t0=np.zeros(2),
        max_iter=30, tol=1e-4, max_dist=0.5, min_pairs=20):
    """Align `source` (current scan) onto `target` (stored scan).

    R0, t0: initial guess (e.g. from odometry)

    Returns:
        R, t:        the final transform (source frame -> target frame)
        mean_error:  mean distance of the final pairs (the "fitness")
        converged:   True if the error stopped changing before max_iter
    """
    tree = cKDTree(target) 

    R, t = R0, t0

    prev_error = np.inf

    for i in range(max_iter):

        moved = source @ R.T + t

        src_idx, target_idx, dists = find_correspondences(moved, tree, max_dist)
        if (len(dists) < min_pairs):
            return R, t, np.inf, False

        dR, dt = best_fit_transform(moved[src_idx], target[target_idx])

        R = dR @ R
        t = dR @ t + dt

        mean_error =  dists.mean()

        if abs(mean_error-prev_error) < tol:
            return R, t, mean_error, True

        prev_error = mean_error

    return R, t, prev_error, False

            