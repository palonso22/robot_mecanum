"""Step 2 of the SLAM system: ICP (Iterative Closest Point) scan matching.

best_fit_transform: the rotation and translation that best align two point sets whose
pairs are already known (closed form, with an SVD).
"""
import numpy as np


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

    if np.linalg.det(R) < 0:
        Vt[-1, :] *= -1          # flip the last row of Vt
        R = Vt.T @ U.T
        
    T = b_mean - R @ a_mean
    return R, T
