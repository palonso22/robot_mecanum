import numpy as np


def v2t(pose):
    """Pose vector (x, y, theta) -> 3x3 homogeneous transformation matrix.

        [[cos -sin  x],
         [sin  cos  y],
         [  0    0  1]]
    """


    x, y, theta = pose
    
    c = np.cos(theta)
    s = np.sin(theta)
    
    return np.array([[c,-s,x], [s,c,y], [0,0,1]])


def t2v(T):
    """3x3 homogeneous transformation matrix -> pose vector (x, y, theta)."""
    x = T[0,2]
    y = T[1,2]
    theta = np.arctan2(T[1, 0], T[0, 0])
    return np.array([x, y, theta])


def normalize_angle(theta):
    """Wrap an angle to the range [-pi, pi)."""
    return (theta + np.pi) % (2 * np.pi) - np.pi

def inv_pose_matrix(X):
    R, t = X[:2, :2], X[:2, 2]
    X_inv = np.eye(3)
    X_inv[:2, :2] = R.T
    X_inv[:2, 2] = -R.T @ t
    return X_inv


def relative_pose(pose_i, pose_j):
    """Pose of j expressed in i's frame: t2v(X_i^-1 @ X_j)."""
    Xi, Xj = v2t(pose_i), v2t(pose_j)
    return t2v(inv_pose_matrix(Xi) @ Xj)


def scan_matching_odometry(scans, points):
    """scans:  list of Scan (for their wheel odometry)
    points: list of preprocessed point arrays, one per scan

    Returns an (N, 3) array with one estimated pose per scan.
    """