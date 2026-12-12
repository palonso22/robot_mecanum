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