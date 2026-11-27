"""2D rigid poses (x, y, yaw). No ROS.

A pose `a = (x, y, yaw)` maps points from its own frame to the parent frame:
p_parent = R(yaw) p + (x, y). `compose(a, b)` is "b expressed in a's frame, put into a's
parent" (the usual a ⊕ b), so robot-in-world ⊕ laser-in-robot = laser-in-world.
"""
import math

import numpy as np


def wrap(angle):
    """Angle(s) to (-pi, pi]."""
    return np.arctan2(np.sin(angle), np.cos(angle))


def compose(a, b):
    """a ⊕ b for poses (x, y, yaw)."""
    ax, ay, ath = a
    bx, by, bth = b
    c, s = math.cos(ath), math.sin(ath)
    return (ax + c * bx - s * by, ay + s * bx + c * by, float(wrap(ath + bth)))


def transform_points(pose, xy):
    """Points (N×2) from the pose's frame to its parent frame."""
    x, y, th = pose
    c, s = math.cos(th), math.sin(th)
    xy = np.asarray(xy, dtype=float)
    return np.column_stack((x + c * xy[:, 0] - s * xy[:, 1], y + s * xy[:, 0] + c * xy[:, 1]))
