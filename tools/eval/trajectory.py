"""2D trajectory metrics: how far an estimated trajectory is from the ground truth. No ROS.

Definitions (as in the SLAM literature, e.g. the TUM RGB-D benchmark, restricted to 2D):

- **Association**: the estimate and the truth are sampled at different times, so the truth
  is interpolated at the estimate's timestamps (linear in x, y; shortest arc in yaw).
- **Alignment**: the estimate lives in its own frame (`odom` starts where the robot
  started; the truth is in `world`), so a rigid transform (rotation + translation, no scale)
  is applied to the estimate before comparing:
    - `first`: make the first poses coincide. The error then grows from 0 and its final
      value is the *drift* accumulated over the run. Use it to read "how lost did it get".
    - `best`: the least-squares rigid fit over the whole run (2D Kabsch/Umeyama). Spreads
      the error over the run; the standard ATE alignment for comparing SLAM systems.
- **ATE** (absolute trajectory error): position error of each aligned pose; summarised as
  RMSE, mean, max, and the final error.
- **RPE** (relative pose error): for every pair of poses `delta_m` metres of travel apart,
  compare the motion between them in the estimate and in the truth. Independent of the
  alignment and of where the error happened; measures local drift (error per metre).
"""
import math
from dataclasses import dataclass

import numpy as np


def wrap(angle):
    """Angle(s) to (-pi, pi]."""
    return np.arctan2(np.sin(angle), np.cos(angle))


@dataclass
class Trajectory:
    """Poses (x, y, yaw) at times t (seconds), sorted by time, no repeated stamps."""
    t: np.ndarray
    x: np.ndarray
    y: np.ndarray
    yaw: np.ndarray

    def __post_init__(self):
        t = np.asarray(self.t, dtype=float)
        order = np.argsort(t, kind="stable")
        t = t[order]
        keep = np.concatenate(([True], np.diff(t) > 0)) if len(t) else np.zeros(0, bool)
        self.t = t[keep]
        self.x = np.asarray(self.x, dtype=float)[order][keep]
        self.y = np.asarray(self.y, dtype=float)[order][keep]
        self.yaw = wrap(np.asarray(self.yaw, dtype=float)[order][keep])

    def __len__(self):
        return len(self.t)

    @property
    def xy(self):
        return np.column_stack((self.x, self.y))

    def path_length(self):
        """Cumulative distance travelled at each pose (starts at 0)."""
        steps = np.hypot(np.diff(self.x), np.diff(self.y))
        return np.concatenate(([0.0], np.cumsum(steps)))


def interpolate(traj, stamps):
    """`traj` evaluated at `stamps` (which must lie within its time span)."""
    stamps = np.asarray(stamps, dtype=float)
    yaw = np.unwrap(traj.yaw)
    return Trajectory(stamps, np.interp(stamps, traj.t, traj.x),
                      np.interp(stamps, traj.t, traj.y), np.interp(stamps, traj.t, yaw))


def associate(est, gt):
    """Estimate poses inside the truth's time span, and the truth interpolated at them."""
    if len(est) == 0 or len(gt) < 2:
        raise ValueError("need at least one estimate pose and two ground-truth poses")
    inside = (est.t >= gt.t[0]) & (est.t <= gt.t[-1])
    if not inside.any():
        raise ValueError("estimate and ground truth do not overlap in time")
    est_in = Trajectory(est.t[inside], est.x[inside], est.y[inside], est.yaw[inside])
    return est_in, interpolate(gt, est_in.t)


def transform(traj, theta, tx, ty):
    """Apply the rigid transform (rotate by theta, then translate) to every pose."""
    c, s = math.cos(theta), math.sin(theta)
    return Trajectory(traj.t, c * traj.x - s * traj.y + tx, s * traj.x + c * traj.y + ty,
                      traj.yaw + theta)


def align_first(est, gt):
    """(theta, tx, ty) that moves the first estimate pose onto the first truth pose."""
    theta = float(wrap(gt.yaw[0] - est.yaw[0]))
    c, s = math.cos(theta), math.sin(theta)
    return (theta, gt.x[0] - (c * est.x[0] - s * est.y[0]),
            gt.y[0] - (s * est.x[0] + c * est.y[0]))


def align_best(est, gt):
    """(theta, tx, ty) minimising sum |R p_est + t - p_gt|^2 (2D Kabsch, no scale).

    With the centred points a = p_est - mean, b = p_gt - mean, the optimal rotation angle is
    atan2(sum(a_x b_y - a_y b_x), sum(a_x b_x + a_y b_y)); the translation then maps the
    estimate's centroid onto the truth's.
    """
    a = est.xy - est.xy.mean(axis=0)
    b = gt.xy - gt.xy.mean(axis=0)
    theta = math.atan2(float(np.sum(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0])),
                       float(np.sum(a[:, 0] * b[:, 0] + a[:, 1] * b[:, 1])))
    c, s = math.cos(theta), math.sin(theta)
    mx, my = est.xy.mean(axis=0)
    gx, gy = gt.xy.mean(axis=0)
    return theta, gx - (c * mx - s * my), gy - (s * mx + c * my)


ALIGNMENTS = {"first": align_first, "best": align_best}


def ate(est, gt, align="first"):
    """Absolute trajectory error. Returns a dict of metrics plus the aligned estimate."""
    est, gt = associate(est, gt)
    if align != "none":
        est = transform(est, *ALIGNMENTS[align](est, gt))
    err = np.hypot(est.x - gt.x, est.y - gt.y)
    yaw_err = np.abs(wrap(est.yaw - gt.yaw))
    distance = float(gt.path_length()[-1])
    return {
        "align": align,
        "samples": len(err),
        "duration_s": float(gt.t[-1] - gt.t[0]),
        "distance_m": distance,
        "rmse_m": float(np.sqrt(np.mean(err ** 2))),
        "mean_m": float(np.mean(err)),
        "max_m": float(np.max(err)),
        "final_m": float(err[-1]),
        "final_pct_of_distance": float(100.0 * err[-1] / distance) if distance > 0 else math.nan,
        "yaw_rmse_deg": float(np.degrees(np.sqrt(np.mean(yaw_err ** 2)))),
        "final_yaw_deg": float(np.degrees(yaw_err[-1])),
        "errors_m": err,
        "path_length_m": gt.path_length(),
        "aligned": est,
        "truth": gt,
    }


def _relative(x0, y0, yaw0, x1, y1, yaw1):
    """Pose 1 expressed in the frame of pose 0 (arrays allowed)."""
    dx, dy = x1 - x0, y1 - y0
    c, s = np.cos(yaw0), np.sin(yaw0)
    return c * dx + s * dy, -s * dx + c * dy, wrap(yaw1 - yaw0)


def rpe(est, gt, delta_m=1.0):
    """Relative pose error over every segment of `delta_m` metres travelled (by the truth).

    For each pose i, j is the first pose at least `delta_m` further along the true path.
    The motion i -> j is computed in the truth and in the estimate; the error is the
    difference of the two motions, as a translation (m) and a rotation (deg).
    """
    est, gt = associate(est, gt)
    dist = gt.path_length()
    i = np.arange(len(dist))
    j = np.searchsorted(dist, dist + delta_m)
    valid = j < len(dist)
    i, j = i[valid], j[valid]
    if len(i) == 0:
        raise ValueError(f"trajectory shorter than delta_m = {delta_m} m")
    gdx, gdy, gdyaw = _relative(gt.x[i], gt.y[i], gt.yaw[i], gt.x[j], gt.y[j], gt.yaw[j])
    edx, edy, edyaw = _relative(est.x[i], est.y[i], est.yaw[i],
                                est.x[j], est.y[j], est.yaw[j])
    # Error motion = inverse(true motion) composed with estimated motion.
    tx, ty, tyaw = _relative(gdx, gdy, gdyaw, edx, edy, edyaw)
    trans = np.hypot(tx, ty)
    rot = np.degrees(np.abs(tyaw))
    seg = dist[j] - dist[i]                 # actual segment length (>= delta_m)
    return {
        "delta_m": delta_m,
        "segments": int(len(i)),
        "trans_rmse_m": float(np.sqrt(np.mean(trans ** 2))),
        "trans_pct": float(100.0 * np.mean(trans / seg)),
        "rot_deg_per_m": float(np.mean(rot / seg)),
    }
