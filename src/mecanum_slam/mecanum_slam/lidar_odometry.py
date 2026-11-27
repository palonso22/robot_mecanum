"""LiDAR odometry: track the robot's pose by matching each scan to recent keyframes. No ROS.

For every new scan:

1. **Predict** with wheel odometry: take how much odometry says the robot moved since the
   last scan, and apply that motion to our current pose estimate. Odometry is good over short
   distances; it only becomes wrong when its small errors pile up over a run.
2. **Correct** with ICP (icp.py): line the scan up with the walls of the recent keyframes,
   starting from the prediction.
3. **Check** the match: enough scan dots must have found a wall (`min_inlier_ratio`), they must
   sit close to it (`max_rmse`), and the correction must be plausible for one step
   (`max_correction_*`). If not (too few walls in view, a confusing place), keep the
   odometry prediction for this step instead of a bad match.
4. **Keyframe**: after moving `keyframe_distance` m or turning `keyframe_angle` rad since the
   last keyframe, store this scan (with its corrected pose) as a new keyframe. The reference
   for matching is the last `submap_keyframes` keyframes together: more wall than one scan,
   and drift only grows from keyframe to keyframe, not from scan to scan.

Without loop closure (Stage 3) the error still grows slowly over a long run; it grows much
less than with odometry alone.
"""
from dataclasses import dataclass, field
import math

import numpy as np

from mecanum_slam.icp import Reference, icp
from mecanum_slam.se2 import compose, relative, transform_points


@dataclass
class Config:
    keyframe_distance: float = 0.25        # m moved since the last keyframe
    keyframe_angle: float = 0.30           # rad turned since the last keyframe
    submap_keyframes: int = 10             # keyframes used as the matching reference
    min_inlier_ratio: float = 0.5
    max_rmse: float = 0.05                 # m
    max_correction_distance: float = 0.3   # m, per scan
    max_correction_angle: float = 0.3      # rad, per scan
    icp: dict = field(default_factory=dict)  # extra arguments for icp.icp()


@dataclass
class Step:
    pose: tuple                            # estimated robot pose in the map frame
    matched: bool                          # True: ICP accepted; False: odometry prediction kept
    reason: str                            # why a match was rejected ('' when matched)
    new_keyframe: bool
    inlier_ratio: float = float("nan")
    rmse: float = float("nan")


def scan_points(ranges, angles, range_min, range_max, mount):
    """Scan → points (N×2) in the robot frame. `mount` = LiDAR pose on the robot.
    Rays outside [range_min, range_max) carry no wall and are dropped."""
    ranges = np.asarray(ranges, dtype=float)
    ok = np.isfinite(ranges) & (ranges >= range_min) & (ranges < range_max)
    xy = np.column_stack((ranges[ok] * np.cos(angles[ok]), ranges[ok] * np.sin(angles[ok])))
    return transform_points(mount, xy)


class LidarOdometry:
    def __init__(self, config=None, initial_pose=(0.0, 0.0, 0.0)):
        self.config = config or Config()
        self.initial_pose = tuple(initial_pose)
        self.pose = None
        self.last_odom = None
        self.keyframes = []                # [(pose, points in robot frame)]
        self.reference = None

    def _add_keyframe(self, points):
        self.keyframes.append((self.pose, points))
        recent = self.keyframes[-self.config.submap_keyframes:]
        world = np.vstack([transform_points(pose, pts) for pose, pts in recent])
        self.reference = Reference(world)

    def update(self, points, odom_pose):
        """One scan (`points` in the robot frame) with the odometry pose at the same time."""
        c = self.config
        if self.pose is None:                       # first scan: it defines the map
            self.pose, self.last_odom = self.initial_pose, tuple(odom_pose)
            self._add_keyframe(points)
            return Step(self.pose, False, "first scan", True)

        motion = relative(self.last_odom, odom_pose)
        self.last_odom = tuple(odom_pose)
        predicted = compose(self.pose, motion)

        reason = ""
        result = None
        if self.reference is None or len(self.reference) < 30 or len(points) < 30:
            reason = "too few points"
        else:
            result = icp(points, self.reference, predicted, **c.icp)
            dx, dy, dth = relative(predicted, result.pose)
            if result.inlier_ratio < c.min_inlier_ratio:
                reason = f"inliers {result.inlier_ratio:.2f}"
            elif result.rmse > c.max_rmse:
                reason = f"rmse {result.rmse:.3f}"
            elif math.hypot(dx, dy) > c.max_correction_distance:
                reason = f"correction {math.hypot(dx, dy):.2f} m"
            elif abs(dth) > c.max_correction_angle:
                reason = f"correction {math.degrees(dth):.0f} deg"
        self.pose = predicted if reason else result.pose

        kx, ky, kth = relative(self.keyframes[-1][0], self.pose)
        new_keyframe = (math.hypot(kx, ky) >= c.keyframe_distance
                        or abs(kth) >= c.keyframe_angle)
        if new_keyframe:
            self._add_keyframe(points)
        return Step(self.pose, not reason, reason, new_keyframe,
                    result.inlier_ratio if result else float("nan"),
                    result.rmse if result else float("nan"))
