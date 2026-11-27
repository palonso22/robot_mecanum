"""Full SLAM: LiDAR odometry + pose graph + loop closure. No ROS.

Per scan:

1. The **front end** (lidar_odometry.py, Stage 2) estimates the pose by scan matching and
   decides whether this scan is a new keyframe.
2. Each new keyframe becomes a **node** of the pose graph (pose_graph.py), tied to the
   previous keyframe by a **sequential edge**: the relative pose the front end estimated, with
   its uncertainty (ICP covariance plus a floor when every scan since the last keyframe was
   matched; a looser, distance-based odometry uncertainty otherwise).
3. **Loop closure** (loop_closure.py) checks whether the new keyframe sees a place mapped long
   ago. Each accepted closure adds a robust edge, the graph is **optimised**, and the corrected
   keyframe poses are handed back to the front end, so it continues from the corrected pose.

Every scan's pose is also stored relative to the keyframe current at the time (`anchors`),
so the whole trajectory can be recomputed after later optimisations (`trajectory()`): what
the map looks like *now*, as opposed to what the robot believed while driving.
"""
from dataclasses import dataclass, field
import math

import numpy as np

from mecanum_slam.lidar_odometry import Config, LidarOdometry
from mecanum_slam.loop_closure import LoopCloser, LoopConfig
from mecanum_slam.pose_graph import PoseGraph
from mecanum_slam.se2 import compose, relative


@dataclass
class SlamConfig:
    front_end: Config = field(default_factory=Config)
    loop: LoopConfig = field(default_factory=LoopConfig)
    loop_closure: bool = True
    # Sequential edges, matched by ICP: ICP covariance + this floor (std per keyframe step).
    # Set from maze1_ideal against ground truth: 1.3 mm and 0.05° mean error per edge.
    icp_floor_xy: float = 0.003           # m
    icp_floor_theta: float = 0.001        # rad (0.06°)
    # Sequential edges with odometry: std = floor + k · distance (or rotation).
    odom_floor_xy: float = 0.01           # m
    odom_xy_per_m: float = 0.05
    odom_floor_theta: float = 0.005       # rad
    odom_theta_per_rad: float = 0.05
    odom_theta_per_m: float = 0.03        # rad per m driven (slip turns the robot)
    # Loop-closure edges: ICP covariance + this floor (measured: 0.9 mm, 0.03° mean error).
    loop_floor_xy: float = 0.005          # m
    loop_floor_theta: float = 0.002       # rad (0.11°)
    huber: float = 3.0                    # robust kernel knee for loop closures, in std


@dataclass
class SlamStep:
    pose: tuple            # map-frame estimate after this scan (and any optimisation)
    new_keyframe: bool
    matched: bool          # front end: ICP accepted
    closure: object = None  # LoopClosure accepted at this scan, if any
    optimised: bool = False


def to_frame(cov, yaw):
    """Rotate a 3×3 (x, y, θ) covariance from the map frame into a frame turned by `yaw`."""
    c, s = math.cos(yaw), math.sin(yaw)
    R = np.array([[c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]])
    return R @ cov @ R.T


def floor(xy, theta):
    return np.diag([xy ** 2, xy ** 2, theta ** 2])


class Slam:
    def __init__(self, config=None, initial_pose=(0.0, 0.0, 0.0)):
        self.config = config or SlamConfig()
        self.front = LidarOdometry(self.config.front_end, initial_pose)
        self.graph = PoseGraph()
        self.closer = LoopCloser(self.config.loop)
        self.closures = []          # accepted LoopClosure, in order
        self.attempts = []          # every verified candidate (accepted or not)
        self.anchors = []           # per scan: (keyframe index, pose relative to it)
        self.keyframe_scans = []    # per keyframe: index of the scan that made it
        self._all_matched = True    # every scan since the last keyframe was matched by ICP
        self._scan_count = 0

    @property
    def scans(self):
        """Keyframe scans (robot frame), in keyframe order."""
        return [pts for _, pts in self.front.keyframes]

    def _sequential_information(self, step, prev, cur):
        c = self.config
        if self._all_matched and step.covariance is not None:
            cov = to_frame(step.covariance, cur[2]) + floor(c.icp_floor_xy, c.icp_floor_theta)
        else:
            dx, dy, dth = relative(prev, cur)
            d = math.hypot(dx, dy)
            sxy = c.odom_floor_xy + c.odom_xy_per_m * d
            sth = c.odom_floor_theta + c.odom_theta_per_rad * abs(dth) + c.odom_theta_per_m * d
            cov = floor(sxy, sth)
        return np.linalg.inv(cov)

    def update(self, points, odom_pose):
        step = self.front.update(points, odom_pose)
        self._all_matched &= step.matched
        out = SlamStep(step.pose, step.new_keyframe, step.matched)
        k = len(self.front.keyframes) - 1
        if step.new_keyframe:
            self.graph.add_node(step.pose)
            if k > 0:
                # The front end's poses: after an optimisation they equal the graph's.
                prev = self.front.keyframes[k - 1][0]
                self.graph.add_edge(k - 1, k, relative(prev, step.pose),
                                    self._sequential_information(step, prev, step.pose))
            self.keyframe_scans.append(self._scan_count)
            self._all_matched = True
            if self.config.loop_closure:
                attempts, closure = self.closer.find(k, self.graph.poses, self.scans)
                self.attempts.extend(attempts)
                if closure is not None:
                    self._add_closure(closure)
                    out.closure, out.optimised = closure, True
        anchor = len(self.front.keyframes) - 1
        self.anchors.append((anchor, relative(self.front.keyframes[anchor][0], self.front.pose)))
        out.pose = self.front.pose
        self._scan_count += 1
        return out

    def _add_closure(self, closure):
        c = self.config
        cov = to_frame(closure.covariance, self.graph.poses[closure.k][2]) \
            + floor(c.loop_floor_xy, c.loop_floor_theta)
        self.graph.add_edge(closure.j, closure.k, closure.z, np.linalg.inv(cov), kind="loop",
                            robust=True)
        self.closures.append(closure)
        self.graph.optimize(huber=c.huber)
        self.front.move_keyframes(self.graph.poses)

    def trajectory(self):
        """Every scan's pose, recomputed from the current (optimised) keyframe poses."""
        return [compose(self.graph.poses[k], rel) for k, rel in self.anchors]
