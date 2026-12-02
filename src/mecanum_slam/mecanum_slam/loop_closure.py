"""Loop closure: recognise that the robot is back in a place it mapped earlier. No ROS.

For every new keyframe k:

1. **Candidates:** old keyframes j at least `min_index_gap` keyframes back (recent ones are
   already tied to k by the front end) whose estimated pose is within `search_radius` m of
   k's. The nearest few, spread out along the old path, are tried.
2. **Reference:** the scan of keyframe j (`submap_half` = 0), or of keyframes j−h … j+h at
   their current estimates. One scan is the default: a 360° scan of the maze is enough, and
   neighbours placed by a drifting estimate smear the reference (seen with the odometry-only
   front end: closures off by 3–6°).
3. **Correlative search:** the current estimate of k can be far off (that's the drift we want
   to fix, and where ICP alone would fall into a wrong minimum). So first try every pose in a
   window around it: shifts every `xy_step` m within ±`search_xy`, rotations every
   `theta_step` rad within ±`search_theta`. Each pose is scored by how many scan dots land
   near reference dots (a lookup in a blurred grid of the reference, 1 = on a wall,
   falling off as exp(−d²/2σ²)). Cheap enough to try ~70 000 poses.
4. **Ambiguity check:** a maze repeats itself. If a pose more than `ambiguity_distance` m
   away scores almost as well (ratio > `max_ambiguity`), we can't tell which is right: reject.
5. **ICP refine** from the best pose, then accept only if the match is good (inliers, RMSE)
   and well constrained in every direction (a corridor can't say where along it you are).
   The inlier threshold is what stops **aliasing**: when the true place is outside the search
   window, the search can land on a look-alike spot one maze cell (1 m) away. Such a spot
   only partly matches: on maze1_stress_bias every wrong closure had ≤ 83 % inliers, the
   correct ones mostly ≥ 95 %. Hence `min_inlier_ratio` = 0.9.

The accepted measurement is the pose of k as seen from j, with the ICP covariance, which
becomes a loop-closure edge in the pose graph.
"""
from dataclasses import dataclass
import math

import numpy as np
from scipy import ndimage

from mecanum_slam.icp import Reference, neighbours_for, icp
from mecanum_slam.se2 import relative, transform_points


@dataclass
class LoopConfig:
    min_index_gap: int = 20            # keyframes back (≈ 5 m at 0.25 m per keyframe)
    search_radius: float = 2.0         # m, candidate distance from the current estimate
    max_candidates: int = 2
    candidate_spacing: int = 10        # keyframes between two candidates of one attempt
    submap_half: int = 0               # reference = keyframes j−h … j+h (0: only j)
    search_xy: float = 1.0             # m
    xy_step: float = 0.05              # m (also the score grid's resolution)
    search_theta: float = 0.35         # rad (20°)
    theta_step: float = math.radians(1.0)
    sigma: float = 0.05                # m, blur of the score grid
    max_scan_points: int = 300         # scan dots used in the search (subsampled)
    min_score: float = 0.6             # mean score of the best pose (1 = every dot on a wall)
    ambiguity_distance: float = 0.3    # m
    max_ambiguity: float = 0.9         # second-best (far) score / best score
    min_inlier_ratio: float = 0.9      # ICP; rejects maze aliasing (see step 5)
    max_rmse: float = 0.03             # m
    max_std_xy: float = 0.01           # m, worst-direction ICP standard deviation
    max_std_theta: float = 0.01        # rad


@dataclass
class LoopClosure:
    j: int                 # old keyframe
    k: int                 # new keyframe
    z: tuple               # pose of k seen from j
    covariance: np.ndarray  # 3×3 in the map frame (from ICP)
    score: float
    ambiguity: float
    inlier_ratio: float
    rmse: float


@dataclass
class Attempt:
    """One verified candidate, accepted or not (for logs and tuning)."""
    j: int
    k: int
    accepted: bool
    reason: str
    score: float = float("nan")
    ambiguity: float = float("nan")
    inlier_ratio: float = float("nan")
    rmse: float = float("nan")


class ScoreGrid:
    """Blurred image of reference dots: value 1 on a dot, exp(−d²/2σ²) at distance d."""

    def __init__(self, points, res, sigma, margin):
        lo = points.min(axis=0) - margin
        hi = points.max(axis=0) + margin
        self.res, self.origin = res, lo
        shape = (int(math.ceil((hi[1] - lo[1]) / res)) + 1,
                 int(math.ceil((hi[0] - lo[0]) / res)) + 1)
        hit = np.zeros(shape, dtype=bool)
        i, j = self.cells(points)
        hit[i, j] = True
        d = ndimage.distance_transform_edt(~hit) * res
        self.values = np.exp(-0.5 * (d / sigma) ** 2)

    def cells(self, xy):
        j = np.floor((xy[:, 0] - self.origin[0]) / self.res).astype(np.int64)
        i = np.floor((xy[:, 1] - self.origin[1]) / self.res).astype(np.int64)
        return i, j


def correlative_search(scan, reference_points, guess, cfg):
    """Best pose in the window around `guess`, its score, and the ambiguity ratio."""
    if len(scan) > cfg.max_scan_points:
        scan = scan[np.linspace(0, len(scan) - 1, cfg.max_scan_points).astype(int)]
    n = int(round(cfg.search_xy / cfg.xy_step))
    reach = np.max(np.hypot(scan[:, 0], scan[:, 1]))
    grid = ScoreGrid(reference_points, cfg.xy_step, cfg.sigma,
                     margin=cfg.search_xy + reach + cfg.xy_step)
    offsets = np.arange(-n, n + 1)
    thetas = guess[2] + np.arange(-cfg.search_theta, cfg.search_theta + 1e-9, cfg.theta_step)
    h, w = grid.values.shape
    scores = np.empty((len(thetas), len(offsets), len(offsets)))   # θ × dy × dx
    for a, th in enumerate(thetas):
        world = transform_points((guess[0], guess[1], th), scan)
        i, j = grid.cells(world)
        ii = np.clip(i[:, None, None] + offsets[None, :, None], 0, h - 1)
        jj = np.clip(j[:, None, None] + offsets[None, None, :], 0, w - 1)
        scores[a] = grid.values[ii, jj].mean(axis=0)
    a, b, c = np.unravel_index(np.argmax(scores), scores.shape)
    best = scores[a, b, c]
    # Ambiguity: best score among translations far from the winner (any rotation).
    dy = (offsets[:, None] - offsets[b]) * cfg.xy_step
    dx = (offsets[None, :] - offsets[c]) * cfg.xy_step
    far = np.hypot(dx, dy) > cfg.ambiguity_distance
    second = scores[:, far].max() if far.any() else 0.0
    pose = (guess[0] + offsets[c] * cfg.xy_step, guess[1] + offsets[b] * cfg.xy_step,
            float(thetas[a]))
    return pose, float(best), float(second / best) if best > 0 else 1.0


class LoopCloser:
    def __init__(self, config=None):
        self.config = config or LoopConfig()

    def candidates(self, k, poses):
        """Old keyframes to try for keyframe k, nearest first, spread along the path."""
        c = self.config
        last = k - c.min_index_gap
        if last < 0:
            return []
        old = np.array(poses[:last + 1])
        d = np.hypot(old[:, 0] - poses[k][0], old[:, 1] - poses[k][1])
        chosen = []
        for j in np.argsort(d):
            if d[j] > c.search_radius or len(chosen) == c.max_candidates:
                break
            if all(abs(int(j) - q) >= c.candidate_spacing for q in chosen):
                chosen.append(int(j))
        return chosen

    def verify(self, j, k, poses, scans):
        """Try to match keyframe k (`scans[k]`, robot frame) against the map around j."""
        c = self.config
        lo, hi = max(0, j - c.submap_half), min(k - c.min_index_gap // 2, j + c.submap_half)
        reference_points = np.vstack([transform_points(poses[q], scans[q])
                                      for q in range(lo, hi + 1)])
        scan = scans[k]
        pose, score, ambiguity = correlative_search(scan, reference_points, poses[k], c)
        attempt = Attempt(j, k, False, "", score, ambiguity)
        if score < c.min_score:
            attempt.reason = f"score {score:.2f}"
            return attempt, None
        if ambiguity > c.max_ambiguity:
            attempt.reason = f"ambiguous {ambiguity:.2f}"
            return attempt, None
        reference = Reference(reference_points, neighbours_for(hi - lo + 1))
        if len(reference) < 30:
            attempt.reason = "reference too small"
            return attempt, None
        # Plain least squares here, without the front end's normal check and robust weights:
        # a maze look-alike (corridors 1.4 m apart, maze_1) fits most of the scan, and only
        # the few dots that don't fit tell it apart. The guards would push those dots aside
        # and the look-alike would pass the inlier and rmse checks below (3 wrong closures,
        # 0.7 m error, before this).
        result = icp(scan, reference, pose, normal_check_deg=None, huber=None)
        attempt.inlier_ratio, attempt.rmse = result.inlier_ratio, result.rmse
        cov = result.covariance
        std_xy = math.sqrt(max(np.linalg.eigvalsh(cov[:2, :2]).max(), 0.0)) \
            if np.all(np.isfinite(cov)) else math.inf
        std_th = math.sqrt(max(cov[2, 2], 0.0)) if np.isfinite(cov[2, 2]) else math.inf
        if result.inlier_ratio < c.min_inlier_ratio:
            attempt.reason = f"inliers {result.inlier_ratio:.2f}"
        elif result.rmse > c.max_rmse:
            attempt.reason = f"rmse {result.rmse:.3f}"
        elif std_xy > c.max_std_xy or std_th > c.max_std_theta:
            attempt.reason = f"unconstrained (std {std_xy:.3f} m, {std_th:.3f} rad)"
        elif math.hypot(result.pose[0] - pose[0], result.pose[1] - pose[1]) > 2 * c.xy_step:
            attempt.reason = "ICP left the search peak"
        if attempt.reason:
            return attempt, None
        attempt.accepted = True
        closure = LoopClosure(j, k, relative(poses[j], result.pose), cov, score, ambiguity,
                              result.inlier_ratio, result.rmse)
        return attempt, closure

    def find(self, k, poses, scans):
        """Attempts for keyframe k and the first accepted closure (or None)."""
        attempts = []
        for j in self.candidates(k, poses):
            attempt, closure = self.verify(j, k, poses, scans)
            attempts.append(attempt)
            if closure is not None:
                return attempts, closure
        return attempts, None
