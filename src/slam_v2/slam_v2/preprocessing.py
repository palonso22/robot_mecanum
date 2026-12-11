"""Step 1 of the SLAM system: load 2D LiDAR scans and clean them up for ICP.

Pipeline for each scan:
    raw ranges --(filter_ranges)--> valid ranges
               --(ranges_to_points)--> 2D points in the robot frame
               --(voxel_downsample)--> evenly spaced points
               --(remove_isolated)--> points without lonely outliers
"""
from dataclasses import dataclass

import numpy as np
from scipy.spatial import cKDTree


@dataclass
class Scan:
    ranges: np.ndarray      # (N,) range readings in meters
    angles: np.ndarray      # (N,) beam angles in radians, in the robot frame
    odom: np.ndarray        # (3,) odometry pose (x, y, theta) when the scan was taken
    timestamp: float


# ---------------------------------------------------------------------------
# Loading
# ---------------------------------------------------------------------------
def parse_carmen_log(path, fov=np.pi, start_angle=-np.pi / 2):
    """Read FLASER lines from a CARMEN log (e.g. the Intel Research Lab dataset).

    Line format:
        FLASER n r_1 ... r_n x y theta odom_x odom_y odom_theta timestamp host logger_ts
    The beams are assumed to cover `fov` radians starting at `start_angle`.
    """
    scans = []
    with open(path) as f:
        for line in f:
            if not line.startswith("FLASER"):
                continue
            tok = line.split()
            n = int(tok[1])
            ranges = np.array(tok[2:2 + n], dtype=float)
            rest = tok[2 + n:]
            odom = np.array(rest[3:6], dtype=float)   # odometry pose
            timestamp = float(rest[6])
            angles = start_angle + np.arange(n) * (fov / n)
            scans.append(Scan(ranges, angles, odom, timestamp))
    return scans


# ---------------------------------------------------------------------------
# Cleaning
# ---------------------------------------------------------------------------
def filter_ranges(ranges, min_range=0.1, max_range=30.0):
    """Mask of valid readings.

    - Too short: reflections on the robot itself, or noise.
    - Too long / at max range: usually "no return" (open space), not a real surface.
    - NaN / inf: driver errors.
    """
    r = np.asarray(ranges)
    return np.isfinite(r) & (r > min_range) & (r < max_range)


def ranges_to_points(ranges, angles):
    """Polar (range, angle) -> Cartesian (x, y) in the robot frame.

    x points forward, y points left (the same frame as the exercises).
    """
    return np.column_stack((ranges * np.cos(angles), ranges * np.sin(angles)))


def voxel_downsample(points, voxel=0.05):
    """Replace all points inside each voxel (grid cell) by their average.

    Why: a LiDAR gives many points close to the sensor and few far away.
    Downsampling makes the density uniform, so ICP doesn't over-weight the
    nearby walls, and it makes ICP much faster.
    """
    if len(points) == 0:
        return points
    cells = np.floor(points / voxel).astype(np.int64)
    # Group points by cell: `inverse` tells which unique cell each point belongs to
    _, inverse, counts = np.unique(cells, axis=0, return_inverse=True, return_counts=True)
    inverse = inverse.ravel()
    sums = np.zeros((len(counts), 2))
    np.add.at(sums, inverse, points)
    return sums / counts[:, None]


def remove_isolated(points, radius=0.2, min_neighbors=2):
    """Remove points with fewer than `min_neighbors` other points within `radius`.

    Why: isolated points are usually noise (dust, rain, mixed pixels at edges)
    and can pull ICP toward wrong matches.
    """
    if len(points) == 0:
        return points
    tree = cKDTree(points)
    # query_ball_point counts the point itself, hence the +1
    n_neighbors = np.array([len(idx) for idx in tree.query_ball_point(points, radius)])
    return points[n_neighbors >= min_neighbors + 1]



def is_usable(points, min_points=50):
    """True if the scan has enough points for a reliable ICP match."""
    return len(points) >= min_points



def estimate_normals(points, k=6):
    """Return an (N, 2) array with the unit normal of each point."""
    if len(points) == 0:
        return points

    k = min(k, len(points))
    tree = cKDTree(points)
    _, idx = tree.query(points, k=k)

    normals = np.zeros((len(points), 2))
    
    for i in range(len(idx)):
        neighbors= points[idx[i]]
        cov = np.cov(neighbors, rowvar=False)
        _, eigenvectors = np.linalg.eigh(cov)
        normals[i] = eigenvectors[:, 0]


    return normals




def preprocess_scan(scan, min_range=0.1, max_range=30.0, voxel=0.05,
                    outlier_radius=0.2, min_neighbors=2):
    """Full pipeline: raw scan -> clean 2D points for ICP (robot frame)."""
    valid = filter_ranges(scan.ranges, min_range, max_range)
    points = ranges_to_points(scan.ranges[valid], scan.angles[valid])
    points = voxel_downsample(points, voxel)
    points = remove_isolated(points, outlier_radius, min_neighbors)
    return points