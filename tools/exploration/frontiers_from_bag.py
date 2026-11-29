#!/usr/bin/env python3
"""Stage 5b: frontier detection on real SLAM maps, offline.

    python3 tools/exploration/frontiers_from_bag.py bags/<run> [--at 0.1 0.25 0.5 1.0]
                                                    [--out image.png]

Replays the recording through our SLAM (mecanum_slam.slam.Slam, ICP front end, as
slam_from_bag.py does) and stops at the given fractions of the run. At each stop it builds
the map the way slam_node publishes it (keyframe scans at their current poses, values
-1 / 0-100), runs sar_exploration.frontiers.find_frontiers from the robot's SLAM pose and
draws:

- the map (white free, black wall, grey unknown), cells the robot centre may occupy (light
  blue), the robot (blue dot) and the trajectory so far;
- every kept frontier cluster in its own colour with its rank, dropped small ones in grey;
- the best goal (red star) and its driving distance.

The map at 100 % of a run that covered the whole maze should leave no reachable frontier.
Writes <run>/frontiers.png (or --out) and prints a table. Needs ROS 2 sourced (rosbag2),
mecanum_slam and sar_exploration on the path (`source install/setup.bash`).
"""
import argparse
import os
import sys
import time

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(REPO, "tools", "eval"))

from bag_reader import read_odometry, read_scans, read_static_transform, run_info  # noqa: E402
from trajectory import interpolate  # noqa: E402

from mecanum_slam.grid import OccupancyGrid  # noqa: E402
from mecanum_slam.lidar_odometry import scan_points  # noqa: E402
from mecanum_slam.se2 import compose  # noqa: E402
from mecanum_slam.slam import Slam  # noqa: E402
from sar_exploration.frontiers import FrontierConfig, find_frontiers  # noqa: E402


def node_map(slam, ranges, angles, range_min, range_max, mount):
    """The map as slam_node publishes it: (int8 grid, resolution, origin)."""
    grid = OccupancyGrid(resolution=0.05)
    for pose, k in zip(slam.graph.poses, slam.keyframe_scans):
        grid.integrate(compose(pose, mount), ranges[k], angles, range_min, range_max)
    data = np.rint(grid.probability() * 100).astype(np.int16)
    data[~grid.observed()] = -1
    return data, grid.res, grid.origin


def draw(ax, data, res, origin, result, trail, robot, title):
    h, w = data.shape
    extent = (origin[0], origin[0] + w * res, origin[1], origin[1] + h * res)
    img = np.full(data.shape, 0.6)                       # unknown: grey
    known = data >= 0
    img[known] = 1.0 - data[known] / 100.0               # free white, wall black
    ax.imshow(img, cmap="gray", vmin=0, vmax=1, origin="lower", extent=extent,
              interpolation="nearest")
    passable = np.ma.masked_where(~result.passable, np.ones(data.shape))
    ax.imshow(passable, cmap="Blues", vmin=0, vmax=3, alpha=0.35, origin="lower",
              extent=extent, interpolation="nearest")
    kept = np.zeros(data.shape, dtype=bool)
    colors = plt.cm.tab10(np.arange(10))
    for rank, f in enumerate(result.frontiers):
        kept[f.cells[:, 0], f.cells[:, 1]] = True
        x = origin[0] + (f.cells[:, 1] + 0.5) * res
        y = origin[1] + (f.cells[:, 0] + 0.5) * res
        c = colors[rank % 10] if f.reachable else (0.5, 0.0, 0.5, 1.0)
        ax.scatter(x, y, s=3, color=c, marker="s", linewidths=0)
        ax.annotate(str(rank + 1) if f.reachable else "x", f.centroid, color=c,
                    fontsize=8, ha="center", va="center", weight="bold",
                    xytext=(6, 6), textcoords="offset points")
    dropped = result.frontier_mask & ~kept
    di, dj = np.nonzero(dropped)
    ax.scatter(origin[0] + (dj + 0.5) * res, origin[1] + (di + 0.5) * res, s=2,
               color="0.4", marker="s", linewidths=0)
    ax.plot(trail[:, 0], trail[:, 1], color="tab:blue", lw=0.8, alpha=0.7)
    ax.plot(*robot[:2], "o", color="tab:blue", ms=6)
    best = result.best
    if best is not None:
        ax.plot(*best.goal, "*", color="red", ms=14, mec="k", mew=0.6)
    ax.set_title(title, fontsize=9)
    ax.set_aspect("equal")
    ax.set_xlim(extent[0] + 1.5, extent[1] - 1.5)        # trim the grid's unknown margin
    ax.set_ylim(extent[2] + 1.5, extent[3] - 1.5)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("run")
    parser.add_argument("--at", type=float, nargs="+", default=[0.1, 0.25, 0.5, 1.0],
                        help="fractions of the run's scans to stop at")
    parser.add_argument("--base-frame", default="base_footprint")
    parser.add_argument("--out")
    args = parser.parse_args(argv)

    info = run_info(args.run)
    stamps, ranges, angles, range_min, range_max, laser_frame = read_scans(args.run)
    mount = read_static_transform(args.run, args.base_frame, laser_frame)
    trajs = read_odometry(args.run, ["/odom", "/ground_truth/odom"])
    gt, odom = trajs["/ground_truth/odom"], trajs["/odom"]
    inside = (stamps >= max(gt.t[0], odom.t[0])) & (stamps <= min(gt.t[-1], odom.t[-1]))
    stamps, ranges = stamps[inside], ranges[inside]
    odom_at = interpolate(odom, stamps)
    gt_at = interpolate(gt, stamps)
    slam = Slam(initial_pose=(gt_at.x[0], gt_at.y[0], gt_at.yaw[0]))

    stops = sorted({min(len(stamps), max(1, int(round(a * len(stamps))))) for a in args.at})
    cfg = FrontierConfig()
    poses, rows = [], []
    fig, axes = plt.subplots(1, len(stops), figsize=(4.6 * len(stops), 4.8), squeeze=False)
    for k in range(len(stamps)):
        step = slam.update(scan_points(ranges[k], angles, range_min, range_max, mount),
                           (odom_at.x[k], odom_at.y[k], odom_at.yaw[k]))
        poses.append(step.pose)
        if k + 1 not in stops:
            continue
        data, res, origin = node_map(slam, ranges, angles, range_min, range_max, mount)
        t0 = time.monotonic()
        result = find_frontiers(data, res, origin, step.pose[:2], cfg)
        ms = 1000 * (time.monotonic() - t0)
        best = result.best
        frac = (k + 1) / len(stamps)
        reachable = sum(f.reachable for f in result.frontiers)
        rows.append((frac, stamps[k] - stamps[0], len(result.frontiers), reachable,
                     best, ms, data.shape))
        title = (f"{100 * frac:.0f} % ({stamps[k] - stamps[0]:.0f} s): "
                 f"{len(result.frontiers)} frontiers, {reachable} reachable\n"
                 + (f"best: size {best.size:.2f} m, {best.distance:.2f} m away"
                    if best else "no reachable frontier: mapping complete"))
        draw(axes[0, stops.index(k + 1)], data, res, origin, result, np.array(poses),
             step.pose, title)

    name = info.get("name", os.path.basename(os.path.normpath(args.run)))
    fig.suptitle(f"{name}: frontiers on the SLAM map (red star = chosen goal; "
                 "grey = dropped as too small; x = unreachable)", fontsize=10)
    fig.tight_layout()
    out = args.out or os.path.join(args.run, "frontiers.png")
    fig.savefig(out, dpi=130)
    print(f"{name}")
    print(f"{'at':>5} {'time':>6} {'frontiers':>9} {'reachable':>9} {'best size':>9} "
          f"{'distance':>8} {'ms':>6}  grid")
    for frac, t, n, r, best, ms, shape in rows:
        size = f"{best.size:.2f}" if best else "-"
        dist = f"{best.distance:.2f}" if best else "-"
        print(f"{100 * frac:4.0f}% {t:5.0f}s {n:9d} {r:9d} {size:>9} {dist:>8} {ms:6.1f}  "
              f"{shape[1]}x{shape[0]}")
    print(f"image: {out}")


if __name__ == "__main__":
    main()
