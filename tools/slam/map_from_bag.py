#!/usr/bin/env python3
"""Stage 1: build occupancy maps from a recorded run with known poses, and score them.

    python3 tools/slam/map_from_bag.py bags/<run> [--reference <map.yaml>] [--out map.png]

From the same scans it builds two maps:

- **ground-truth poses** (`/ground_truth/odom`): what a perfect pose estimate gives. Shows
  the best the mapping alone can do.
- **odometry poses** (`/odom`): what wheel odometry gives. Its drift smears and doubles the
  walls; that is the problem SLAM (Stages 2-3) has to fix.

The odometry trajectory lives in `odom`, which starts where the robot started; it is put in
the world frame by matching its first pose to the ground truth's (the start pose is the only
ground truth it uses), so both maps can be compared with the world's true map.

Each map is scored with tools/eval/map_quality.py against the world's Nav2 map
(default: src/yahboom_rosmaster_gazebo/maps/<world>.yaml, world from <run>/run.yaml) and
drawn side by side with the true walls overlaid; the scores are in each panel's title.
The image goes to <run>/stage1_map.png unless --out is given.

Needs ROS 2 sourced (rosbag2) and the mecanum_slam package (installed workspace).
"""
import argparse
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(REPO, "tools", "eval"))

from bag_reader import read_odometry, read_scans, read_static_transform, run_info  # noqa: E402
from map_quality import load_nav2_map, score  # noqa: E402
from trajectory import align_first, associate, interpolate, transform  # noqa: E402

from mecanum_slam.grid import OccupancyGrid  # noqa: E402
from mecanum_slam.se2 import compose  # noqa: E402


def build_map(stamps, ranges, angles, range_min, range_max, poses, mount):
    """Integrate every scan at its robot pose (Trajectory sampled at `stamps`)."""
    grid = OccupancyGrid()
    for k in range(len(stamps)):
        robot = (poses.x[k], poses.y[k], poses.yaw[k])
        grid.integrate(compose(robot, mount), ranges[k], angles, range_min, range_max)
    return grid


def draw(ax, grid, title, ref, traj, color):
    p = grid.probability()
    xmin, xmax, ymin, ymax = grid.extent()
    ax.imshow(1.0 - p, cmap="gray", vmin=0, vmax=1, origin="lower",
              extent=(xmin, xmax, ymin, ymax), interpolation="nearest")
    ref_img, ref_res, ref_origin = ref
    walls = np.ma.masked_where(ref_img != 0, np.ones_like(ref_img, dtype=float))
    rh, rw = ref_img.shape
    ax.imshow(walls, cmap="autumn", alpha=0.35, origin="lower", interpolation="nearest",
              extent=(ref_origin[0], ref_origin[0] + rw * ref_res,
                      ref_origin[1], ref_origin[1] + rh * ref_res))
    ax.plot(traj.x, traj.y, color=color, lw=1.0)
    ax.plot(traj.x[0], traj.y[0], "o", color=color, ms=5)
    ax.set_xlim(ref_origin[0] - 0.3, ref_origin[0] + rw * ref_res + 0.3)
    ax.set_ylim(ref_origin[1] - 0.3, ref_origin[1] + rh * ref_res + 0.3)
    ax.set_aspect("equal")
    ax.set_title(title, fontsize=9)
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("run", help="run folder (run.yaml + bag/)")
    parser.add_argument("--reference", help="Nav2 map .yaml of the world (default from run.yaml)")
    parser.add_argument("--out", help="output image (default <run>/stage1_map.png)")
    parser.add_argument("--base-frame", default="base_footprint")
    args = parser.parse_args(argv)

    info = run_info(args.run)
    reference = args.reference or os.path.join(
        REPO, "src", "yahboom_rosmaster_gazebo", "maps", f"{info.get('world', '')}.yaml")
    if not os.path.isfile(reference):
        parser.error(f"no reference map {reference}; pass --reference")
    ref = load_nav2_map(reference)

    started = time.monotonic()
    stamps, ranges, angles, range_min, range_max, laser_frame = read_scans(args.run)
    mount = read_static_transform(args.run, args.base_frame, laser_frame)
    trajs = read_odometry(args.run, ["/odom", "/ground_truth/odom"])
    gt, odom = trajs["/ground_truth/odom"], trajs["/odom"]
    odom_world = transform(odom, *align_first(*associate(odom, gt)))

    inside = ((stamps >= max(gt.t[0], odom.t[0])) & (stamps <= min(gt.t[-1], odom.t[-1])))
    stamps, ranges = stamps[inside], ranges[inside]
    poses = {"ground truth": interpolate(gt, stamps), "odometry": interpolate(odom_world, stamps)}

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(1, 2, figsize=(14, 6.5))
    for ax, (name, traj), color in zip(axes, poses.items(), ("tab:green", "tab:red")):
        grid = build_map(stamps, ranges, angles, range_min, range_max, traj, mount)
        s = score(grid.occupied(), grid.free(), grid.observed(), grid.res, grid.origin, *ref)
        draw(ax, grid, f"{name} poses\nwall precision {s['wall_precision']:.3f} · "
             f"wall recall {s['wall_recall']:.3f} · free IoU {s['free_iou']:.3f}",
             ref, traj, color)
    label = info.get("name", os.path.basename(os.path.normpath(args.run)))
    conditions = ", ".join(f"{k}={info[k]}" for k in ("world", "motion_profile", "motion_bias")
                           if k in info)
    fig.suptitle(f"Stage 1 maps from {label} ({len(stamps)} scans; {conditions})\n"
                 "black = wall, white = free, gray = unknown; orange = true walls", fontsize=10)
    fig.tight_layout()
    out = args.out or os.path.join(args.run, "stage1_map.png")
    fig.savefig(out, dpi=110)
    plt.close(fig)
    print(f"Map image: {out} ({time.monotonic() - started:.0f} s)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
