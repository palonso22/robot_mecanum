#!/usr/bin/env python3
"""Stage 2: run LiDAR odometry (scan matching) on a recorded run and score it.

    python3 tools/slam/scan_matching_from_bag.py bags/<run> [--out image.png]

Feeds every scan of the recording, with the wheel-odometry pose at the same instant, to
mecanum_slam.lidar_odometry.LidarOdometry, in time order. The estimate starts at the ground
truth's first pose (as the odometry does in Stage 1: the start pose is the only ground truth
used), so everything is in the world frame.

Scores, all in the image's titles:
- trajectory: ATE (first-pose and best-fit alignment) and RPE against /ground_truth/odom,
  for wheel odometry and for scan matching (tools/eval/trajectory.py);
- map: the occupancy map built from the scan-matching poses, scored against the world's map
  (tools/eval/map_quality.py), as in Stage 1;
- how many scans were matched, and why the others fell back to odometry.

The image goes to <run>/stage2_scan_matching.png unless --out is given.
Needs ROS 2 sourced (rosbag2) and the mecanum_slam package.
"""
import argparse
import collections
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(REPO, "tools", "eval"))
sys.path.insert(0, HERE)

from bag_reader import read_odometry, read_scans, read_static_transform, run_info  # noqa: E402
from map_from_bag import build_map, draw  # noqa: E402
from map_quality import load_nav2_map, score  # noqa: E402
from trajectory import Trajectory, align_first, ate, associate, interpolate, rpe, transform  # noqa: E402

from mecanum_slam.lidar_odometry import Config, LidarOdometry, scan_points  # noqa: E402


def run_scan_matching(stamps, ranges, angles, range_min, range_max, mount, odom, start):
    """Estimated Trajectory at `stamps`, plus the per-scan Steps."""
    matcher = LidarOdometry(Config(), initial_pose=start)
    steps = []
    for k in range(len(stamps)):
        points = scan_points(ranges[k], angles, range_min, range_max, mount)
        steps.append(matcher.update(points, (odom.x[k], odom.y[k], odom.yaw[k])))
    poses = np.array([s.pose for s in steps])
    return Trajectory(stamps, poses[:, 0], poses[:, 1], poses[:, 2]), steps, matcher


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("run", help="run folder (run.yaml + bag/)")
    parser.add_argument("--reference", help="Nav2 map .yaml of the world (default from run.yaml)")
    parser.add_argument("--out", help="output image (default <run>/stage2_scan_matching.png)")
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
    inside = (stamps >= max(gt.t[0], odom.t[0])) & (stamps <= min(gt.t[-1], odom.t[-1]))
    stamps, ranges = stamps[inside], ranges[inside]

    odom_at_scans = interpolate(odom, stamps)
    gt_at_scans = interpolate(gt, stamps)
    start = (gt_at_scans.x[0], gt_at_scans.y[0], gt_at_scans.yaw[0])
    t0 = time.monotonic()
    estimate, steps, matcher = run_scan_matching(stamps, ranges, angles, range_min, range_max,
                                                 mount, odom_at_scans, start)
    per_scan_ms = 1000 * (time.monotonic() - t0) / len(stamps)
    odom_world = transform(odom, *align_first(*associate(odom, gt)))

    results = {name: {a: ate(traj, gt, align=a) for a in ("first", "best")}
               for name, traj in (("odometry", odom_world), ("scan matching", estimate))}
    rel = {name: rpe(traj, gt) for name, traj in (("odometry", odom_world),
                                                  ("scan matching", estimate))}
    matched = sum(s.matched for s in steps)
    reasons = collections.Counter(s.reason.split(" ")[0] for s in steps if not s.matched)
    grid = build_map(stamps, ranges, angles, range_min, range_max,
                     interpolate(estimate, stamps), mount)
    map_score = score(grid.occupied(), grid.free(), grid.observed(), grid.res, grid.origin, *ref)

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, (ax_xy, ax_err, ax_map) = plt.subplots(1, 3, figsize=(20, 6.5))
    ax_xy.plot(gt.x, gt.y, color="tab:green", lw=2, label="ground truth")
    ax_xy.plot(odom_world.x, odom_world.y, color="tab:red", lw=1, label="wheel odometry")
    ax_xy.plot(estimate.x, estimate.y, color="tab:blue", lw=1.2, label="scan matching")
    ax_xy.plot(gt.x[0], gt.y[0], "ko", label="start")
    ax_xy.set_aspect("equal")
    ax_xy.grid(alpha=0.3)
    ax_xy.legend(fontsize=8)
    ax_xy.set_title("Trajectories (no alignment: both start at the true start pose)", fontsize=9)
    lines = []
    for name, color in (("odometry", "tab:red"), ("scan matching", "tab:blue")):
        r = results[name]["first"]
        ax_err.plot(r["path_length_m"], r["errors_m"], color=color, label=name)
        lines.append(f"{name}: ATE {r['rmse_m']:.3f} m (best fit "
                     f"{results[name]['best']['rmse_m']:.3f}) · final {r['final_m']:.3f} m · "
                     f"RPE {rel[name]['trans_pct']:.2f} %, {rel[name]['rot_deg_per_m']:.2f}°/m")
    ax_err.set_xlabel("distance travelled [m]")
    ax_err.set_ylabel("position error [m]")
    ax_err.grid(alpha=0.3)
    ax_err.legend(fontsize=8)
    ax_err.set_title("\n".join(lines), fontsize=8)
    draw(ax_map, grid, f"map from scan-matching poses\nwall precision "
         f"{map_score['wall_precision']:.3f} · wall recall {map_score['wall_recall']:.3f} · "
         f"free IoU {map_score['free_iou']:.3f}", ref, estimate, "tab:blue")
    label = info.get("name", os.path.basename(os.path.normpath(args.run)))
    conditions = ", ".join(f"{k}={info[k]}" for k in ("world", "motion_profile", "motion_bias")
                           if k in info)
    fallback = ", ".join(f"{k}: {v}" for k, v in reasons.most_common()) or "none"
    fig.suptitle(f"Stage 2 scan matching on {label} ({conditions})\n{matched}/{len(steps)} scans "
                 f"matched ({100 * matched / len(steps):.1f} %); odometry fallback: {fallback}; "
                 f"{len(matcher.keyframes)} keyframes; {per_scan_ms:.1f} ms per scan", fontsize=10)
    fig.tight_layout()
    out = args.out or os.path.join(args.run, "stage2_scan_matching.png")
    fig.savefig(out, dpi=110)
    plt.close(fig)
    print(f"Image: {out} ({time.monotonic() - started:.0f} s)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
