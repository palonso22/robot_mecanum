#!/usr/bin/env python3
"""Stage 3: run the full SLAM (front end + pose graph + loop closure) on a recorded run.

    python3 tools/slam/slam_from_bag.py bags/<run> [--front-end icp|odometry]
                                        [--no-loop-closure] [--out image.png]

`--front-end odometry` turns scan matching off (keyframes from wheel odometry only): a
deliberately weak front end, so drift reaches tens of centimetres and loop closure has
something to fix. `icp` (default) is the Stage 2 front end.

Feeds every scan with the odometry pose at the same instant to mecanum_slam.slam.Slam, in
time order, starting at the ground truth's first pose (the only ground truth used). Then:

- **online** trajectory: the pose the robot believed at each scan (later loop closures don't
  change it); **final** trajectory: every scan re-anchored to the optimised keyframes, i.e.
  what the map is built from at the end. Both scored with ATE/RPE against ground truth.
- the map from all scans at the final trajectory, scored as in Stages 1-2;
- every accepted loop closure checked against ground truth: its measured relative pose vs
  the true relative pose of its two keyframes (a closure off by > 10 cm or 3° is "wrong").

Prints a summary, writes it to <run>/stage3_<front end>[_nolc].json, and an image (default
<run>/stage3_<front end>[_nolc].png). Needs ROS 2 sourced (rosbag2) and mecanum_slam.
"""
import argparse
import collections
import json
import math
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

from mecanum_slam.lidar_odometry import Config, scan_points  # noqa: E402
from mecanum_slam.se2 import relative  # noqa: E402
from mecanum_slam.slam import Slam, SlamConfig  # noqa: E402


def as_traj(stamps, poses):
    p = np.asarray(poses)
    return Trajectory(stamps, p[:, 0], p[:, 1], p[:, 2])


def check_closures(slam, gt_at_scans):
    """Per accepted closure: error of its measurement against the true relative pose."""
    out = []
    for c in slam.closures:
        sj, sk = slam.keyframe_scans[c.j], slam.keyframe_scans[c.k]
        tj = (gt_at_scans.x[sj], gt_at_scans.y[sj], gt_at_scans.yaw[sj])
        tk = (gt_at_scans.x[sk], gt_at_scans.y[sk], gt_at_scans.yaw[sk])
        z = relative(tj, tk)
        out.append({"j": c.j, "k": c.k, "score": c.score, "ambiguity": c.ambiguity,
                    "inlier_ratio": c.inlier_ratio, "rmse": c.rmse,
                    "err_m": math.hypot(c.z[0] - z[0], c.z[1] - z[1]),
                    "err_deg": abs(math.degrees(math.remainder(c.z[2] - z[2], 2 * math.pi)))})
    return out


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("run", help="run folder (run.yaml + bag/)")
    parser.add_argument("--front-end", choices=("icp", "odometry"), default="icp")
    parser.add_argument("--no-loop-closure", action="store_true")
    parser.add_argument("--reference", help="Nav2 map .yaml of the world (default from run.yaml)")
    parser.add_argument("--out", help="output image")
    parser.add_argument("--base-frame", default="base_footprint")
    parser.add_argument("--loop", nargs="*", default=[], metavar="KEY=VALUE",
                        help="override LoopConfig fields, e.g. --loop submap_half=0")
    parser.add_argument("--slam", nargs="*", default=[], metavar="KEY=VALUE",
                        help="override SlamConfig fields, e.g. --slam huber=2.0")
    parser.add_argument("--tag", help="name of the output files (default stage3_<front end>…)")
    args = parser.parse_args(argv)

    info = run_info(args.run)
    reference = args.reference or os.path.join(
        REPO, "src", "yahboom_rosmaster_gazebo", "maps", f"{info.get('world', '')}.yaml")
    if not os.path.isfile(reference):
        parser.error(f"no reference map {reference}; pass --reference")
    ref = load_nav2_map(reference)
    tag = args.tag or f"stage3_{args.front_end}" + ("_nolc" if args.no_loop_closure else "")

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

    config = SlamConfig(front_end=Config(match_scans=args.front_end == "icp"),
                        loop_closure=not args.no_loop_closure)
    for item in args.loop:
        key, value = item.split("=", 1)
        setattr(config.loop, key, type(getattr(config.loop, key))(value))
    for item in args.slam:
        key, value = item.split("=", 1)
        setattr(config, key, type(getattr(config, key))(value))
    slam = Slam(config, initial_pose=start)
    online, closure_scans = [], []
    t0 = time.monotonic()
    for k in range(len(stamps)):
        points = scan_points(ranges[k], angles, range_min, range_max, mount)
        step = slam.update(points, (odom_at_scans.x[k], odom_at_scans.y[k],
                                    odom_at_scans.yaw[k]))
        online.append(step.pose)
        if step.closure is not None:
            closure_scans.append(k)
    per_scan_ms = 1000 * (time.monotonic() - t0) / len(stamps)
    online = as_traj(stamps, online)
    final = as_traj(stamps, slam.trajectory())
    odom_world = transform(odom, *align_first(*associate(odom, gt)))

    named = (("odometry", odom_world), ("online", online), ("final", final))
    results = {n: {a: ate(t, gt, align=a) for a in ("first", "best")} for n, t in named}
    rel = {n: rpe(t, gt) for n, t in named}
    checks = check_closures(slam, gt_at_scans)
    wrong = [c for c in checks if c["err_m"] > 0.10 or c["err_deg"] > 3.0]
    rejected = collections.Counter(a.reason.split(" ")[0] for a in slam.attempts
                                   if not a.accepted)
    grid = build_map(stamps, ranges, angles, range_min, range_max, final, mount)
    map_score = score(grid.occupied(), grid.free(), grid.observed(), grid.res, grid.origin, *ref)
    summary = {
        "run": info.get("name", os.path.basename(os.path.normpath(args.run))),
        "front_end": args.front_end, "loop_closure": not args.no_loop_closure,
        "scans": len(stamps), "keyframes": len(slam.graph.poses),
        "ate": {n: {a: results[n][a]["rmse_m"] for a in results[n]} for n in results},
        "max_error_m": {n: float(np.max(results[n]["first"]["errors_m"])) for n in results},
        "final_error_m": {n: results[n]["first"]["final_m"] for n in results},
        "rpe_pct": {n: rel[n]["trans_pct"] for n in rel},
        "attempts": len(slam.attempts), "closures": len(slam.closures),
        "wrong_closures": len(wrong),
        "closure_error_m_max": max((c["err_m"] for c in checks), default=float("nan")),
        "closure_error_deg_max": max((c["err_deg"] for c in checks), default=float("nan")),
        "rejected": dict(rejected),
        "map": {k: map_score[k] for k in ("wall_precision", "wall_recall", "free_iou")},
        "ms_per_scan": per_scan_ms,
    }
    print(json.dumps(summary, indent=1))
    with open(os.path.join(args.run, f"{tag}.json"), "w") as f:
        json.dump({"summary": summary, "closures": checks}, f, indent=1)

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, (ax_xy, ax_err, ax_map) = plt.subplots(1, 3, figsize=(20, 6.5))
    colors = {"odometry": "tab:red", "online": "tab:orange", "final": "tab:blue"}
    ax_xy.plot(gt.x, gt.y, color="tab:green", lw=2, label="ground truth")
    for n, t in named:
        ax_xy.plot(t.x, t.y, color=colors[n], lw=1, label=n if n != "odometry"
                   else "wheel odometry")
    ax_xy.plot(gt.x[0], gt.y[0], "ko", label="start")
    ax_xy.set_aspect("equal")
    ax_xy.grid(alpha=0.3)
    ax_xy.legend(fontsize=8)
    ax_xy.set_title("Trajectories (all start at the true start pose). online = believed while\n"
                    "driving; final = after every loop closure", fontsize=9)
    lines = []
    for n, _ in named:
        r = results[n]["first"]
        ax_err.plot(r["path_length_m"], r["errors_m"], color=colors[n], label=n)
        lines.append(f"{n}: ATE {r['rmse_m']:.3f} m (best fit {results[n]['best']['rmse_m']:.3f})"
                     f" · max {np.max(r['errors_m']):.3f} · final {r['final_m']:.3f} m · "
                     f"RPE {rel[n]['trans_pct']:.2f} %")
    path = results["online"]["first"]["path_length_m"]
    for k in closure_scans:
        ax_err.axvline(path[k], color="tab:purple", lw=0.6, alpha=0.5)
    ax_err.set_xlabel("distance travelled [m]  (purple: loop closures)")
    ax_err.set_ylabel("position error [m]")
    ax_err.grid(alpha=0.3)
    ax_err.legend(fontsize=8)
    ax_err.set_title("\n".join(lines), fontsize=8)
    draw(ax_map, grid, f"map from final poses + pose graph\nwall precision "
         f"{map_score['wall_precision']:.3f} · wall recall {map_score['wall_recall']:.3f} · "
         f"free IoU {map_score['free_iou']:.3f}", ref, final, "tab:blue")
    nodes = np.array(slam.graph.poses)
    ax_map.plot(nodes[:, 0], nodes[:, 1], ".", color="tab:blue", ms=3)
    for c in slam.closures:
        a, b = nodes[c.j], nodes[c.k]
        ax_map.plot([a[0], b[0]], [a[1], b[1]], color="tab:purple", lw=0.8)
    conditions = ", ".join(f"{k}={info[k]}" for k in ("world", "motion_profile", "motion_bias")
                           if k in info)
    fallback = ", ".join(f"{k}: {v}" for k, v in rejected.most_common()) or "none"
    fig.suptitle(f"Stage 3 SLAM on {summary['run']} ({conditions}) · front end: {args.front_end}"
                 f" · loop closure: {'on' if summary['loop_closure'] else 'off'}\n"
                 f"{summary['keyframes']} keyframes · {summary['closures']} closures accepted "
                 f"of {summary['attempts']} tried ({len(wrong)} wrong vs ground truth; rejected: "
                 f"{fallback}) · {per_scan_ms:.1f} ms per scan", fontsize=10)
    fig.tight_layout()
    out = args.out or os.path.join(args.run, f"{tag}.png")
    fig.savefig(out, dpi=110)
    plt.close(fig)
    print(f"Image: {out} ({time.monotonic() - started:.0f} s)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
