#!/usr/bin/env python3
"""How far an estimated trajectory drifted from the ground truth, for one recorded run.

    python3 tools/eval/ate.py bags/<run> [--estimate /odom] [--truth /ground_truth/odom]
                              [--delta 1.0] [--plot out.png] [--json out.json]

Prints ATE with both alignments (`first`: drift from the start; `best`: least-squares fit)
and RPE (error per metre travelled). See trajectory.py for the definitions. By default the
plot is written next to the bag as `<run>/ate.png`.

Needs ROS 2 sourced (it reads the bag with rosbag2_py); run it inside the container.
"""
import argparse
import json
import os
import sys

from bag_reader import read_odometry, read_tf_trajectory, run_info
from trajectory import ate, rpe


def plot(path, title, results):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    first = results["first"]
    fig, (ax_xy, ax_err) = plt.subplots(1, 2, figsize=(13, 5.5))
    ax_xy.plot(first["truth"].x, first["truth"].y, color="tab:green", lw=2, label="ground truth")
    ax_xy.plot(first["aligned"].x, first["aligned"].y, color="tab:red", lw=1.5,
               label="estimate (aligned at start)")
    ax_xy.plot(results["best"]["aligned"].x, results["best"]["aligned"].y, color="tab:red",
               lw=1, ls=":", label="estimate (best fit)")
    ax_xy.plot(first["truth"].x[0], first["truth"].y[0], "ko", label="start")
    ax_xy.set_aspect("equal")
    ax_xy.set_xlabel("x [m]")
    ax_xy.set_ylabel("y [m]")
    ax_xy.grid(alpha=0.3)
    ax_xy.legend(loc="best", fontsize=8)
    ax_xy.set_title("Trajectories")
    for name, style in (("first", "-"), ("best", ":")):
        r = results[name]
        ax_err.plot(r["path_length_m"], r["errors_m"], color="tab:red", ls=style,
                    label=f"{name}: RMSE {r['rmse_m']:.3f} m")
    ax_err.set_xlabel("distance travelled [m]")
    ax_err.set_ylabel("position error [m]")
    ax_err.grid(alpha=0.3)
    ax_err.legend(fontsize=8)
    ax_err.set_title("Position error along the run")
    fig.suptitle(title)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("run", help="run folder (run.yaml + bag/) or bag folder")
    parser.add_argument("--estimate", default="/odom", help="estimated trajectory topic")
    parser.add_argument("--truth", default="/ground_truth/odom", help="ground-truth topic")
    parser.add_argument("--delta", type=float, default=1.0, help="RPE segment length [m]")
    parser.add_argument("--plot", help="plot file (default <run>/ate.png); 'none' to skip")
    parser.add_argument("--json", help="also write the numbers to this JSON file")
    parser.add_argument("--estimate-tf", metavar="PARENT:CHILD",
                        help="take the estimate from TF instead of a topic, e.g. "
                             "map:base_footprint for a SLAM node's output")
    args = parser.parse_args(argv)

    if args.estimate_tf:
        parent, child = args.estimate_tf.split(":")
        est = read_tf_trajectory(args.run, parent, child)
        args.estimate = f"TF {parent}->{child}"
        gt = read_odometry(args.run, [args.truth])[args.truth]
    else:
        trajs = read_odometry(args.run, [args.estimate, args.truth])
        est, gt = trajs[args.estimate], trajs[args.truth]
    info = run_info(args.run)
    results = {name: ate(est, gt, align=name) for name in ("first", "best")}
    try:
        rel = rpe(est, gt, delta_m=args.delta)
    except ValueError as error:               # run shorter than one RPE segment
        rel = None
        rpe_skipped = str(error)

    label = info.get("name", os.path.basename(os.path.normpath(args.run)))
    conditions = ", ".join(f"{k}={info[k]}" for k in ("world", "motion_profile", "motion_bias")
                           if k in info)
    first = results["first"]
    print(f"Run: {label}" + (f"  ({conditions})" if conditions else ""))
    print(f"Estimate {args.estimate} vs truth {args.truth}: {first['samples']} poses, "
          f"{first['duration_s']:.0f} s, {first['distance_m']:.1f} m travelled")
    print(f"{'alignment':<10}{'ATE RMSE':>10}{'mean':>9}{'max':>9}{'final':>9}"
          f"{'final %':>9}{'yaw RMSE':>10}{'final yaw':>11}")
    for name, r in results.items():
        print(f"{name:<10}{r['rmse_m']:>9.3f}m{r['mean_m']:>8.3f}m{r['max_m']:>8.3f}m"
              f"{r['final_m']:>8.3f}m{r['final_pct_of_distance']:>8.1f}%"
              f"{r['yaw_rmse_deg']:>9.1f}°{r['final_yaw_deg']:>10.1f}°")
    if rel is None:
        print(f"RPE: n/a ({rpe_skipped})")
    else:
        print(f"RPE over {rel['delta_m']:.1f} m segments ({rel['segments']}): "
              f"translation {rel['trans_pct']:.2f} % (RMSE {rel['trans_rmse_m']:.3f} m), "
              f"rotation {rel['rot_deg_per_m']:.2f} °/m")

    if args.plot != "none":
        out = args.plot or os.path.join(args.run, "ate.png")
        plot(out, f"{label}: {args.estimate} vs {args.truth}"
             + (f"\n{conditions}" if conditions else ""), results)
        print(f"Plot: {out}")
    if args.json:
        keep = ("samples", "duration_s", "distance_m", "rmse_m", "mean_m", "max_m", "final_m",
                "final_pct_of_distance", "yaw_rmse_deg", "final_yaw_deg")
        summary = {"run": label, "info": info, "estimate": args.estimate, "truth": args.truth,
                   "ate": {n: {k: r[k] for k in keep} for n, r in results.items()},
                   "rpe": rel}
        with open(args.json, "w", encoding="utf-8") as f:
            json.dump(summary, f, indent=2, default=str)
    return 0


if __name__ == "__main__":
    sys.exit(main())
