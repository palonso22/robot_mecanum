"""Demo: preprocess a synthetic scan (or a real one from a CARMEN log).

Usage:
    python demo_preprocessing.py              # synthetic scan
    python demo_preprocessing.py intel.clf    # first scan of a real log
"""
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from slam_v2.preprocessing import Scan, filter_ranges, parse_carmen_log, preprocess_scan, ranges_to_points


def synthetic_scan(seed=0):
    """A robot at (2, 1.5) facing +x, inside a 6 m x 4 m room with a door.

    Adds the typical problems of real data: range noise, 'no return'
    readings through the door, a few NaNs and some dust outliers.
    """
    rng = np.random.default_rng(seed)
    n = 361
    angles = np.linspace(-np.pi, np.pi, n, endpoint=False)
    px, py = 2.0, 1.5
    w, h = 6.0, 4.0
    ranges = np.empty(n)
    for k, a in enumerate(angles):
        c, s = np.cos(a), np.sin(a)
        candidates = []
        if c > 1e-9: candidates.append((w - px) / c)
        if c < -1e-9: candidates.append(-px / c)
        if s > 1e-9: candidates.append((h - py) / s)
        if s < -1e-9: candidates.append(-py / s)
        r = min(candidates)
        hit_x = px + r * c
        # door in the right wall between y = 1.0 and y = 2.0 -> no return
        if abs(hit_x - w) < 1e-6 and 1.0 < py + r * s < 2.0:
            r = 81.9
        ranges[k] = r
    ranges += rng.normal(0, 0.02, n)                       # 2 cm range noise
    ranges[rng.choice(n, 4, replace=False)] = np.nan       # driver glitches
    dust = rng.choice(n, 6, replace=False)                 # dust: short, random returns
    ranges[dust] = rng.uniform(0.3, 1.2, 6)
    return Scan(ranges, angles, np.zeros(3), 0.0)


def main():
    if len(sys.argv) > 1:
        scan = parse_carmen_log(sys.argv[1])[0]
        title = f"First scan of {sys.argv[1]}"
    else:
        scan = synthetic_scan()
        title = "Synthetic scan (6 m x 4 m room)"

    valid = filter_ranges(scan.ranges)
    raw_points = ranges_to_points(np.nan_to_num(scan.ranges[valid]), scan.angles[valid])
    clean = preprocess_scan(scan)

    print(f"raw readings:          {len(scan.ranges)}")
    print(f"after range filter:    {valid.sum()}")
    print(f"after voxel + outliers:{len(clean):>5}")

    fig, axes = plt.subplots(1, 2, figsize=(11, 5), sharex=True, sharey=True)
    axes[0].scatter(raw_points[:, 0], raw_points[:, 1], s=6, c="#D85A30")
    axes[0].set_title(f"Valid ranges ({len(raw_points)} points)")
    axes[1].scatter(clean[:, 0], clean[:, 1], s=6, c="#1D9E75")
    axes[1].set_title(f"After downsampling + outlier removal ({len(clean)} points)")
    for ax in axes:
        ax.plot(0, 0, "k^", ms=10)            # the robot, at the origin of its own frame
        ax.set_aspect("equal")
        ax.grid(alpha=0.3)
        ax.set_xlabel("x forward [m]")
    axes[0].set_ylabel("y left [m]")
    fig.suptitle(title)
    fig.tight_layout()
    fig.savefig("preprocessing_demo.png", dpi=110)
    print("saved preprocessing_demo.png")


if __name__ == "__main__":
    main()
