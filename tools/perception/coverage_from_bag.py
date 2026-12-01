#!/usr/bin/env python3
"""Stage 7b: how much floor the camera saw in a recorded run (sar_perception.coverage).

    python3 tools/perception/coverage_from_bag.py bags/<run> --world <maze>_victimas.world
        [--every 2] [--out image.png]

Every `--every`-th camera frame, with the SLAM pose (recorded TF): the depth image's view
rays mark the seen grid. Reports the fraction of the floor that matters (free cells of the
run's final map, <run>/live_map.npz, where a box's centre could stand) seen when mapping
ended ("Mapping complete" in <run>/launch.log, timed from the first camera frame) and by the
end; and, per box of the world, when a view ray first stopped on it (within `face` of its
outline): when the camera first had it in view within the detector's range.
"""
import argparse
import math
import os
import re
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(REPO, "tools", "eval"))
sys.path.insert(0, HERE)

from bag_reader import read_tf_trajectory, run_info  # noqa: E402
from detector_from_bag import read_frames, static_transform_3d  # noqa: E402
from trajectory import interpolate  # noqa: E402
from victims import world_boxes  # noqa: E402

from sar_perception.coverage import CoverageConfig, SeenGrid, coverage, view_rays  # noqa: E402


def pose_matrix(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0, x], [s, c, 0, y], [0, 0, 1, 0], [0, 0, 0, 1.0]])


def mapping_done_after(run):
    """Seconds from exploration start to "Mapping complete" (launch.log), or None."""
    path = os.path.join(run, "launch.log")
    if not os.path.exists(path):
        return None
    for line in open(path, errors="ignore"):
        m = re.search(r"Mapping complete: .*?, (\d+) s, ", line)
        if m:
            return float(m.group(1))
    return None


def box_hit(ends, box, face=0.06):
    """Whether any ray end lies on the box's outline (within `face`)."""
    _, bx, by, _ = box
    dx, dy = np.abs(ends[:, 0] - bx), np.abs(ends[:, 1] - by)
    outside = np.hypot(np.maximum(dx - 0.125, 0), np.maximum(dy - 0.125, 0))
    return bool(np.any(outside <= face))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run")
    ap.add_argument("--world", required=True)
    ap.add_argument("--every", type=int, default=2)
    ap.add_argument("--base-frame", default="base_footprint")
    ap.add_argument("--out")
    args = ap.parse_args(argv)
    name = run_info(args.run).get("name", os.path.basename(os.path.normpath(args.run)))

    k, optical, frames, _, _ = read_frames(args.run, every=args.every)
    base_from_optical = static_transform_3d(args.run, args.base_frame, optical)
    slam = read_tf_trajectory(args.run, "map", args.base_frame)
    stamps = np.array([t for t, _, _ in frames])
    inside = (stamps >= slam.t[0]) & (stamps <= slam.t[-1])
    frames = [f for f, ok in zip(frames, inside) if ok]
    poses = interpolate(slam, stamps[inside])
    m = np.load(os.path.join(args.run, "live_map.npz"))
    grid = (m["data"].astype(np.int16), float(m["res"]), tuple(m["origin"]))
    boxes = world_boxes(args.world)

    cfg = CoverageConfig()
    seen = SeenGrid(cfg)
    t0 = frames[0][0]
    done_after = mapping_done_after(args.run)
    at_mapping, first_seen, trail = None, {}, []
    for n, (t, _, depth) in enumerate(frames):
        if done_after is not None and at_mapping is None and t - t0 >= done_after:
            at_mapping = coverage(seen, grid, cfg)[0]
        mfo = pose_matrix(poses.x[n], poses.y[n], poses.yaw[n]) @ base_from_optical
        cam, ends = view_rays(depth, k, mfo, cfg)
        seen.mark(cam, ends)
        trail.append(cam)
        for b in boxes:
            if b[0] not in first_seen and box_hit(ends, b):
                first_seen[b[0]] = t - t0
    final, target, seen_map = coverage(seen, grid, cfg)
    print(f"{name}: {len(frames)} frames (every {args.every}), floor that matters "
          f"{target.sum() * grid[1] ** 2:.1f} m2")
    if at_mapping is not None:
        print(f"  seen by the camera when mapping ended ({done_after:.0f} s): "
              f"{100 * at_mapping:.1f} %")
    print(f"  seen by the end ({frames[-1][0] - t0:.0f} s): {100 * final:.1f} %")
    for b in boxes:
        t = first_seen.get(b[0])
        print(f"  {b[0]:16s} ({b[1]:5.2f}, {b[2]:5.2f}) first in view: "
              + (f"{t:5.0f} s" if t is not None else "never"))

    data, res, origin = grid
    h, w = data.shape
    img = np.where(data < 0, 0.6, 1 - data / 100.0)
    rgb = np.stack([img] * 3, -1)
    rgb[target & ~seen_map] = (1.0, 0.55, 0.0)                # floor never seen: orange
    rgb[target & seen_map] = (0.75, 0.9, 0.75)                # seen: light green
    fig, ax = plt.subplots(figsize=(7.5, 6.5))
    ax.imshow(rgb, origin="lower", extent=(origin[0], origin[0] + w * res,
                                           origin[1], origin[1] + h * res))
    for bname, bx, by, victim in boxes:
        ax.add_patch(plt.Rectangle((bx - 0.125, by - 0.125), 0.25, 0.25,
                                   color="red" if victim else "blue", alpha=0.6))
    tr = np.array(trail)
    ax.plot(tr[:, 0], tr[:, 1], color="tab:purple", lw=0.6, alpha=0.7)
    ax.set_aspect("equal")
    ax.set_title(f"{name}: camera coverage (green seen, orange never seen)\n"
                 + (f"{100 * at_mapping:.1f} % when mapping ended, " if at_mapping else "")
                 + f"{100 * final:.1f} % by the end", fontsize=9)
    fig.tight_layout()
    out = args.out or os.path.join(args.run, "coverage.png")
    fig.savefig(out, dpi=120)
    print(f"image: {out}")


if __name__ == "__main__":
    main()
