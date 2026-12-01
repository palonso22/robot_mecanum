#!/usr/bin/env python3
"""Stage 6b/6c: detector + LiDAR fusion + tracker over a recorded run, offline, scored
against the world.

    python3 tools/perception/victims_from_bag.py bags/<run> --world <maze>_victimas.world
        [--camera-only [--no-map-check]] [--out image.png]

For every camera frame: sar_perception.detector (gates 1-4), each accepted detection placed
in `map` with the SLAM pose (recorded TF), then:

- default, **fusion** (sar_perception.fusion): paired with a box-shaped LiDAR cluster from
  the nearest /scan (lidar_boxes), placed at the cluster's centre; no cluster, rejected.
  Every LiDAR box also goes to a **proposals** tracker (boxes of unknown colour);
- `--camera-only` (6b): at the camera's position, with gate 5 (next to an occupied cell of
  the map saved at the end of the run, <run>/live_map.npz; live, the latest map).

Then sar_perception.tracker (gate 6: multi-view confirmation).

Prints the candidates and confirmed victims, and scores the victims with
tools/eval/victims.py twice: as reported (map frame = world frame), and after the best-fit
rigid transform of the SLAM trajectory onto ground truth (to tell tracker error from SLAM
drift). Writes <run>/victims.png and <run>/victims.json.
"""
import argparse
import json
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(REPO, "tools", "eval"))
sys.path.insert(0, HERE)

from bag_reader import read_odometry, read_scans, read_tf_trajectory, run_info  # noqa: E402
from detector_from_bag import read_frames, static_transform_3d, to_map  # noqa: E402
from trajectory import align_best, associate, interpolate  # noqa: E402
from victims import align, score, summary, world_boxes  # noqa: E402

from sar_perception.detector import DetectorConfig, detect, red_mask  # noqa: E402
from sar_perception.fusion import FusionConfig, look_at, nearest_scan, pair  # noqa: E402
from sar_perception.fusion import to_map as boxes_to_map  # noqa: E402
from sar_perception.lidar_boxes import find_boxes  # noqa: E402
from sar_perception.tracker import Tracker  # noqa: E402


def pose_matrix(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0, x], [s, c, 0, y], [0, 0, 1, 0], [0, 0, 0, 1.0]])


def lidar_boxes(run, slam, base_frame):
    """[(stamp, [MapBox])] for every scan inside the SLAM trajectory."""
    st, ranges, angles, rmin, rmax, frame = read_scans(run)
    base_from_laser = static_transform_3d(run, base_frame, frame)
    ok = (st >= slam.t[0]) & (st <= slam.t[-1])
    poses = interpolate(slam, st[ok])
    out = []
    for n, (t, r) in enumerate(zip(st[ok], ranges[ok])):
        m = pose_matrix(poses.x[n], poses.y[n], poses.yaw[n]) @ base_from_laser
        out.append((float(t), boxes_to_map(find_boxes(r, angles, rmin, rmax), m, float(t))))
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run")
    ap.add_argument("--world", required=True)
    ap.add_argument("--camera-only", action="store_true",
                    help="no LiDAR fusion: camera positions and the map check (6b)")
    ap.add_argument("--no-map-check", action="store_true", help="with --camera-only: skip gate 5")
    ap.add_argument("--base-frame", default="base_footprint")
    ap.add_argument("--out")
    args = ap.parse_args(argv)
    name = run_info(args.run).get("name", os.path.basename(os.path.normpath(args.run)))

    k, optical, frames, _, _ = read_frames(args.run)
    base_from_optical = static_transform_3d(args.run, args.base_frame, optical)
    slam = read_tf_trajectory(args.run, "map", args.base_frame)
    gt = read_odometry(args.run, ["/ground_truth/odom"])["/ground_truth/odom"]
    stamps = np.array([t for t, _, _ in frames])
    inside = (stamps >= slam.t[0]) & (stamps <= slam.t[-1])
    frames = [f for f, ok in zip(frames, inside) if ok]
    poses = interpolate(slam, stamps[inside])
    grid = None
    map_path = os.path.join(args.run, "live_map.npz")
    if args.camera_only and not args.no_map_check:
        m = np.load(map_path)
        grid = (m["data"].astype(np.int16), float(m["res"]), tuple(m["origin"]))
    boxes = world_boxes(args.world)

    tracker, proposals = Tracker(), Tracker()
    votes = {}                                             # proposal id -> Counter of votes
    events, accepted, no_lidar = [], 0, 0
    cfg, fcfg = DetectorConfig(), FusionConfig()
    scans = [] if args.camera_only else lidar_boxes(args.run, slam, args.base_frame)
    si = 0
    for n, (t, bgr, depth) in enumerate(frames):
        while si < len(scans) and scans[si][0] <= t + fcfg.max_scan_dt:
            for mb in scans[si][1]:                        # every whole LiDAR box: a proposal
                if not mb.hidden:
                    proposals.add(scans[si][0], mb.center, mb.sensor)
            si += 1
        pose = (poses.x[n], poses.y[n], poses.yaw[n])
        camera = to_map(pose, base_from_optical, np.zeros(3))
        map_from_optical = pose_matrix(*pose) @ base_from_optical
        near = None if args.camera_only else nearest_scan(scans[max(si - 5, 0):si], t, fcfg)
        if not args.camera_only:
            ofm = np.linalg.inv(map_from_optical)
            red = red_mask(bgr, cfg)
            for c in proposals.candidates:
                if len(c.points) >= 5:
                    v = look_at(c.position, ofm, k, depth, red, fcfg)
                    if v:
                        votes.setdefault(c.id, {"red": 0, "not red": 0, "wall": 0})[v] += 1
        for b in detect(bgr, depth, k, cfg, base_from_optical):
            if not b.accepted:
                continue
            if args.camera_only:
                xy = to_map(pose, base_from_optical, b.point)
            else:
                mb = near and pair(b, near[1], np.linalg.inv(map_from_optical), k, fcfg)
                if not mb:
                    no_lidar += 1
                    continue
                xy = mb.center
            accepted += 1
            c, what = tracker.add(t, xy, camera, grid)
            if what == "confirmed":
                events.append((t - stamps[0], c.id, c.position))

    # Score: as reported, and with the SLAM -> ground-truth best-fit transform.
    victims = [c.position for c in tracker.victims]
    est, truth = associate(slam, gt)
    theta, tx, ty = align_best(est, truth)
    aligned = [tuple(p) for p in align(victims, theta, tx, ty)] if victims else []
    raw, fitted = score(victims, boxes), score(aligned, boxes)

    print(f"{name} ({'camera only' if args.camera_only else 'camera + LiDAR'}): "
          f"{len(frames)} frames, {accepted} accepted detections"
          + (f", {no_lidar} blobs with no LiDAR box" if not args.camera_only else "")
          + f", {len(tracker.floating)} floating candidates (gate 5), "
          f"{len(tracker.candidates)} candidates, {len(tracker.victims)} victims")
    for c in sorted(tracker.candidates, key=lambda c: -len(c.points)):
        x, y = c.position
        near = min(boxes, key=lambda b: math.hypot(b[1] - x, b[2] - y))
        d = math.hypot(near[1] - x, near[2] - y)
        print(f"  #{c.id:<3} ({x:5.2f}, {y:5.2f}) {len(c.points):4d} detections, "
              f"{len(c.viewpoints)} viewpoints, spread {100 * c.spread:4.1f} cm  "
              f"{'VICTIM' if c.confirmed else 'candidate':9s} nearest {near[0]} "
              f"{100 * d:.0f} cm")
    for t, cid, pos in events:
        print(f"  confirmed #{cid} at {t:.0f} s")
    if not args.camera_only:
        # Proposals: LiDAR boxes confirmed by gate 6, away from any red candidate.
        props = [c for c in proposals.victims
                 if all(math.hypot(c.position[0] - v.position[0],
                                   c.position[1] - v.position[1]) > 0.35
                        for v in tracker.candidates)]
        on_box = [c for c in props if min(math.hypot(b[1] - c.position[0], b[2] - c.position[1])
                                          for b in boxes) <= 0.25]
        print("Proposals and the camera's votes (red / not red / wall):")
        for c in sorted(proposals.victims, key=lambda c: c.id):
            x, y = c.position
            nb = min(boxes, key=lambda b: math.hypot(b[1] - x, b[2] - y))
            d = math.hypot(nb[1] - x, nb[2] - y)
            what = nb[0] if d <= 0.25 else "nothing (wall?)"
            vt = votes.get(c.id, {"red": 0, "not red": 0, "wall": 0})
            red_near = any(math.hypot(x - v.position[0], y - v.position[1]) <= 0.35
                           for v in tracker.candidates)
            verdict = ("red candidate" if red_near else
                       "NOT A BOX (wall)" if vt["wall"] >= 3 and vt["wall"] > vt["not red"] else
                       "NOT A VICTIM" if vt["not red"] >= 4 else "undecided")
            print(f"  box? #{c.id:<4} ({x:5.2f}, {y:5.2f}) votes {vt['red']:3d} /"
                  f"{vt['not red']:3d} /{vt['wall']:3d}  -> {verdict:16s} truth: {what}")
        print(f"LiDAR proposals (confirmed, not red): {len(props)}, {len(on_box)} on a real "
              f"box (" + ", ".join(sorted({min(boxes, key=lambda b: math.hypot(
                  b[1] - c.position[0], b[2] - c.position[1]))[0] for c in on_box})) + "), "
              f"{len(props) - len(on_box)} elsewhere")
    print(f"as reported:     {summary(raw)}")
    print(f"SLAM-aligned:    {summary(fitted)}   (best fit: rotation "
          f"{math.degrees(theta):+.1f} deg, shift ({100 * tx:+.0f}, {100 * ty:+.0f}) cm)")

    fig, ax = plt.subplots(figsize=(7.5, 6.5))
    if os.path.exists(map_path):
        m = np.load(map_path)
        data, res, origin = m["data"].astype(int), float(m["res"]), m["origin"]
        h, w = data.shape
        ax.imshow(np.where(data < 0, 0.6, 1 - data / 100.0), cmap="gray", vmin=0, vmax=1,
                  origin="lower", extent=(origin[0], origin[0] + w * res,
                                          origin[1], origin[1] + h * res))
    for bname, bx, by, victim in boxes:
        ax.add_patch(plt.Rectangle((bx - 0.125, by - 0.125), 0.25, 0.25,
                                   color="red" if victim else "blue", alpha=0.45))
        ax.add_patch(plt.Circle((bx, by), 0.25, fill=False, ls="--",
                                ec="red" if victim else "blue", lw=0.8))
    for c in tracker.candidates:
        p = np.asarray(c.points)
        ax.scatter(p[:, 0], p[:, 1], s=3, color="orange", alpha=0.5)
        x, y = c.position
        ax.plot(x, y, "X" if c.confirmed else "o", color="darkred" if c.confirmed
                else "orange", ms=11 if c.confirmed else 7, mec="k")
    ax.plot(poses.x, poses.y, color="tab:green", lw=0.6, alpha=0.6)
    ax.set_aspect("equal")
    ax.set_xlim(min(b[1] for b in boxes) - 1.2, max(b[1] for b in boxes) + 1.2)
    ax.set_ylim(min(b[2] for b in boxes) - 1.2, max(b[2] for b in boxes) + 1.2)
    ax.set_title(f"{name}: X = confirmed victim, o = candidate, dots = detections\n"
                 f"as reported: {summary(raw)}", fontsize=9)
    fig.tight_layout()
    out = args.out or os.path.join(args.run, "victims.png")
    fig.savefig(out, dpi=120)
    with open(os.path.join(args.run, "victims.json"), "w") as f:
        json.dump({"raw": raw, "aligned": fitted, "best_fit": [theta, tx, ty],
                   "candidates": [{"id": c.id, "position": c.position,
                                   "detections": len(c.points),
                                   "viewpoints": len(c.viewpoints), "spread": c.spread,
                                   "confirmed": c.confirmed} for c in tracker.candidates]},
                  f, indent=2)
    print(f"image: {out}")


if __name__ == "__main__":
    main()
