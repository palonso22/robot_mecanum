#!/usr/bin/env python3
"""Stage 5: score an autonomous exploration run against the world's true map.

    python3 tools/exploration/explore_eval.py bags/<run> --reference <maze>.yaml
        [--map bags/<run>/live_map.npz] [--log explorer.log] [--out image.png]

Inputs: the recording (record:=true), the live /map saved at the end with save_map.py, and
optionally the launch log, for the explorer's own summary lines. Reports:

- **coverage**: of the true free space reachable from the start (the reference map's free
  cells connected to the robot's start), the fraction the built map has observed, i.e. how
  much of the maze was mapped. Unmapped pockets are drawn in magenta;
- **map quality**: map_quality.score (wall precision / wall recall / free IoU), as in the
  earlier stages;
- **clearance**: the smallest distance between the robot's footprint (0.32 x 0.22 m, at its
  ground-truth pose) and a true wall, over the whole run. Below 0 = it hit a wall. With
  --world, measured against the world's exact panels, posts and boxes; otherwise against
  the reference map's 5 cm wall cells, which makes it up to a few cm pessimistic;
- **collisions** (Stage 8): with --world, every stretch of the run (sampled every 0.1 s)
  where the footprint overlaps a true wall or object is one collision; also the time in
  contact. Only the footprint rectangle is checked (a wheel outside it isn't);
- **SLAM ATE** of map -> base_footprint (through the recorded TF) against ground truth, and
  **lost time**: how long the SLAM pose was more than `--lost` (0.2 m) off;
- from the log, if given: time to "mapping complete", distance driven, goals sent,
  blacklisted goals.

The map frame is the world frame: the robot spawns at the origin with yaw 0.
Writes <run>/explore_eval.png and explore_eval.json. Needs ROS 2 sourced (rosbag2).
"""
import argparse
import json
import math
import os
import re
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from scipy import ndimage  # noqa: E402
from scipy.spatial import cKDTree  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(REPO, "tools", "eval"))

from bag_reader import read_odometry, read_tf_trajectory, run_info  # noqa: E402
from map_quality import WALL, FREE, load_nav2_map, score  # noqa: E402
from trajectory import ate  # noqa: E402

FOOTPRINT = (0.32, 0.22)              # m, as in nav2.yaml


def footprint_outline(step=0.01):
    """Points along the footprint's edge, robot frame."""
    lx, ly = FOOTPRINT[0] / 2, FOOTPRINT[1] / 2
    xs = np.arange(-lx, lx + 1e-9, step)
    ys = np.arange(-ly, ly + 1e-9, step)
    return np.concatenate([
        np.stack([xs, np.full_like(xs, ly)], 1), np.stack([xs, np.full_like(xs, -ly)], 1),
        np.stack([np.full_like(ys, lx), ys], 1), np.stack([np.full_like(ys, -lx), ys], 1)])


def clearance(gt, ref_img, ref_res, ref_origin, every=0.1):
    """Per pose (sampled every `every` s): distance (m) from the footprint to the nearest
    true wall cell's edge (approximated as its centre minus half a cell)."""
    wi, wj = np.nonzero(ref_img == WALL)
    walls = np.stack([ref_origin[0] + (wj + 0.5) * ref_res,
                      ref_origin[1] + (wi + 0.5) * ref_res], 1)
    tree = cKDTree(walls)
    keep = np.unique(np.searchsorted(gt.t, np.arange(gt.t[0], gt.t[-1], every)))
    outline = footprint_outline()
    out = np.empty(len(keep))
    for n, k in enumerate(keep):
        c, s = math.cos(gt.yaw[k]), math.sin(gt.yaw[k])
        pts = outline @ np.array([[c, s], [-s, c]]) + (gt.x[k], gt.y[k])
        out[n] = tree.query(pts)[0].min() - ref_res / 2
    return keep, out


def world_obstacles(world_path, step=0.005):
    """Exact obstacle geometry of a maze world as points: (wall points, box points).

    Walls: every model://plywood_panel or metal_plate (a 0.98 x 0.02 m panel, same pose
    convention) and model://wooden_joint (a 0.01 m radius post) or metal_joint (0.02 m
    square: taken as the same point) included by the world's maze model, as points along their centre
    line; their half thickness, 0.01 m, is subtracted from distances. Boxes: the outline of
    every link with a box or cylinder collision (the official worlds' cuadrado_* boxes; in
    generated worlds also every wall, window part and distractor). All in the world frame.
    """
    import xml.etree.ElementTree as ET
    models_dir = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(world_path))),
                              "models")

    def pose(el):
        v = [float(x) for x in (el.findtext("pose") or "0 0 0 0 0 0").split()]
        return v[0], v[1], v[5]

    def compose(a, b):
        c, s_ = math.cos(a[2]), math.sin(a[2])
        return a[0] + c * b[0] - s_ * b[1], a[1] + s_ * b[0] + c * b[1], a[2] + b[2]

    world = ET.parse(world_path).getroot()
    walls, boxes = [], []
    for inc in world.iter("include"):
        uri = inc.findtext("uri") or ""
        name = uri.replace("model://", "")
        sdf = os.path.join(models_dir, name, "model.sdf")
        if not name.startswith(("maze", "laberinto")) or not os.path.exists(sdf):
            continue
        base = pose(inc)
        for part in ET.parse(sdf).getroot().iter("include"):
            kind = (part.findtext("uri") or "").replace("model://", "")
            px, py, pyaw = compose(base, pose(part))
            if kind in ("plywood_panel", "metal_plate"):
                # Collision box centred 0.5 m along the panel's -y, 0.98 long, 0.02 thick.
                t = np.arange(0.01, 0.99 + 1e-9, step)
                c, s_ = math.cos(pyaw), math.sin(pyaw)
                walls.append(np.stack([px + s_ * t, py - c * t], 1))
            elif kind in ("wooden_joint", "metal_joint"):
                walls.append(np.array([[px, py]]))
    for model in world.iter("model"):
        mpose = pose(model)
        for link in model.findall("link"):
            geo = link.find("collision/geometry")
            if geo is None:
                continue
            lx, ly, lyaw = compose(mpose, pose(link))
            if geo.find("box") is not None:
                sx, sy = (float(v) for v in geo.findtext("box/size").split()[:2])
                tx = np.arange(-sx / 2, sx / 2 + 1e-9, step)
                ty = np.arange(-sy / 2, sy / 2 + 1e-9, step)
                local = np.concatenate([
                    np.stack([tx, np.full_like(tx, sy / 2)], 1),
                    np.stack([tx, np.full_like(tx, -sy / 2)], 1),
                    np.stack([np.full_like(ty, sx / 2), ty], 1),
                    np.stack([np.full_like(ty, -sx / 2), ty], 1)])
            elif geo.find("cylinder") is not None:
                r = float(geo.findtext("cylinder/radius"))
                a = np.arange(0, 2 * math.pi, step / r)
                local = np.stack([r * np.cos(a), r * np.sin(a)], 1)
            else:
                continue
            c, s_ = math.cos(lyaw), math.sin(lyaw)
            boxes.append(local @ np.array([[c, s_], [-s_, c]]) + (lx, ly))
    if not walls:
        walls.append(np.empty((0, 2)))
    return np.concatenate(walls), (np.concatenate(boxes) if boxes else np.empty((0, 2)))


def clearance_exact(gt, world_path, every=0.1):
    """Like clearance(), against the world's exact walls (0.01 m half thickness) and boxes.
    Returns (sample indices, clearance, contact): contact = a wall or object point inside
    the footprint (the clearance only reaches 0 then: it is measured edge to edge)."""
    walls, boxes = world_obstacles(world_path)
    trees = (([(cKDTree(walls), 0.01)] if len(walls) else [])
             + ([(cKDTree(boxes), 0.0)] if len(boxes) else []))
    keep = np.unique(np.searchsorted(gt.t, np.arange(gt.t[0], gt.t[-1], every)))
    outline = footprint_outline()
    out = np.empty(len(keep))
    contact = np.zeros(len(keep), bool)
    reach = math.hypot(*FOOTPRINT) / 2 + 0.02
    for n, k in enumerate(keep):
        c, s_ = math.cos(gt.yaw[k]), math.sin(gt.yaw[k])
        pts = outline @ np.array([[c, s_], [-s_, c]]) + (gt.x[k], gt.y[k])
        out[n] = min(tree.query(pts)[0].min() - r for tree, r in trees)
        for tree, r in trees:
            near = tree.data[tree.query_ball_point((gt.x[k], gt.y[k]), reach)]
            if len(near):
                d = near - (gt.x[k], gt.y[k])
                lx, ly = d @ np.array([c, s_]), d @ np.array([-s_, c])   # robot frame
                contact[n] |= bool(np.any((np.abs(lx) < FOOTPRINT[0] / 2 + r)
                                          & (np.abs(ly) < FOOTPRINT[1] / 2 + r)))
    return keep, out, contact


def coverage(data, res, origin, ref_img, ref_res, ref_origin, start=(0.0, 0.0)):
    """(fraction, reachable mask, unmapped mask) on the reference grid."""
    free = ref_img == FREE
    labels, _ = ndimage.label(free)
    si = int((start[1] - ref_origin[1]) / ref_res)
    sj = int((start[0] - ref_origin[0]) / ref_res)
    reachable = labels == labels[si, sj]
    h, w = ref_img.shape
    ii, jj = np.nonzero(reachable)
    bi = np.floor((ref_origin[1] + (ii + 0.5) * ref_res - origin[1]) / res).astype(int)
    bj = np.floor((ref_origin[0] + (jj + 0.5) * ref_res - origin[0]) / res).astype(int)
    inside = (bi >= 0) & (bi < data.shape[0]) & (bj >= 0) & (bj < data.shape[1])
    seen = np.zeros(len(ii), dtype=bool)
    seen[inside] = data[bi[inside], bj[inside]] >= 0
    unmapped = np.zeros((h, w), dtype=bool)
    unmapped[ii[~seen], jj[~seen]] = True
    return float(seen.mean()), reachable, unmapped


def parse_log(path):
    if not path or not os.path.exists(path):
        return {}
    text = open(path, encoding="utf-8", errors="replace").read()
    out = {}
    m = re.search(r"Mapping complete: .*?, (\d+) s, ([\d.]+) m driven, (\d+) goals sent", text)
    if m:
        out.update(complete_s=int(m[1]), complete_m=float(m[2]), goals=int(m[3]))
    m = re.search(r"Back at the start: (\d+) s, ([\d.]+) m driven", text)
    if m:
        out.update(back_s=int(m[1]), back_m=float(m[2]))
    out["blacklisted"] = len(re.findall(r"\[explorer\]: (Blacklisting|Reached .* blacklisting|"
                                        r"Nav2 gave up)", text))
    out["nav2_aborted"] = len(re.findall(r"\[explorer\]: Nav2 gave up", text))
    return out


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("run")
    parser.add_argument("--reference", required=True, help="Nav2 map .yaml of the world")
    parser.add_argument("--map", help="live map .npz (default <run>/live_map.npz)")
    parser.add_argument("--log", help="launch log with the explorer's lines")
    parser.add_argument("--world", help="the .world file: clearance against its exact walls "
                        "and boxes instead of the 5 cm reference map (walls there look up to "
                        "a cell thicker than the real 2 cm panels)")
    parser.add_argument("--lost", type=float, default=0.2,
                        help="m of SLAM pose error from which the robot counts as lost")
    parser.add_argument("--out")
    args = parser.parse_args(argv)

    info = run_info(args.run)
    name = info.get("name", os.path.basename(os.path.normpath(args.run)))
    saved = np.load(args.map or os.path.join(args.run, "live_map.npz"))
    data, res, origin = saved["data"].astype(np.int16), float(saved["res"]), tuple(saved["origin"])
    ref_img, ref_res, ref_origin = load_nav2_map(args.reference)

    gt = read_odometry(args.run, ["/ground_truth/odom"])["/ground_truth/odom"]
    slam = read_tf_trajectory(args.run, "map", "base_footprint")
    ate_first, ate_best = ate(slam, gt, "first"), ate(slam, gt, "best")
    if args.world:
        keep, clear, contact = clearance_exact(gt, args.world)
    else:
        keep, clear = clearance(gt, ref_img, ref_res, ref_origin)
        contact = clear < 0.0
    cov, reachable, unmapped = coverage(data, res, origin, ref_img, ref_res, ref_origin,
                                        (gt.x[0], gt.y[0]))
    quality = score(data >= 65, (data >= 0) & (data < 25), data >= 0, res, origin,
                    ref_img, ref_res, ref_origin)
    log = parse_log(args.log)
    worst = keep[int(np.argmin(clear))]
    # Collisions (meaningful with --world): runs of samples, 0.1 s apart, in contact.
    collisions = int(np.sum(contact[1:] & ~contact[:-1]) + contact[0]) if len(contact) else 0
    collision_at = [[float(gt.x[keep[i]]), float(gt.y[keep[i]])]
                    for i in np.nonzero(contact & ~np.concatenate([[False], contact[:-1]]))[0]]
    # Lost: SLAM pose further than --lost from ground truth (at the SLAM pose's times).
    gx = np.interp(slam.t, gt.t, gt.x)
    gy = np.interp(slam.t, gt.t, gt.y)
    err = np.hypot(slam.x - gx, slam.y - gy)
    dt = np.diff(slam.t, append=slam.t[-1])
    lost_s = float(dt[err > args.lost].sum())

    summary = {
        "run": name,
        "coverage": cov,
        "wall_precision": quality["wall_precision"],
        "wall_recall": quality["wall_recall"],
        "free_iou": quality["free_iou"],
        "min_clearance_m": float(clear.min()),
        "min_clearance_at": [float(gt.x[worst]), float(gt.y[worst])],
        "time_below_5cm_s": float((clear < 0.05).sum() * 0.1),
        "time_below_2cm_s": float((clear < 0.02).sum() * 0.1),
        "collisions": collisions,
        "collision_at": collision_at,
        "time_in_contact_s": float(contact.sum() * 0.1),
        "lost_s": lost_s,
        "slam_max_error_m": float(err.max()),
        "gt_distance_m": float(gt.path_length()[-1]),
        "ate_first_m": ate_first["rmse_m"],
        "ate_best_m": ate_best["rmse_m"],
        "ate_max_m": ate_first["max_m"],
        **log,
    }

    fig, ax = plt.subplots(figsize=(8.2, 6.6))
    h, w = data.shape
    ax.imshow(np.where(data < 0, 0.6, 1 - data / 100.0), cmap="gray", vmin=0, vmax=1,
              origin="lower", extent=(origin[0], origin[0] + w * res,
                                      origin[1], origin[1] + h * res))
    rext = (ref_origin[0], ref_origin[0] + ref_img.shape[1] * ref_res,
            ref_origin[1], ref_origin[1] + ref_img.shape[0] * ref_res)
    ax.imshow(np.ma.masked_where(ref_img != WALL, np.ones(ref_img.shape)), cmap="autumn",
              alpha=0.35, origin="lower", extent=rext)
    ax.imshow(np.ma.masked_where(~unmapped, np.zeros(ref_img.shape)), cmap="spring",
              vmin=0, vmax=1, alpha=0.8, origin="lower", extent=rext)
    sc = ax.scatter(gt.x[keep], gt.y[keep], c=np.clip(clear, 0, 0.3), s=3, cmap="viridis",
                    vmin=0, vmax=0.3)
    fig.colorbar(sc, ax=ax, shrink=0.7, label="footprint clearance to true walls (m)")
    ax.plot(gt.x[0], gt.y[0], "o", color="tab:blue", ms=8, mec="k", label="start")
    ax.plot(*summary["min_clearance_at"], "x", color="red", ms=10, mew=2,
            label=f"closest to a wall: {100 * clear.min():.1f} cm")
    ax.legend(loc="upper right", fontsize=8)
    times = (f"complete in {log['complete_s']} s, {log['goals']} goals, back at "
             f"{log.get('back_s', '-')} s · " if "complete_s" in log else "")
    ax.set_title(f"{name}: SLAM /map after exploration (red tint = true walls, magenta = "
                 f"unmapped)\n{times}coverage {100 * cov:.1f} % · walls "
                 f"{quality['wall_precision']:.3f} / {quality['wall_recall']:.3f} · free IoU "
                 f"{quality['free_iou']:.3f}", fontsize=9)
    ax.set_xlim(rext[0] - 0.3, rext[1] + 0.3)
    ax.set_ylim(rext[2] - 0.3, rext[3] + 0.3)
    ax.set_aspect("equal")
    fig.tight_layout()
    out = args.out or os.path.join(args.run, "explore_eval.png")
    fig.savefig(out, dpi=120)
    with open(os.path.join(args.run, "explore_eval.json"), "w") as f:
        json.dump(summary, f, indent=2)
    for k, v in summary.items():
        print(f"{k:>18}: {round(v, 4) if isinstance(v, float) else v}")
    print(f"image: {out}")


if __name__ == "__main__":
    main()
