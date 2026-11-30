#!/usr/bin/env python3
"""Stage 6a: run the victim detector over a recorded run's camera frames, offline.

    python3 tools/perception/detector_from_bag.py bags/<run> --world <maze>_victimas.world
        [--every 1] [--out-dir bags/<run>]

Needs a run recorded with the camera (`camera:=true`, i.e. /cam_1/color and /cam_1/depth
images and camera_info) and SLAM running (map -> base_footprint in /tf). For every frame it
runs sar_perception.detector.detect (gates 1-4), places each accepted detection in `map`
(static camera pose from /tf_static, robot pose from the recorded TF at the image's stamp)
and compares with the true boxes in the .world file (cuadrado_rojo_* = victims, every other
cuadrado_* = false victims; map frame = world frame, the robot spawns at the origin):

- prints, per gate, how many blobs it rejected, and how many accepted detections landed
  within 0.3 m of a victim, of a false victim, or of nothing;
- writes detections_map.png (the run's live map if <run>/live_map.npz exists, true boxes,
  every accepted detection) and detections_frames.png (example frames with every blob and
  the gate that rejected it).
"""
import argparse
import math
import os
import sys
import xml.etree.ElementTree as ET

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(REPO, "tools", "eval"))

from bag_reader import _open, read_odometry, read_tf_trajectory, run_info  # noqa: E402
from trajectory import interpolate  # noqa: E402

from sar_perception.detector import DetectorConfig, Intrinsics, detect  # noqa: E402

COLOR, DEPTH = "/cam_1/color/image_raw", "/cam_1/depth/image_raw"
INFO = "/cam_1/color/camera_info"
MATCH_RADIUS = 0.3


def world_boxes(world_path):
    """[(name, x, y, is_victim)] of every cuadrado_* link in the world (world frame)."""
    root = ET.parse(world_path).getroot()
    out = []
    for model in root.iter("model"):
        mpose = [float(v) for v in (model.findtext("pose") or "0 0 0 0 0 0").split()]
        for link in model.findall("link"):
            name = link.get("name", "")
            if not name.startswith("cuadrado_"):
                continue
            x, y = (float(v) for v in link.findtext("pose").split()[:2])
            c, s = math.cos(mpose[5]), math.sin(mpose[5])
            out.append((name, mpose[0] + c * x - s * y, mpose[1] + s * x + c * y,
                        name.startswith("cuadrado_rojo")))
    return out


def _quat_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def static_transform_3d(path, parent, child):
    """4x4 pose of `child` in `parent` from /tf_static."""
    from rclpy.serialization import deserialize_message
    from tf2_msgs.msg import TFMessage
    reader = _open(path, ["/tf_static"])
    up = {}
    while reader.has_next():
        _, data, _ = reader.read_next()
        for tf in deserialize_message(data, TFMessage).transforms:
            m = np.eye(4)
            m[:3, :3] = _quat_matrix(tf.transform.rotation)
            t = tf.transform.translation
            m[:3, 3] = (t.x, t.y, t.z)
            up[tf.child_frame_id] = (tf.header.frame_id, m)
    out, frame = np.eye(4), child
    while frame != parent:
        if frame not in up:
            raise KeyError(f"no static chain {parent} -> {child} (stuck at {frame})")
        p, m = up[frame]
        out = m @ out
        frame = p
    return out


def read_frames(path, every=1):
    """(intrinsics, optical frame id, [(stamp, bgr, depth)]) with colour/depth paired by stamp."""
    from cv_bridge import CvBridge
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import CameraInfo, Image
    bridge = CvBridge()
    reader = _open(path, [COLOR, DEPTH, INFO])
    colors, depths, info = {}, {}, None
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic == INFO:
            if info is None:
                info = deserialize_message(data, CameraInfo)
            continue
        msg = deserialize_message(data, Image)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if topic == COLOR:
            colors[stamp] = bridge.imgmsg_to_cv2(msg, "bgr8")
        else:
            d = bridge.imgmsg_to_cv2(msg, "passthrough").astype(np.float32)
            if msg.encoding == "16UC1":                       # millimetres
                d = d / 1000.0
            depths[stamp] = d
    stamps = sorted(set(colors) & set(depths))[::every]
    return (Intrinsics.from_k(info.k), info.header.frame_id,
            [(t, colors[t], depths[t]) for t in stamps], len(colors), len(depths))


def to_map(pose, base_from_optical, p):
    """Optical-frame point -> map (2D robot pose, 3D camera mount)."""
    q = base_from_optical @ np.append(p, 1.0)
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return pose[0] + c * q[0] - s * q[1], pose[1] + s * q[0] + c * q[1]


def draw_frame(ax, bgr, blobs, title):
    ax.imshow(bgr[..., ::-1])
    for b in blobs:
        u0, v0, w, h = b.bbox
        color = "lime" if b.accepted else "yellow"
        ax.add_patch(plt.Rectangle((u0, v0), w, h, fill=False, ec=color, lw=1.5))
        label = (f"{b.depth:.2f} m" if b.accepted else b.rejected_by)
        ax.text(u0, v0 - 3, label, color=color, fontsize=7, weight="bold")
    ax.set_title(title, fontsize=8)
    ax.axis("off")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("run")
    parser.add_argument("--world", required=True)
    parser.add_argument("--every", type=int, default=1, help="use every n-th frame")
    parser.add_argument("--base-frame", default="base_footprint")
    parser.add_argument("--out-dir")
    args = parser.parse_args(argv)
    out_dir = args.out_dir or args.run
    name = run_info(args.run).get("name", os.path.basename(os.path.normpath(args.run)))

    k, optical, frames, n_color, n_depth = read_frames(args.run, args.every)
    base_from_optical = static_transform_3d(args.run, args.base_frame, optical)
    slam = read_tf_trajectory(args.run, "map", args.base_frame)
    stamps = np.array([t for t, _, _ in frames])
    inside = (stamps >= slam.t[0]) & (stamps <= slam.t[-1])
    frames = [f for f, ok in zip(frames, inside) if ok]
    poses = interpolate(slam, stamps[inside])
    # Ground truth too: the detector's own error (true pose) apart from SLAM's.
    gt = read_odometry(args.run, ["/ground_truth/odom"])["/ground_truth/odom"]
    gt_poses = interpolate(gt, np.clip(stamps[inside], gt.t[0], gt.t[-1]))
    boxes = world_boxes(args.world)
    cfg = DetectorConfig()

    gates, hits, examples = {}, [], {}
    for n, (t, bgr, depth) in enumerate(frames):
        blobs = detect(bgr, depth, k, cfg, base_from_optical)
        pose = (poses.x[n], poses.y[n], poses.yaw[n])
        for b in blobs:
            gates[b.rejected_by or "accepted"] = gates.get(b.rejected_by or "accepted", 0) + 1
            key = b.rejected_by or "accepted"
            if b.accepted:
                mx, my = to_map(pose, base_from_optical, b.point)
                near = min(boxes, key=lambda bx: math.hypot(bx[1] - mx, bx[2] - my))
                dist = math.hypot(near[1] - mx, near[2] - my)
                what = (("victim" if near[3] else "false victim") if dist < MATCH_RADIUS
                        else "nothing")
                tx, ty = to_map((gt_poses.x[n], gt_poses.y[n], gt_poses.yaw[n]),
                                base_from_optical, b.point)
                true_err = min(math.hypot(bx[1] - tx, bx[2] - ty) for bx in boxes)
                hits.append((t, mx, my, what, near[0], dist, b.depth, true_err))
                key = f"accepted: {what}"
            # Keep the clearest example of each outcome (biggest blob).
            if key not in examples or b.area > examples[key][3]:
                examples[key] = (t, bgr, blobs, b.area)

    print(f"{name}: {len(frames)} frames with SLAM pose ({n_color} colour, {n_depth} depth), "
          f"optical frame {optical}, fx {k.fx:.1f}")
    print("blobs by outcome:")
    for g, c in sorted(gates.items(), key=lambda kv: -kv[1]):
        print(f"  {g:>12}: {c}")
    print(f"accepted detections: {len(hits)}")
    for what in ("victim", "false victim", "nothing"):
        sel = [h for h in hits if h[3] == what]
        if sel:
            errs = [h[5] for h in sel]
            print(f"  near a {what:>12}: {len(sel):4d}  "
                  f"(median {np.median(errs):.3f} m from it)" if what != "nothing" else
                  f"  near {what:>14}: {len(sel):4d}")
    for bname, bx, by, victim in boxes:
        sel = [h for h in hits if h[4] == bname and h[3] != "nothing"]
        err = (f", median error {np.median([h[5] for h in sel]):.3f} m with the SLAM pose, "
               f"{np.median([h[7] for h in sel]):.3f} m with the true pose" if sel else "")
        print(f"  {bname:>17} ({'victim' if victim else 'false'}) at ({bx:.2f}, {by:.2f}): "
              f"{len(sel)} detections{err}")

    # Map figure.
    fig, ax = plt.subplots(figsize=(7.5, 6.5))
    map_path = os.path.join(args.run, "live_map.npz")
    if os.path.exists(map_path):
        m = np.load(map_path)
        data, res, origin = m["data"].astype(int), float(m["res"]), m["origin"]
        h, w = data.shape
        ax.imshow(np.where(data < 0, 0.6, 1 - data / 100.0), cmap="gray", vmin=0, vmax=1,
                  origin="lower", extent=(origin[0], origin[0] + w * res,
                                          origin[1], origin[1] + h * res))
    for bname, bx, by, victim in boxes:
        ax.add_patch(plt.Rectangle((bx - 0.125, by - 0.125), 0.25, 0.25,
                                   color="red" if victim else "blue", alpha=0.5))
        ax.add_patch(plt.Circle((bx, by), MATCH_RADIUS, fill=False, ls="--",
                                ec="red" if victim else "blue"))
    colors = {"victim": "red", "false victim": "blue", "nothing": "orange"}
    for what, c in colors.items():
        sel = [h for h in hits if h[3] == what]
        if sel:
            ax.scatter([h[1] for h in sel], [h[2] for h in sel], s=6, c=c, ec="k", lw=0.2,
                       label=f"accepted, near {what}: {len(sel)}")
    ax.plot(poses.x, poses.y, color="tab:green", lw=0.6, alpha=0.6, label="SLAM path")
    ax.legend(fontsize=8, loc="upper right")
    ax.set_aspect("equal")
    xs = [b[1] for b in boxes] + list(poses.x)
    ys = [b[2] for b in boxes] + list(poses.y)
    ax.set_xlim(min(xs) - 1, max(xs) + 1)
    ax.set_ylim(min(ys) - 1, max(ys) + 1)
    ax.set_title(f"{name}: detector (gates 1-4) on every frame, placed in map\n"
                 "squares = true boxes (red victim, blue false), dashed = 0.3 m", fontsize=9)
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, "detections_map.png"), dpi=120)

    # Example frames.
    keys = sorted(examples)
    cols = 3
    rows = max(1, math.ceil(len(keys) / cols))
    fig, axes = plt.subplots(rows, cols, figsize=(4 * cols, 3.2 * rows), squeeze=False)
    for ax in axes.ravel():
        ax.axis("off")
    for ax, key in zip(axes.ravel(), keys):
        t, bgr, blobs, _ = examples[key]
        draw_frame(ax, bgr, blobs, f"{key} (t = {t - stamps[0]:.0f} s)")
    fig.suptitle(f"{name}: example frames (green = accepted with depth, yellow = rejected "
                 "and by which gate)", fontsize=10)
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, "detections_frames.png"), dpi=110)
    print(f"images: {out_dir}/detections_map.png, {out_dir}/detections_frames.png")


if __name__ == "__main__":
    main()
