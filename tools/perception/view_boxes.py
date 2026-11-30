#!/usr/bin/env python3
"""Stage 6a test data: drive the robot to look at every box of a victim world.

    python3 tools/perception/view_boxes.py <world>.world [--per-box 3] [--timeout 120]

The explorer drives to where the LiDAR hasn't seen, not to where the camera sees the boxes,
so its recordings have few good views of them. This script uses the world's *true* box
positions (fine for collecting test data, not for the robot's own decisions) and sends the
robot, through `navigate_to_pose` (our navigator or Nav2), to `--per-box` viewpoints around
each box, facing it:

- candidates on circles of 0.8, 1.2 and 1.8 m round the box, every 15 degrees;
- kept if it is open (0.30 m clear of every wall and box), reachable from the start
  without squeezing through any gap under 0.36 m (checked on the exact geometry), and the
  camera sees the box (no wall crosses the line from the viewpoint to the box centre);
- per box, up to `--per-box` viewpoints spread as far apart in angle as possible, nearest
  distance first; boxes in order of distance, from wherever the robot is.

Run it with the simulator, SLAM and navigation up and the camera recorded (views_run.sh does
all of it). Prints, per viewpoint, whether it was reached.
"""
import argparse
import math
import os
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from scipy.spatial import cKDTree
from tf2_ros import Buffer, TransformException, TransformListener

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, os.path.join(REPO, "tools", "exploration"))
sys.path.insert(0, os.path.join(REPO, "tools", "eval"))

from explore_eval import world_obstacles  # noqa: E402
from detector_from_bag import world_boxes  # noqa: E402

RADII = (0.8, 1.2, 1.8)
STEP_DEG = 15
CLEAR = 0.30                 # m around a viewpoint
# m; gaps narrower than this are avoided on the way there. 0.45 (where gap mode starts)
# left some boxes with no viewpoint at all: they stand in narrow passages on purpose.
# 0.36 keeps 2-3 viewpoints per box in maze_1/2/3 and avoids the 0.275 and 0.33 m gaps.
WIDE = 0.36
GRID = 0.02                  # m, reachability grid


def line_clear(tree, a, b, skip_radius, step=0.02):
    """No obstacle point within 1.5 cm of the segment a -> b, except near b (the box)."""
    n = max(2, int(math.hypot(b[0] - a[0], b[1] - a[1]) / step))
    pts = np.linspace(a, b, n)
    pts = pts[np.hypot(pts[:, 0] - b[0], pts[:, 1] - b[1]) > skip_radius]
    return len(pts) == 0 or tree.query(pts)[0].min() > 0.015


def reachable_area(tree, pts, start=(0.0, 0.0)):
    """(grid origin, boolean grid) of where the robot's centre can get from `start` with
    WIDE/2 to every obstacle, i.e. without passing a gap under WIDE."""
    from scipy import ndimage
    lo, hi = pts.min(0) - 0.1, pts.max(0) + 0.1
    xs, ys = np.arange(lo[0], hi[0], GRID), np.arange(lo[1], hi[1], GRID)
    gx, gy = np.meshgrid(xs, ys)
    d = tree.query(np.stack([gx.ravel(), gy.ravel()], 1))[0].reshape(gx.shape)
    free = d >= WIDE / 2
    labels, _ = ndimage.label(free)
    si, sj = int((start[1] - lo[1]) / GRID), int((start[0] - lo[0]) / GRID)
    return lo, labels == labels[si, sj]


def viewpoints(world_path, per_box):
    walls, box_pts = world_obstacles(world_path)
    pts = np.concatenate([walls, box_pts])
    everything = cKDTree(pts)
    only_walls = cKDTree(walls)
    lo, reach = reachable_area(everything, pts)
    def reachable(p):
        i, j = int((p[1] - lo[1]) / GRID), int((p[0] - lo[0]) / GRID)
        return 0 <= i < reach.shape[0] and 0 <= j < reach.shape[1] and reach[i, j]
    out = []
    for name, bx, by, victim in world_boxes(world_path):
        cands = []
        for r in RADII:
            for k in range(0, 360, STEP_DEG):
                a = math.radians(k)
                p = (bx + r * math.cos(a), by + r * math.sin(a))
                if everything.query(p)[0] < CLEAR or not reachable(p):
                    continue
                if not line_clear(only_walls, p, (bx, by), 0.2):
                    continue
                cands.append((r, k, p))
        chosen = []
        for r, k, p in sorted(cands):                       # nearest ring first
            if all(min(abs(k - k2), 360 - abs(k - k2)) >= 60 for _, k2, _ in chosen):
                chosen.append((r, k, p))
            if len(chosen) == per_box:
                break
        yaw_to = lambda p: math.atan2(by - p[1], bx - p[0])  # noqa: E731
        out.append((name, victim, (bx, by), [(p, yaw_to(p), r) for r, _, p in chosen]))
    return out


class Viewer(Node):
    def __init__(self):
        super().__init__("view_boxes")
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.cmd = self.create_publisher(Twist, "/cmd_vel", 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def pose(self):
        try:
            t = self.tf_buffer.lookup_transform("map", "base_footprint", Time()).transform
        except TransformException:
            return None
        q = t.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return t.translation.x, t.translation.y, yaw

    def go(self, xy, yaw, timeout):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.pose.position.x, goal.pose.pose.position.y = xy
        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)
        f = self.nav.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, f)
        handle = f.result()
        if not handle.accepted:
            return "rejected"
        rf = handle.get_result_async()
        t0 = self.get_clock().now().nanoseconds * 1e-9
        while not rf.done():
            rclpy.spin_once(self, timeout_sec=0.2)
            if self.get_clock().now().nanoseconds * 1e-9 - t0 > timeout:
                handle.cancel_goal_async()
                return "timeout"
        return {4: "reached", 5: "cancelled", 6: "aborted"}.get(rf.result().status, "?")

    def face(self, yaw, hold=2.0):
        """Turn on the spot to face the box, then hold still `hold` s of sim time. The
        navigator ignores the goal's heading; every viewpoint has 0.25 m of clearance, more
        than a turn on the spot sweeps (0.19 m), so turning there is safe."""
        clock = lambda: self.get_clock().now().nanoseconds * 1e-9  # noqa: E731
        t0 = clock()
        while clock() - t0 < 20.0:
            rclpy.spin_once(self, timeout_sec=0.05)
            p = self.pose()
            if p is None:
                continue
            err = math.atan2(math.sin(yaw - p[2]), math.cos(yaw - p[2]))
            if abs(err) < 0.05:
                break
            msg = Twist()
            msg.angular.z = max(-0.8, min(0.8, 1.5 * err))
            self.cmd.publish(msg)
        self.cmd.publish(Twist())
        t0 = clock()
        while clock() - t0 < hold:
            rclpy.spin_once(self, timeout_sec=0.05)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("world")
    ap.add_argument("--per-box", type=int, default=3)
    ap.add_argument("--timeout", type=float, default=120.0, help="s of sim time per goal")
    args = ap.parse_args()
    plan = viewpoints(args.world, args.per_box)
    rclpy.init()
    node = Viewer()
    node.get_logger().info("waiting for navigate_to_pose and the robot's pose")
    node.nav.wait_for_server()
    while node.pose() is None:
        rclpy.spin_once(node, timeout_sec=0.5)
    here = node.pose()[:2]
    plan.sort(key=lambda b: math.hypot(b[2][0] - here[0], b[2][1] - here[1]))
    summary = []
    for name, victim, (bx, by), views in plan:
        if not views:
            print(f"{name}: no viewpoint found", flush=True)
        for (x, y), yaw, r in views:
            res = node.go((x, y), yaw, args.timeout)
            if res == "reached":
                node.face(yaw)
            print(f"{name} ({'victim' if victim else 'false'}): view at ({x:.2f}, {y:.2f}) "
                  f"{r:.1f} m away -> {res}", flush=True)
            summary.append(res)
    print(f"viewpoints reached: {summary.count('reached')} / {len(summary)}", flush=True)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
