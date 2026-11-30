#!/usr/bin/env python3
"""Save the victims the robot reports (latched /sar/victims, map frame) to a .json file.

    python3 tools/perception/save_victims.py bags/<run>/victims_live.json [--world W.world]

Run it while the perception node is still up (explore_run.sh does, with perception:=true).
With --world, also prints the score from tools/eval/victims.py.
"""
import argparse
import json
import os
import sys

import rclpy
from geometry_msgs.msg import PoseArray
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(HERE)), "tools", "eval"))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--world")
    args = ap.parse_args()
    rclpy.init()
    node = rclpy.create_node("save_victims")
    got = {}
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(PoseArray, "/sar/victims", lambda m: got.setdefault("m", m), qos)
    for _ in range(20):
        if "m" in got:
            break
        rclpy.spin_once(node, timeout_sec=0.5)
    victims = [(p.position.x, p.position.y) for p in got["m"].poses] if "m" in got else []
    with open(args.out, "w") as f:
        json.dump({"victims": victims, "received": "m" in got}, f, indent=2)
    print(f"saved {len(victims)} victims to {args.out}"
          + ("" if "m" in got else " (nothing received on /sar/victims)"))
    if args.world:
        from victims import score, summary, world_boxes
        print(summary(score(victims, world_boxes(args.world))))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
