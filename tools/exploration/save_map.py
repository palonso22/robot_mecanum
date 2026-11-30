#!/usr/bin/env python3
"""Save the live /map (latched) to a .npz: data (int8, -1 / 0-100), res, origin.

    python3 tools/exploration/save_map.py bags/<run>/live_map.npz

Run it while SLAM is still up (inside the container, `source install/setup.bash`). The bag
recorder doesn't record /map, so this is how the map the robot ended with is kept for
explore_eval.py.
"""
import sys

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


def main():
    rclpy.init()
    node = rclpy.create_node("save_map")
    got = {}
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(OccupancyGrid, "/map", lambda m: got.setdefault("m", m), qos)
    for _ in range(30):
        if "m" in got:
            break
        rclpy.spin_once(node, timeout_sec=0.5)
    if "m" not in got:
        sys.exit("no /map received in 15 s")
    m = got["m"]
    data = np.array(m.data, dtype=np.int8).reshape(m.info.height, m.info.width)
    np.savez(sys.argv[1], data=data, res=m.info.resolution,
             origin=(m.info.origin.position.x, m.info.origin.position.y))
    print(f"saved {sys.argv[1]}: {data.shape[1]}x{data.shape[0]} cells at {m.info.resolution} m")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
