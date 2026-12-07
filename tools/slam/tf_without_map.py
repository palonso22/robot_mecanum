#!/usr/bin/env python3
"""Relay a recorded /tf without the SLAM's map -> odom, for replaying a run through another
SLAM (tools/slam/replay_toolbox.sh).

    python3 tools/slam/tf_without_map.py   (subscribes /tf_recorded, publishes /tf)

A run recorded with our SLAM has its map -> odom in /tf; a second SLAM fed the same recording
would get it too, and TF would have two parents' worth of map -> odom. `ros2 bag play
--remap /tf:=/tf_recorded` plus this relay passes every other transform (odometry's
odom -> base_footprint, the wheels', ...) unchanged.
"""
import rclpy
from rclpy.node import Node
from tf2_msgs.msg import TFMessage


class Relay(Node):
    def __init__(self):
        super().__init__("tf_without_map")
        self.declare_parameter("drop_parent", "map")
        self.drop = self.get_parameter("drop_parent").value
        self.pub = self.create_publisher(TFMessage, "/tf", 100)
        self.create_subscription(TFMessage, "/tf_recorded", self.on_tf, 100)

    def on_tf(self, msg):
        keep = [t for t in msg.transforms if t.header.frame_id != self.drop]
        if keep:
            self.pub.publish(TFMessage(transforms=keep))


def main():
    rclpy.init()
    node = Relay()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
