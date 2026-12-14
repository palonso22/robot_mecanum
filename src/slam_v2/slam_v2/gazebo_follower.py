"""Show a replayed recording in Gazebo: a copy of the robot follows the recorded ground truth.

Gazebo can't play a bag (it simulates; it doesn't replay messages). Instead this node:

1. builds the robot model from its xacro (xacro -> URDF -> SDF), removes its sensors and makes
   it static: a "ghost" that only shows where the robot was, with no physics and no plugins;
2. spawns it in the running Gazebo world (`ign service .../create`), retrying until the
   world is up;
3. on every /ground_truth/odom message (from the bag), at most `rate_hz` times a second,
   moves the ghost to that pose (`ign service .../set_pose`).

The Gazebo server is started by replay.launch.py with no ROS bridges, so it publishes no
/clock, /scan or /tf that would mix with the bag's. Ground truth is in Gazebo's world frame,
so the ghost needs no alignment.
"""
import os
import re
import subprocess
import xml.etree.ElementTree as ET

import rclpy
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
from rclpy.node import Node

MODEL_NAME = "replay_robot"


def ghost_sdf():
    """The robot's SDF without sensors, static (no physics: we set its pose ourselves)."""
    xacro_file = os.path.join(get_package_share_directory("yahboom_rosmaster_description"),
                              "urdf", "robots", "rosmaster_x3.urdf.xacro")
    urdf = subprocess.run(["xacro", xacro_file], check=True, capture_output=True, text=True).stdout
    urdf_path = "/tmp/slam_v2_replay_robot.urdf"
    with open(urdf_path, "w") as f:
        f.write(urdf)
    sdf = subprocess.run(["ign", "sdf", "-p", urdf_path], check=True, capture_output=True,
                         text=True).stdout
    # drop attributes like ignition:expressed_in='...' (an undeclared XML prefix that Python's
    # parser rejects; they sit in the collision blocks, which are removed below anyway)
    sdf = re.sub(r"\s[A-Za-z_]+:[A-Za-z_]+=('[^']*'|\"[^\"]*\")", "", sdf)
    root = ET.fromstring(sdf)
    model = root.find("model")
    model.set("name", MODEL_NAME)
    for parent in model.iter():
        for child in list(parent):
            if child.tag in ("sensor", "plugin", "collision"):
                parent.remove(child)
    static = ET.SubElement(model, "static")
    static.text = "true"
    return ET.tostring(root, encoding="unicode")


class GazeboFollower(Node):
    def __init__(self):
        super().__init__("gazebo_follower")
        self.world = self.declare_parameter("world_name", "maze_6x5_v1").value
        self.period = 1.0 / self.declare_parameter("rate_hz", 10.0).value
        self.sdf_path = "/tmp/slam_v2_replay_robot.sdf"
        with open(self.sdf_path, "w") as f:
            f.write(ghost_sdf())
        self.spawned = False
        self.call = None             # the set_pose call in flight (never more than one)
        self.last_sent = 0.0         # wall time of the last set_pose
        self.pending = None          # newest ground-truth pose not sent yet
        self.create_subscription(Odometry, "/ground_truth/odom", self.on_ground_truth, 10)
        self.create_timer(1.0, self.try_spawn)
        self.create_timer(0.02, self.send)

    def service(self, name, reqtype, req, timeout_ms=2000):
        return ["ign", "service", "-s", f"/world/{self.world}/{name}",
                "--reqtype", reqtype, "--reptype", "ignition.msgs.Boolean",
                "--timeout", str(timeout_ms), "--req", req]

    def try_spawn(self):
        if self.spawned:
            return
        req = f'sdf_filename: "{self.sdf_path}", name: "{MODEL_NAME}", allow_renaming: false'
        out = subprocess.run(self.service("create", "ignition.msgs.EntityFactory", req),
                             capture_output=True, text=True)
        if "data: true" in out.stdout:
            self.spawned = True
            self.get_logger().info(f"robot copy spawned in Gazebo world '{self.world}'")
        else:
            self.get_logger().info("waiting for the Gazebo world...", throttle_duration_sec=5.0)

    def on_ground_truth(self, msg):
        self.pending = msg.pose.pose

    def send(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if (not self.spawned or self.pending is None or now - self.last_sent < self.period
                or (self.call is not None and self.call.poll() is None)):
            return
        p, q = self.pending.position, self.pending.orientation
        req = (f'name: "{MODEL_NAME}", position: {{x: {p.x}, y: {p.y}, z: {p.z}}}, '
               f'orientation: {{x: {q.x}, y: {q.y}, z: {q.z}, w: {q.w}}}')
        self.call = subprocess.Popen(self.service("set_pose", "ignition.msgs.Pose", req, 500),
                                     stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.last_sent, self.pending = now, None


def main(args=None):
    rclpy.init(args=args)
    node = GazeboFollower()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
