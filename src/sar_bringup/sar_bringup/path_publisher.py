"""Live trajectories for RViz: what the robot believes vs what really happened.

Every `period_s` it looks up, in `fixed_frame` (default `odom`):

- `estimate_frame` (default `base_footprint`): the pose the robot's own estimate gives.
  In Stage 0 that is wheel odometry; once SLAM runs, set `fixed_frame:=map` to see the
  SLAM estimate instead.
- `truth_frame` (default `ground_truth_base`): the simulator's true pose, published on TF
  by yahboom_rosmaster_gazebo's `ground_truth_tf.py`, already aligned with `odom`.

and appends each to a `nav_msgs/Path` (`/sar/path/estimate`, `/sar/path/ground_truth`).
The gap between the two lines is the drift. A pose is only appended after the robot moved
`min_step_m` or turned `min_turn_rad`, so a robot standing still adds nothing.
"""
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from tf2_ros import Buffer, TransformException, TransformListener


def _yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class PathPublisher(Node):
    def __init__(self):
        super().__init__("path_publisher")
        self.fixed_frame = self.declare_parameter("fixed_frame", "odom").value
        frames = {
            "estimate": self.declare_parameter("estimate_frame", "base_footprint").value,
            "ground_truth": self.declare_parameter("truth_frame", "ground_truth_base").value,
        }
        period = self.declare_parameter("period_s", 0.2).value
        self.min_step = self.declare_parameter("min_step_m", 0.01).value
        self.min_turn = self.declare_parameter("min_turn_rad", 0.02).value

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tracks = {}
        for name, frame in frames.items():
            path = Path()
            path.header.frame_id = self.fixed_frame
            self.tracks[name] = {
                "frame": frame,
                "path": path,
                "last": None,
                "pub": self.create_publisher(Path, f"/sar/path/{name}", 1),
                "warned": False,
            }
        self.create_timer(period, self.update)
        self.get_logger().info(
            f"Paths in '{self.fixed_frame}': estimate = '{frames['estimate']}', "
            f"ground truth = '{frames['ground_truth']}'")

    def update(self):
        for name, track in self.tracks.items():
            try:
                tf = self.tf_buffer.lookup_transform(
                    self.fixed_frame, track["frame"], rclpy.time.Time())
            except TransformException as error:
                if not track["warned"]:
                    self.get_logger().warning(
                        f"{name}: no transform {self.fixed_frame} -> {track['frame']} yet "
                        f"({error}); will keep trying")
                    track["warned"] = True
                continue
            t = tf.transform.translation
            yaw = _yaw(tf.transform.rotation)
            last = track["last"]
            if last is not None:
                moved = math.hypot(t.x - last[0], t.y - last[1])
                turned = abs(math.atan2(math.sin(yaw - last[2]), math.cos(yaw - last[2])))
                if moved < self.min_step and turned < self.min_turn:
                    continue
            track["last"] = (t.x, t.y, yaw)
            pose = PoseStamped()
            pose.header = tf.header
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = t.x, t.y, t.z
            pose.pose.orientation = tf.transform.rotation
            track["path"].poses.append(pose)
            track["path"].header.stamp = tf.header.stamp
            track["pub"].publish(track["path"])


def main(args=None):
    rclpy.init(args=args)
    node = PathPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
