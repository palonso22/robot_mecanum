"""The SLAM node (skeleton: no SLAM yet).

    ros2 launch slam_v2 slam.launch.py [use_sim_time:=true]
    (or stage0.launch.py slam:=true slam_type:=v2)

What the rest of the robot expects from a SLAM (navigation, exploration, mission and
perception read these, as they did from the first SLAM on branch `slam`):

- in:  /scan (sensor_msgs/LaserScan) and TF odom -> base_footprint (wheel odometry) and
       base_footprint -> laser (the LiDAR mount, static);
- out: /map (nav_msgs/OccupancyGrid, transient local, ~1 Hz) and TF map -> odom;
       optional: /slam/pose (PoseStamped), /slam/keyframes (PoseArray, perception moves the
       victims with them after a loop closure).

For now the node only subscribes to /scan, reads the odometry from TF and logs what it
receives every few seconds. It publishes nothing, so navigation can't run on it yet.
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener


def _yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class SlamNode(Node):
    def __init__(self):
        super().__init__("slam_v2")
        p = lambda name, default: self.declare_parameter(name, default).value  # noqa: E731
        self.map_frame = p("map_frame", "map")
        self.odom_frame = p("odom_frame", "odom")
        self.base_frame = p("base_frame", "base_footprint")
        scan_topic = p("scan_topic", "/scan")
        self.scans = 0
        self.last_scan = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=True)
        self.create_subscription(LaserScan, scan_topic, self.on_scan, qos_profile_sensor_data)
        self.create_timer(p("report_period_s", 5.0), self.report)
        self.get_logger().info(f"slam_v2 skeleton: listening to {scan_topic} and TF "
                               f"{self.odom_frame} -> {self.base_frame}; publishing nothing yet")

    def on_scan(self, msg):
        self.scans += 1
        self.last_scan = msg

    def report(self):
        if self.last_scan is None:
            self.get_logger().info("no scan received yet")
            return
        s = self.last_scan
        text = (f"{self.scans} scans; last: {len(s.ranges)} rays, frame {s.header.frame_id}, "
                f"{s.range_min:.2f}-{s.range_max:.1f} m")
        try:
            tf = self.tf_buffer.lookup_transform(self.odom_frame, self.base_frame, Time())
            t = tf.transform.translation
            text += (f"; odometry ({t.x:.2f}, {t.y:.2f}, "
                     f"{math.degrees(_yaw(tf.transform.rotation)):.0f} deg)")
        except TransformException as e:
            text += f"; no odometry in TF ({e.__class__.__name__})"
        self.get_logger().info(text)


def main(args=None):
    rclpy.init(args=args)
    node = SlamNode()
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
