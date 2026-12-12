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

import numpy as np
from geometry_msgs.msg import PoseStamped
from rclpy.duration import Duration

from slam_v2.geometry import relative_pose, t2v, v2t
from slam_v2.icp import icp
from slam_v2.preprocessing import Scan, is_usable, preprocess_scan

from nav_msgs.msg import Odometry


def _yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _tf_to_pose(tf):
    """TransformStamped -> (x, y, theta)."""
    t = tf.transform.translation
    return np.array([t.x, t.y, _yaw(tf.transform.rotation)])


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

        self.laser_in_base = None    # 3x3 matrix: base_footprint -> laser (static mount)
        self.prev_odom = None        # odometry pose at the previous scan
        self.prev_points = None      # previous scan's points, in the base frame
        self.pose = np.zeros(3)      # estimated pose (x, y, theta)
        self.pose_pub = self.create_publisher(PoseStamped, "/slam/pose", 10)
        self.gt_first = None        # first ground-truth pose (the world origin of our comparison)
        self.gt_pose = None         # latest ground-truth pose, relative to gt_first
        self.create_subscription(Odometry, "/ground_truth/odom", self.on_ground_truth, 10)

    def on_scan(self, msg):
        self.scans += 1
        self.last_scan = msg
        stamp = Time.from_msg(msg.header.stamp)
        try:
            if self.laser_in_base is None:          # the LiDAR mount: read it once
                tf = self.tf_buffer.lookup_transform(self.base_frame, msg.header.frame_id, Time())
                self.laser_in_base = v2t(_tf_to_pose(tf))
            try:
                # 1. best option: the odometry AT the scan's time
                tf = self.tf_buffer.lookup_transform(self.odom_frame, self.base_frame, stamp)
            except TransformException:
                # 2. fallback: the latest odometry (scans arrive ~10 ms before their odometry)
                tf = self.tf_buffer.lookup_transform(self.odom_frame, self.base_frame, Time())
        except TransformException as e:
            self.get_logger().warn(f"scan skipped: {e}", throttle_duration_sec=5.0)
            return
        odom = _tf_to_pose(tf)

        ranges = np.asarray(msg.ranges, dtype=float)
        angles = msg.angle_min + np.arange(len(ranges)) * msg.angle_increment
        scan = Scan(ranges, angles, odom, stamp.nanoseconds * 1e-9)
        points = preprocess_scan(scan, min_range=max(msg.range_min, 0.05),
                                 max_range=msg.range_max)

        # laser frame -> base frame, so ICP measures the motion of the robot's base
        R_l, t_l = self.laser_in_base[:2, :2], self.laser_in_base[:2, 2]
        points = points @ R_l.T + t_l

        if not is_usable(points):
            return
        if self.prev_points is not None:
            self.pose = self.update_pose(odom, points)
        self.prev_odom, self.prev_points = odom, points
        self.publish_pose(msg.header.stamp)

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

        x, y, th = self.pose                                          # ← new
        text += f"; slam ({x:.2f}, {y:.2f}, {math.degrees(th):.0f} deg)"   # ← new


        if self.gt_pose is not None:
            gx, gy, gth = self.gt_pose
            text += f"; truth ({gx:.2f}, {gy:.2f}, {math.degrees(gth):.0f} deg)"
            slam_err = np.hypot(x - gx, y - gy)
            text += f"; slam error {slam_err * 100:.1f} cm"

        self.get_logger().info(text)


    def update_pose(self, odom, points):
        """New global pose, using ICP between the previous and the current scan."""
        guess = relative_pose(self.prev_odom, odom)
        T0 = v2t(guess)
        R0, t0 = T0[:2, :2], T0[:2, 2]

        R, t, _, converged = icp(points, self.prev_points, R0, t0)

        if converged:
            Z = np.eye(3)
            Z[:2, :2] = R
            Z[:2, 2] = t
        else:
            self.get_logger().warn("ICP did not converge, using odometry",
                                   throttle_duration_sec=2.0)
            Z = T0                     # fall back to the wheel odometry

        return t2v(v2t(self.pose) @ Z)


    def on_ground_truth(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        pose = np.array([p.x, p.y, _yaw(q)])
        if self.gt_first is None:
            self.gt_first = pose
        self.gt_pose = relative_pose(self.gt_first, pose)



    def publish_pose(self, stamp):
        msg = PoseStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = self.odom_frame
        x, y, theta = self.pose
        msg.pose.position.x, msg.pose.position.y = float(x), float(y)
        msg.pose.orientation.z = math.sin(theta / 2.0)
        msg.pose.orientation.w = math.cos(theta / 2.0)
        self.pose_pub.publish(msg)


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
