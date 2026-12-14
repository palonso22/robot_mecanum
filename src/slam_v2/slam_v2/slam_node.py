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

from slam_v2.geometry import normalize_angle, relative_pose, t2v, v2t
from slam_v2.icp import icp
from slam_v2.preprocessing import Scan, is_usable, preprocess_scan
from slam_v2.pose_graph import PoseGraph
from slam_v2 import viz

from geometry_msgs.msg import PoseArray
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import PointCloud2
from visualization_msgs.msg import MarkerArray



def _yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _tf_to_pose(tf):
    """TransformStamped -> (x, y, theta)."""
    t = tf.transform.translation
    return np.array([t.x, t.y, _yaw(tf.transform.rotation)])


class SlamNode(Node):

    KF_OMEGA = np.diag([1 / 0.02**2, 1 / 0.02**2, 1 / np.deg2rad(1.0)**2])   # σ = 2 cm, 2 cm, 1°

    LOOP_OMEGA = np.diag([1 / 0.05**2, 1 / 0.05**2, 1 / np.deg2rad(2.0)**2])   # σ = 5 cm, 5 cm, 2°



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
        self.graph = PoseGraph()
        self.kf_points = []
        self.kf_odom = []

        # for RViz (launch/replay.launch.py): graph, ground truth and current scan, all in odom
        self.keyframes_pub = self.create_publisher(PoseArray, "/slam/keyframes", 10)
        self.graph_pub = self.create_publisher(MarkerArray, "/slam/graph", 10)
        self.gt_path_pub = self.create_publisher(Path, "/slam/ground_truth_path", 10)
        self.gt_pose_pub = self.create_publisher(PoseStamped, "/slam/ground_truth_pose", 10)
        self.scan_pub = self.create_publisher(PointCloud2, "/slam/scan", 10)
        self.gt_path = []            # ground-truth poses (relative to gt_first), every ~2 cm
        self.graph_published = (0, 0)   # (nodes, edges) of the last published graph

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

        self.maybe_add_keyframe(odom, points)

        self.publish_pose(msg.header.stamp)
        self.publish_scan(points, msg.header.stamp)
        if (len(self.graph.poses), len(self.graph.edges)) != self.graph_published:
            self.publish_graph(msg.header.stamp)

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


        text += f"; keyframes {len(self.graph.poses)}, edges {len(self.graph.edges)}"
        if self.graph.poses:
            kx, ky, kth = self.graph.poses[-1]
            text += f"; last kf ({kx:.2f}, {ky:.2f}, {math.degrees(kth):.0f} deg)"

        self.get_logger().info(text)


    def update_pose(self, odom, points):
        """New global pose, using ICP between the previous and the current scan."""
        guess = relative_pose(self.prev_odom, odom)
        z, ok = self.match(points, self.prev_points, guess)   # z = guess if ICP failed/rejected
        return t2v(v2t(self.pose) @ v2t(z))


    def on_ground_truth(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        pose = np.array([p.x, p.y, _yaw(q)])
        if self.gt_first is None:
            self.gt_first = pose
        self.gt_pose = relative_pose(self.gt_first, pose)

        last = self.gt_path[-1] if self.gt_path else None
        if (last is None or math.hypot(*(self.gt_pose[:2] - last[:2])) > 0.02
                or abs(normalize_angle(self.gt_pose[2] - last[2])) > np.deg2rad(2)):
            self.gt_path.append(self.gt_pose)
            self.gt_path_pub.publish(viz.path_msg(self.gt_path, self.odom_frame,
                                                  msg.header.stamp))
            gt = PoseStamped()
            gt.header.frame_id, gt.header.stamp = self.odom_frame, msg.header.stamp
            gt.pose = viz.to_pose(self.gt_pose)
            self.gt_pose_pub.publish(gt)

    def publish_scan(self, points, stamp):
        """The scan (base frame) drawn at the SLAM pose, so you can see if walls line up."""
        T = v2t(self.pose)
        world = points @ T[:2, :2].T + T[:2, 2]
        self.scan_pub.publish(viz.cloud_msg(world, self.odom_frame, stamp))

    def publish_graph(self, stamp):
        self.keyframes_pub.publish(viz.poses_msg(self.graph.poses, self.odom_frame, stamp))
        self.graph_pub.publish(viz.graph_msg(self.graph.poses, self.graph.edges,
                                             self.odom_frame, stamp))
        self.graph_published = (len(self.graph.poses), len(self.graph.edges))



    def publish_pose(self, stamp):
        msg = PoseStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = self.odom_frame
        x, y, theta = self.pose
        msg.pose.position.x, msg.pose.position.y = float(x), float(y)
        msg.pose.orientation.z = math.sin(theta / 2.0)
        msg.pose.orientation.w = math.cos(theta / 2.0)
        self.pose_pub.publish(msg)


    def maybe_add_keyframe(self, odom, points):
        """Create a keyframe if the robot moved enough since the last one.

        State used:
          self.graph       PoseGraph
          self.kf_points   list: the points of each keyframe (base frame)
          self.kf_odom     list: the odometry pose at each keyframe

        Steps:
          1. If there are no keyframes yet:
               add a node at (0, 0, 0), store points and odom, return.
          2. rel = relative_pose(self.kf_odom[-1], odom)
             If the distance is < 0.3 m and |angle| < 15 degrees: return (not a keyframe).
          3. ICP: source = points, target = self.kf_points[-1], initial guess = rel.
             z = the ICP result as (x, y, theta) if it converged, otherwise rel.
          4. new_pose = t2v(v2t(last keyframe's pose in the graph) @ v2t(z))
          5. Add the node, add the edge (last -> new, z, omega), store points and odom.
        """

        if len(self.kf_points) == 0:
            self.graph.add_node((0,0,0))
            self.kf_points.append(points)
            self.kf_odom.append(odom)
            return

        rel = relative_pose(self.kf_odom[-1], odom)
        dist = math.hypot(rel[0], rel[1])
        if dist < 0.3 and abs(rel[2]) < np.deg2rad(15):
            return 

        z, ok = self.match(points, self.kf_points[-1], rel)   # z = rel if ICP failed/rejected

        new_pose = t2v(v2t(self.graph.poses[-1]) @ v2t(z))
        
        prev = len(self.graph.poses) - 1
        new = self.graph.add_node(new_pose)
        omega = self.KF_OMEGA if ok else self.KF_OMEGA / 25      # σ 5x larger when it came from the wheels
        self.graph.add_edge(prev, new, z, omega)
        self.kf_points.append(points)
        self.kf_odom.append(odom)


        if self.detect_loop_closure(new):              # 2. then look for a loop closure
            iters = self.graph.optimize()              # 3. if one was added, optimize
            self.get_logger().info(f"graph optimized in {iters} iterations")
            self.pose = self.graph.poses[-1].copy()    # 4. keep the scan-to-scan pose consistent
            self.publish_graph(self.get_clock().now().to_msg())   # 5. show the corrected graph


    def match(self, points, target, guess, min_inliers=0.5, max_rmse=0.05,
              max_trans=0.3, max_rot_deg=17.0):
        """ICP from `guess`. Returns (z, ok).

        Accept ICP if it FITS the walls well, even when it disagrees with the wheels
        (collisions). Reject only a bad fit, or a jump too large to be real.
        """
        T0 = v2t(guess)
        R, t, converged, inlier_ratio, rmse = icp(points, target, T0[:2, :2], T0[:2, 2])

        Z = np.eye(3)
        Z[:2, :2], Z[:2, 2] = R, t
        z = t2v(Z)
        diff = relative_pose(guess, z)
        too_far = (math.hypot(diff[0], diff[1]) > max_trans
                   or abs(diff[2]) > np.deg2rad(max_rot_deg))


        good_fit = converged and inlier_ratio >= min_inliers and rmse <= max_rmse
        excellent_fit = converged and inlier_ratio >= 0.85 and rmse <= 0.035

        if not good_fit or (too_far and not excellent_fit):
            self.get_logger().warn(
                f"ICP rejected: inliers {inlier_ratio:.0%}, rmse {rmse * 100:.1f} cm, "
                f"vs odom {math.hypot(diff[0], diff[1]):.2f} m / {math.degrees(diff[2]):.1f} deg",
                throttle_duration_sec=1.0)
            return guess, False
        return z, True




    def detect_loop_closure(self, new, radius=1.5, skip_recent=10,
                            min_inliers=0.6, max_rmse=0.04):
        """Try to connect keyframe `new` with an old keyframe the robot sees again.

        1. Candidates: keyframes k with k < new - skip_recent, whose graph pose is
           within `radius` of the graph pose of `new`.
           If there are none, return False.
        2. Take the closest candidate.
        3. guess = relative_pose(self.graph.poses[k], self.graph.poses[new])
        4. ICP: source = self.kf_points[new], target = self.kf_points[k], from `guess`,
           with max_dist=1.0 (after drift, the guess can be far off).
        5. Accept only if converged, inlier_ratio >= min_inliers and rmse <= max_rmse.
           (Stricter than `match`: a wrong loop closure pulls the WHOLE graph.)
        6. If accepted: add the edge (k -> new, z, LOOP_OMEGA), log it, return True.
           Otherwise return False.
        """

        if new - skip_recent <= 0:
            return False

        old = np.array(self.graph.poses[: new - skip_recent])[:, :2]
        dists = np.linalg.norm(old - self.graph.poses[new][:2], axis=1)
        best_k = int(np.argmin(dists))
        if dists[best_k] > radius:
            return False

        guess = v2t(relative_pose(self.graph.poses[best_k], self.graph.poses[new]))

        R0 = guess[:2, :2]    # first 2 rows, first 2 columns → the 2×2 rotation
        t0 = guess[:2, 2]     # first 2 rows, column 2        → [x, y], shape (2,)

        source = self.kf_points[new]
        target = self.kf_points[best_k]

        R, t, converged, inlier_ratio, rmse = icp(source, target, R0, t0, max_dist=1.0)
        Z = np.eye(3)

        Z[:2, :2] = R
        Z[:2, 2] = t 

        ok = converged and inlier_ratio >= min_inliers and rmse <= max_rmse
        if not ok:
            return False
        self.graph.add_edge(best_k, new, t2v(Z), self.LOOP_OMEGA)
        self.get_logger().info(f"loop closure: kf {best_k} -> kf {new} "
                               f"(inliers {inlier_ratio:.0%}, rmse {rmse * 100:.1f} cm)")
        return True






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
