"""ROS node: our SLAM, live. Stage 2 version: LiDAR odometry (no loop closure yet).

Inputs:
- `/scan` (best effort, like the simulator publishes it);
- TF `odom → base_footprint` (wheel odometry) and the static `base_footprint → laser`.

Per scan: look up the odometry pose at the scan's timestamp, run
`LidarOdometry.update()` (predict with odometry, correct with ICP against recent keyframes),
and when a new keyframe is taken, draw that scan into the occupancy grid.

Outputs:
- `/map` (nav_msgs/OccupancyGrid, reliable + transient local, every `map_period_s`): built
  from keyframe scans only. -1 = unknown, 0–100 = occupancy probability in %.
- TF `map → odom`: the correction that, applied on top of odometry, gives our estimate:
  map→odom = estimate ⊕ inverse(odometry). Odometry keeps publishing the smooth
  `odom → base_footprint`; we only publish the slowly changing correction above it (as AMCL
  and slam_toolbox do). Published once per scan, stamped with that scan's own time, so TF
  gives exactly the pose in /slam/pose. (An earlier version also re-published it from a timer,
  stamped 0.1 s in the future; mixing the two stamps made TF blend old and new corrections and
  show spikes of up to 0.36 m after large corrections.) Consumers that ask TF for "now" need a
  small tolerance, up to one scan period (Nav2: `transform_tolerance`).
- `/slam/pose` (geometry_msgs/PoseStamped): the estimate after each scan.

The map frame is defined by the robot's first pose: (0, 0, 0) is where it started.
"""
import collections
import math

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

from mecanum_slam.grid import OccupancyGrid as Grid
from mecanum_slam.lidar_odometry import Config, LidarOdometry, scan_points
from mecanum_slam.se2 import compose, inverse


def _yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _set_yaw(q, yaw):
    q.x, q.y, q.z, q.w = 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class SlamNode(Node):
    def __init__(self):
        super().__init__("mecanum_slam")
        p = lambda name, default: self.declare_parameter(name, default).value  # noqa: E731
        self.map_frame = p("map_frame", "map")
        self.odom_frame = p("odom_frame", "odom")
        self.base_frame = p("base_frame", "base_footprint")
        scan_topic = p("scan_topic", "/scan")
        config = Config(
            keyframe_distance=p("keyframe_distance", 0.25),
            keyframe_angle=p("keyframe_angle", 0.30),
            submap_keyframes=p("submap_keyframes", 10),
            min_inlier_ratio=p("min_inlier_ratio", 0.5),
            max_rmse=p("max_rmse", 0.05),
            max_correction_distance=p("max_correction_distance", 0.3),
            max_correction_angle=p("max_correction_angle", 0.3),
        )
        self.lo = LidarOdometry(config)
        self.grid = Grid(resolution=p("resolution", 0.05))
        self.mount = None                  # LiDAR pose on the robot, from TF
        self.map_to_odom = (0.0, 0.0, 0.0)
        self.pending = collections.deque(maxlen=50)   # scans waiting for their odometry
        self.scans = 0
        self.fallbacks = 0
        self.dropped = 0

        self.tf_buffer = Buffer()
        # Own thread, so transforms keep arriving even while a scan is being processed.
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=True)
        self.tf_broadcaster = TransformBroadcaster(self)
        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub = self.create_publisher(OccupancyGrid, "/map", map_qos)
        self.pose_pub = self.create_publisher(PoseStamped, "/slam/pose", 10)
        self.create_subscription(LaserScan, scan_topic, self.on_scan, qos_profile_sensor_data)
        self.create_timer(p("map_period_s", 1.0), self.publish_map)
        self.create_timer(0.05, self.process_pending)
        self.get_logger().info(f"Our SLAM (scan matching) on {scan_topic}: publishing /map, "
                               f"{self.map_frame} -> {self.odom_frame}, /slam/pose")

    def _lookup(self, parent, child, stamp):
        """(x, y, yaw) of `child` in `parent` at `stamp`, without waiting."""
        tf = self.tf_buffer.lookup_transform(parent, child, stamp)
        t = tf.transform.translation
        return (t.x, t.y, _yaw(tf.transform.rotation)), Time.from_msg(tf.header.stamp)

    def on_scan(self, msg):
        """Queue the scan; process every queued scan whose odometry is already in TF.

        The scan usually arrives a few ms before odometry for the same instant. Waiting for
        it inside this callback blocks the node (and every other scan), so instead scans
        wait in a short queue and `process_pending` also runs from a timer.
        """
        self.pending.append(msg)
        self.process_pending()

    def process_pending(self):
        while self.pending:
            msg = self.pending[0]
            stamp = Time.from_msg(msg.header.stamp)
            try:
                if self.mount is None:
                    self.mount, _ = self._lookup(self.base_frame, msg.header.frame_id, Time())
                odom, _ = self._lookup(self.odom_frame, self.base_frame, stamp)
            except TransformException as error:
                try:
                    _, latest = self._lookup(self.odom_frame, self.base_frame, Time())
                except TransformException:
                    return                 # no odometry at all yet: keep waiting
                if stamp > latest:
                    return                 # odometry for this instant not here yet: wait
                self.pending.popleft()     # older than the odometry history: can't use it
                self.dropped += 1
                self.get_logger().warning(f"dropping scan ({self.dropped} so far): {error}",
                                          throttle_duration_sec=5.0)
                continue
            self.pending.popleft()
            self.process_scan(msg, odom)

    def process_scan(self, msg, odom):
        angles = msg.angle_min + msg.angle_increment * np.arange(len(msg.ranges))
        ranges = np.asarray(msg.ranges, dtype=float)
        points = scan_points(ranges, angles, msg.range_min, msg.range_max, self.mount)
        step = self.lo.update(points, odom)
        self.scans += 1
        if step.reason and step.reason != "first scan":
            self.fallbacks += 1
            self.get_logger().info(f"scan {self.scans}: kept odometry ({step.reason}); "
                                   f"{self.fallbacks} fallbacks so far",
                                   throttle_duration_sec=2.0)
        if step.new_keyframe:
            self.grid.integrate(compose(step.pose, self.mount), ranges, angles,
                                msg.range_min, msg.range_max)
        self.map_to_odom = compose(step.pose, inverse(odom))
        self.publish_tf(msg.header.stamp)
        pose = PoseStamped()
        pose.header.stamp = msg.header.stamp
        pose.header.frame_id = self.map_frame
        pose.pose.position.x, pose.pose.position.y = step.pose[0], step.pose[1]
        _set_yaw(pose.pose.orientation, step.pose[2])
        self.pose_pub.publish(pose)

    def publish_tf(self, scan_stamp):
        """Send map→odom stamped with the scan it was computed from."""
        tf = TransformStamped()
        tf.header.stamp = scan_stamp
        tf.header.frame_id = self.map_frame
        tf.child_frame_id = self.odom_frame
        tf.transform.translation.x, tf.transform.translation.y = self.map_to_odom[:2]
        _set_yaw(tf.transform.rotation, self.map_to_odom[2])
        self.tf_broadcaster.sendTransform(tf)

    def publish_map(self):
        if self.grid.origin is None:
            return
        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_frame
        h, w = self.grid.shape
        msg.info.resolution = self.grid.res
        msg.info.width, msg.info.height = w, h
        msg.info.origin.position.x, msg.info.origin.position.y = self.grid.origin
        msg.info.origin.orientation.w = 1.0
        data = np.rint(self.grid.probability() * 100).astype(np.int8)
        data[~self.grid.observed()] = -1
        msg.data = data.reshape(-1).tolist()
        self.map_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SlamNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
