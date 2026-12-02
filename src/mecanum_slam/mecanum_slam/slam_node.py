"""ROS node: our SLAM, live. Stage 3: LiDAR odometry + pose graph + loop closure (slam.py).

Inputs:
- `/scan` (best effort, like the simulator publishes it);
- TF `odom → base_footprint` (wheel odometry) and the static `base_footprint → laser`.

Per scan: look up the odometry pose at the scan's timestamp and run `Slam.update()`
(predict with odometry, correct with ICP against recent keyframes; on a new keyframe, look
for a loop closure and, if one is accepted, optimise the pose graph). A new keyframe's scan
is drawn into the occupancy grid; after an optimisation every keyframe has moved, so the
grid is rebuilt from all keyframe scans at their corrected poses, at most every
`map_rebuild_period_s` (a rebuild takes ~6 ms per keyframe: ~1.5 s for 250).

Outputs:
- `/map` (nav_msgs/OccupancyGrid, reliable + transient local, every `map_period_s`): built
  from keyframe scans only. -1 = unknown, 0–100 = occupancy probability in %.
- `/slam/graph` (visualization_msgs/MarkerArray): keyframes (dots), sequential edges (blue
  lines) and loop-closure edges (magenta lines), republished on every new keyframe.
- TF `map → odom`: the correction that, applied on top of odometry, gives our estimate:
  map→odom = estimate ⊕ inverse(odometry). Odometry keeps publishing the smooth
  `odom → base_footprint`; we only publish the slowly changing correction above it (as AMCL
  and slam_toolbox do). Published once per scan, stamped with that scan's time plus
  `tf_future_s` (0.1 s, like AMCL's `transform_tolerance` and slam_toolbox's
  `transform_timeout`). Without it, Nav2's controller asks TF for map→odom at the latest
  odometry time, which is newer than the last scan, and TF refuses to extrapolate into the
  future ("Controller patience exceeded"). The correction changes slowly, so using it 0.1 s
  early costs nothing; TF then gives the /slam/pose estimate 0.1 s later than its stamp.
  (An earlier version published both scan-stamped and timer-stamped future transforms; mixing
  the two stamps made TF blend old and new corrections and show spikes of up to 0.36 m after
  large corrections. Only one kind of stamp is used now.)
- `/slam/pose` (geometry_msgs/PoseStamped): the estimate after each scan.
- `/slam/keyframes` (geometry_msgs/PoseArray, reliable + transient local): every keyframe's
  current pose, index = keyframe number, republished with /slam/graph (on every new keyframe,
  so also right after an optimisation). Perception (Stage 7c) ties victims to keyframes with
  it, so a loop closure moves them with the map.

The map frame is defined by the robot's first pose: (0, 0, 0) is where it started.
"""
import collections
import math

import numpy as np
import rclpy
from geometry_msgs.msg import Point, Pose, PoseArray, PoseStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.duration import Duration
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from mecanum_slam.grid import OccupancyGrid as Grid
from mecanum_slam.lidar_odometry import Config, scan_points
from mecanum_slam.se2 import compose, inverse
from mecanum_slam.slam import Slam, SlamConfig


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
        self.slam = Slam(SlamConfig(front_end=config, loop_closure=p("loop_closure", True)))
        self.resolution = p("resolution", 0.05)
        self.rebuild_period = p("map_rebuild_period_s", 5.0)
        self.tf_future = Duration(seconds=p("tf_future_s", 0.1))
        self.grid = Grid(resolution=self.resolution)
        self.keyframe_ranges = []          # per keyframe: (ranges, angles, range_min, range_max)
        self.map_dirty = False             # keyframes moved since the grid was built
        self.last_rebuild = None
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
        self.graph_pub = self.create_publisher(MarkerArray, "/slam/graph", map_qos)
        self.keyframes_pub = self.create_publisher(PoseArray, "/slam/keyframes", map_qos)
        self.create_subscription(LaserScan, scan_topic, self.on_scan, qos_profile_sensor_data)
        self.create_timer(p("map_period_s", 1.0), self.publish_map)
        self.create_timer(0.05, self.process_pending)
        self.get_logger().info(f"Our SLAM (scan matching + loop closure) on {scan_topic}: "
                               f"publishing /map, {self.map_frame} -> {self.odom_frame}, "
                               "/slam/pose, /slam/graph, /slam/keyframes")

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
        step = self.slam.update(points, odom)
        self.scans += 1
        if not step.matched and self.scans > 1:
            self.fallbacks += 1
            self.get_logger().info(f"scan {self.scans}: kept odometry; "
                                   f"{self.fallbacks} fallbacks so far",
                                   throttle_duration_sec=2.0)
        if step.new_keyframe:
            self.keyframe_ranges.append((ranges, angles, msg.range_min, msg.range_max))
            if step.optimised:
                c = step.closure
                self.map_dirty = True
                self.get_logger().info(
                    f"loop closure {len(self.slam.closures)}: keyframe {c.k} -> {c.j} "
                    f"(score {c.score:.2f}, inliers {c.inlier_ratio:.2f}); graph optimised")
            if not self.map_dirty:
                self.grid.integrate(compose(self.slam.graph.poses[-1], self.mount), ranges,
                                    angles, msg.range_min, msg.range_max)
            self.publish_graph(msg.header.stamp)
        self.map_to_odom = compose(step.pose, inverse(odom))
        self.publish_tf(msg.header.stamp)
        pose = PoseStamped()
        pose.header.stamp = msg.header.stamp
        pose.header.frame_id = self.map_frame
        pose.pose.position.x, pose.pose.position.y = step.pose[0], step.pose[1]
        _set_yaw(pose.pose.orientation, step.pose[2])
        self.pose_pub.publish(pose)

    def publish_tf(self, scan_stamp):
        """Send map→odom stamped with the scan it was computed from, plus `tf_future_s`."""
        tf = TransformStamped()
        tf.header.stamp = (Time.from_msg(scan_stamp) + self.tf_future).to_msg()
        tf.header.frame_id = self.map_frame
        tf.child_frame_id = self.odom_frame
        tf.transform.translation.x, tf.transform.translation.y = self.map_to_odom[:2]
        _set_yaw(tf.transform.rotation, self.map_to_odom[2])
        self.tf_broadcaster.sendTransform(tf)

    def rebuild_map(self):
        """Redraw every keyframe scan at its current (optimised) pose."""
        grid = Grid(resolution=self.resolution)
        for pose, (ranges, angles, rmin, rmax) in zip(self.slam.graph.poses,
                                                       self.keyframe_ranges):
            grid.integrate(compose(pose, self.mount), ranges, angles, rmin, rmax)
        self.grid = grid
        self.map_dirty = False
        self.last_rebuild = self.get_clock().now()

    def publish_graph(self, stamp):
        poses = self.slam.graph.poses
        markers = MarkerArray()
        for mid, (ns, kind, color, width) in enumerate((
                ("keyframes", Marker.SPHERE_LIST, (0.1, 0.4, 0.9), 0.06),
                ("sequential", Marker.LINE_LIST, (0.1, 0.4, 0.9), 0.015),
                ("loop", Marker.LINE_LIST, (0.9, 0.1, 0.8), 0.02))):
            m = Marker()
            m.header.stamp = stamp
            m.header.frame_id = self.map_frame
            m.ns, m.id, m.type, m.action = ns, mid, kind, Marker.ADD
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = width
            m.color.r, m.color.g, m.color.b = color
            m.color.a = 1.0
            if ns == "keyframes":
                pairs = [(q,) for q in range(len(poses))]
            else:
                pairs = [(e.i, e.j) for e in self.slam.graph.edges
                         if (e.kind == "loop") == (ns == "loop")]
            m.points = [Point(x=poses[q][0], y=poses[q][1], z=0.05) for pair in pairs
                        for q in pair]
            markers.markers.append(m)
        self.graph_pub.publish(markers)
        keyframes = PoseArray()
        keyframes.header.stamp = stamp
        keyframes.header.frame_id = self.map_frame
        for x, y, yaw in poses:
            q = Pose()
            q.position.x, q.position.y = x, y
            _set_yaw(q.orientation, yaw)
            keyframes.poses.append(q)
        self.keyframes_pub.publish(keyframes)

    def publish_map(self):
        if self.map_dirty and (self.last_rebuild is None or (
                self.get_clock().now() - self.last_rebuild).nanoseconds
                >= self.rebuild_period * 1e9):
            self.rebuild_map()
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
