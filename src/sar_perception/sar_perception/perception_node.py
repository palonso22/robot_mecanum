"""ROS node: live victim detection (Stage 6c). detector.py + tracker.py on the camera.

Inputs:
- `/cam_1/color/image_raw`, `/cam_1/depth/image_raw` (depth registered to colour; paired by
  timestamp), `/cam_1/color/camera_info` (intrinsics, once);
- TF `map -> <optical frame>` **at each image's timestamp**: a frame taken while turning is
  placed where the camera was, not where it is now. SLAM publishes map -> odom once per scan,
  so the pose for a new image is often not there yet: frames wait in a short queue
  (`pending_max`) and are processed as soon as their pose is, dropped after `pending_max_age_s`
  of sim time;
- `/map` (latest) for the tracker's map check (gate 5).

Per frame: `detector.detect()` (gates 1-4); every accepted detection, placed in `map`, goes
to `tracker.Tracker.add()` (gates 5-6).

Outputs:
- `/sar/candidates`, `/sar/victims` (geometry_msgs/PoseArray, map frame; victims latched,
  i.e. transient local, so a late subscriber still gets them);
- `/sar/markers` (visualization_msgs/MarkerArray), to see what the method is doing:
  confirmed victims (red cylinders), confirmed **non-victims** (blue cubes: boxes of the
  right size that aren't red, found with the same geometry gates and tracked the same way,
  for display only), unconfirmed candidates of either (small spheres, orange / light blue;
  grey while the map has nothing solid there yet), and every single detection where it was
  placed (dots: orange red, light blue other colour), each labelled with detections and
  viewpoints;
- `/sar/debug_image` (sensor_msgs/Image): the colour image with every red blob boxed, green =
  accepted (with its distance), yellow = rejected (with the gate), and grey "not red" boxes
  round other strongly coloured blobs, such as the blue false victims (display only: the
  detector ignores them at its colour gate);
- the log: every new victim, and a summary every `summary_period_s`.
"""
import collections

import cv2
import message_filters
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Point, Pose, PoseArray
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import ColorRGBA
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from sar_perception.detector import (DetectorConfig, Intrinsics, colour_name, detect,
                                     other_colour_blobs, other_mask)
from sar_perception.tracker import Tracker, TrackerConfig


def _matrix(tf):
    """4x4 from a geometry_msgs/Transform."""
    q, t = tf.rotation, tf.translation
    x, y, z, w = q.x, q.y, q.z, q.w
    m = np.eye(4)
    m[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    m[:3, 3] = (t.x, t.y, t.z)
    return m


class PerceptionNode(Node):
    def __init__(self):
        super().__init__("perception")
        p = lambda name, default: self.declare_parameter(name, default).value  # noqa: E731
        self.map_frame = p("map_frame", "map")
        self.base_frame = p("base_frame", "base_footprint")
        self.pending = collections.deque(maxlen=p("pending_max", 20))
        self.pending_max_age = p("pending_max_age_s", 1.0)
        self.max_dots = p("max_detection_markers", 400)
        self.dots = collections.deque(maxlen=self.max_dots)   # (x, y, kind)
        self.summary_period = p("summary_period_s", 30.0)
        self.det_cfg = DetectorConfig(**{
            n: p(f"detector.{n}", getattr(DetectorConfig, n))
            for n in DetectorConfig.__dataclass_fields__})
        self.trk_cfg = TrackerConfig(**{
            n: p(f"tracker.{n}", getattr(TrackerConfig, n))
            for n in TrackerConfig.__dataclass_fields__})
        self.tracker = Tracker(self.trk_cfg)
        # Non-victims: boxes of the right size and shape that aren't red (the blue false
        # victims), found with the same geometry gates and tracked the same way, so RViz can
        # show what the robot saw and ignored. Not used for any decision.
        self.others = Tracker(self.trk_cfg)
        self.other_colour = {}                              # candidate id -> colour name
        self.bridge = CvBridge()
        self.intrinsics = None
        self.grid = None
        self.frames = self.accepted = self.no_tf = 0

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=True)
        self.create_subscription(CameraInfo, p("info_topic", "/cam_1/color/camera_info"),
                                 self.on_info, qos_profile_sensor_data)
        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, map_qos)
        color = message_filters.Subscriber(self, Image, p("color_topic", "/cam_1/color/image_raw"),
                                           qos_profile=qos_profile_sensor_data)
        depth = message_filters.Subscriber(self, Image, p("depth_topic", "/cam_1/depth/image_raw"),
                                           qos_profile=qos_profile_sensor_data)
        self.sync = message_filters.ApproximateTimeSynchronizer([color, depth], 5, 0.02)
        self.sync.registerCallback(self.on_frame)

        self.cand_pub = self.create_publisher(PoseArray, "/sar/candidates", 10)
        self.victim_pub = self.create_publisher(PoseArray, "/sar/victims", map_qos)
        self.marker_pub = self.create_publisher(MarkerArray, "/sar/markers", 10)
        self.debug_pub = self.create_publisher(Image, "/sar/debug_image", 10)
        self.create_timer(0.05, self.process_pending)
        self.create_timer(self.summary_period, self.log_summary)
        self.get_logger().info("Perception: detector + tracker on /cam_1, publishing "
                               "/sar/candidates, /sar/victims, /sar/markers")

    # --- inputs ---------------------------------------------------------------------------

    def on_info(self, msg):
        if self.intrinsics is None:
            self.intrinsics = Intrinsics.from_k(msg.k)

    def on_map(self, msg):
        info = msg.info
        data = np.asarray(msg.data, dtype=np.int16).reshape(info.height, info.width)
        self.grid = (data, info.resolution, (info.origin.position.x, info.origin.position.y))
        # Gate 5 again on the new map: a box drawn into it now confirms its candidate.
        for c in self.tracker.update_map(self.grid):
            x, y = c.position
            self.get_logger().info(f"VICTIM #{c.id} confirmed at ({x:.2f}, {y:.2f}) once the "
                                   f"map showed the box: {len(c.points)} detections, "
                                   f"{len(c.viewpoints)} viewpoints")
        self.others.update_map(self.grid)
        if self.tracker.candidates or self.others.candidates:
            self.publish(msg.header.stamp)

    def on_frame(self, color_msg, depth_msg):
        if self.intrinsics is None:
            return
        self.frames += 1
        self.pending.append((color_msg, depth_msg))
        self.process_pending()

    def process_pending(self):
        """Process queued frames, oldest first, as soon as TF has their camera pose."""
        now = self.get_clock().now()
        while self.pending:
            color_msg, depth_msg = self.pending[0]
            stamp = Time.from_msg(color_msg.header.stamp)
            optical = color_msg.header.frame_id
            try:
                map_from_optical = _matrix(self.tf_buffer.lookup_transform(
                    self.map_frame, optical, stamp).transform)
                base_from_optical = _matrix(self.tf_buffer.lookup_transform(
                    self.base_frame, optical, stamp).transform)
            except TransformException:
                if (now - stamp).nanoseconds * 1e-9 > self.pending_max_age:
                    self.pending.popleft()                    # too old: give up on it
                    self.no_tf += 1
                    continue
                return                                        # not yet: try again later
            self.pending.popleft()
            self.process(color_msg, depth_msg, stamp, map_from_optical, base_from_optical)

    def process(self, color_msg, depth_msg, stamp, map_from_optical, base_from_optical):
        bgr = self.bridge.imgmsg_to_cv2(color_msg, "bgr8")
        depth = self.bridge.imgmsg_to_cv2(depth_msg, "passthrough").astype(np.float32)
        if depth_msg.encoding == "16UC1":
            depth /= 1000.0
        blobs = detect(bgr, depth, self.intrinsics, self.det_cfg, base_from_optical)
        camera = map_from_optical[:2, 3]
        t = stamp.nanoseconds * 1e-9
        changed = False
        for b in blobs:
            if not b.accepted:
                continue
            self.accepted += 1
            xy = (map_from_optical @ np.append(b.point, 1.0))[:2]
            c, what = self.tracker.add(t, xy, camera, self.grid)
            self.dots.append((float(xy[0]), float(xy[1]), "red"))
            changed = True
            if what == "confirmed":
                x, y = c.position
                self.get_logger().info(
                    f"VICTIM #{c.id} confirmed at ({x:.2f}, {y:.2f}): {len(c.points)} "
                    f"detections from {len(c.viewpoints)} viewpoints")
        others = detect(bgr, depth, self.intrinsics, self.det_cfg, base_from_optical,
                        mask=other_mask(bgr, self.det_cfg))
        for b in others:
            if not b.accepted:
                continue
            xy = (map_from_optical @ np.append(b.point, 1.0))[:2]
            c, what = self.others.add(t, xy, camera, self.grid)
            self.dots.append((float(xy[0]), float(xy[1]), "other"))
            changed = True
            self.other_colour[c.id] = colour_name(bgr, b.bbox)
            if what == "confirmed":
                x, y = c.position
                self.get_logger().info(
                    f"not a victim: {self.other_colour[c.id]} box #{c.id} at ({x:.2f}, {y:.2f})")
        if changed:
            self.publish(color_msg.header.stamp)
        if self.debug_pub.get_subscription_count():
            self.publish_debug(bgr, blobs, color_msg.header)

    # --- outputs --------------------------------------------------------------------------

    def publish(self, stamp):
        def poses(cands):
            msg = PoseArray()
            msg.header.frame_id, msg.header.stamp = self.map_frame, stamp
            for c in cands:
                q = Pose()
                q.position.x, q.position.y = c.position
                q.position.z = 0.15
                q.orientation.w = 1.0
                msg.poses.append(q)
            return msg
        self.cand_pub.publish(poses([c for c in self.tracker.candidates if not c.confirmed]))
        self.victim_pub.publish(poses(self.tracker.victims))
        out = MarkerArray()
        out.markers.append(Marker(action=Marker.DELETEALL))
        # Every single detection where it was placed: orange = red box, light blue = a box of
        # another colour.
        dot_colours = {"red": ColorRGBA(r=1.0, g=0.5, b=0.0, a=0.9),
                       "other": ColorRGBA(r=0.3, g=0.7, b=1.0, a=0.9)}
        for k, (kind, color) in enumerate(dot_colours.items()):
            dots = Marker(ns=f"detections: {kind}", id=k, type=Marker.POINTS, action=Marker.ADD)
            dots.header.frame_id, dots.header.stamp = self.map_frame, stamp
            dots.pose.orientation.w = 1.0
            dots.scale.x = dots.scale.y = 0.03
            dots.color = color
            dots.points = [Point(x=x, y=y, z=0.05) for x, y, kd in self.dots if kd == kind]
            if dots.points:
                out.markers.append(dots)
        for victim, tracker in ((True, self.tracker), (False, self.others)):
            for c in tracker.candidates:
                out.markers += self.candidate_markers(c, victim, stamp)
        self.marker_pub.publish(out)

    def candidate_markers(self, c, victim, stamp):
        """Victims: red cylinder. Non-victims: blue cube. Unconfirmed: a smaller sphere."""
        x, y = c.position
        ns = ("victim" if victim else "not a victim") + ("" if c.confirmed else " candidate")
        uid = c.id if victim else 10000 + c.id
        m = Marker(ns=ns, id=uid, action=Marker.ADD)
        m.header.frame_id, m.header.stamp = self.map_frame, stamp
        m.pose.position.x, m.pose.position.y = x, y
        m.pose.orientation.w = 1.0
        if c.confirmed:
            m.type = Marker.CYLINDER if victim else Marker.CUBE
            m.scale.x = m.scale.y = 0.3
            m.scale.z = 0.4
            m.pose.position.z = 0.2
            m.color = (ColorRGBA(r=0.9, g=0.0, b=0.0, a=0.85) if victim
                       else ColorRGBA(r=0.1, g=0.3, b=1.0, a=0.85))
        else:
            m.type = Marker.SPHERE
            m.scale.x = m.scale.y = m.scale.z = 0.15
            m.pose.position.z = 0.15
            m.color = (ColorRGBA(r=0.5, g=0.5, b=0.5, a=0.8) if c.in_map is False
                       else ColorRGBA(r=1.0, g=0.6, b=0.0, a=0.8) if victim
                       else ColorRGBA(r=0.4, g=0.75, b=1.0, a=0.8))
        label = Marker(ns=ns + " label", id=uid, type=Marker.TEXT_VIEW_FACING,
                       action=Marker.ADD)
        label.header = m.header
        label.pose.position.x, label.pose.position.y, label.pose.position.z = x, y, 0.55
        label.pose.orientation.w = 1.0
        label.scale.z = 0.12
        label.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
        if victim:
            name = (f"VICTIM #{c.id}" if c.confirmed
                    else f"candidate #{c.id}" + (" (no object in map yet)"
                                                 if c.in_map is False else ""))
        else:
            colour = self.other_colour.get(c.id, "?")
            name = (f"NOT A VICTIM ({colour})" if c.confirmed
                    else f"{colour} box? #{c.id}")
        label.text = f"{name}  {len(c.points)} det, {len(c.viewpoints)} views"
        return [m, label]

    def publish_debug(self, bgr, blobs, header):
        img = bgr.copy()
        for u0, v0, w, h in other_colour_blobs(bgr, self.det_cfg):
            cv2.rectangle(img, (u0, v0), (u0 + w, v0 + h), (160, 160, 160), 1)
            cv2.putText(img, "not red", (u0, max(v0 - 3, 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.35,
                        (200, 200, 200), 1)
        for b in blobs:
            u0, v0, w, h = b.bbox
            color = (0, 220, 0) if b.accepted else (0, 220, 255)
            label = (f"{b.depth:.2f} m" + (f" hidden {b.hidden}" if b.hidden else "")
                     if b.accepted else b.rejected_by)
            cv2.rectangle(img, (u0, v0), (u0 + w, v0 + h), color, 2)
            cv2.putText(img, label, (u0, max(v0 - 3, 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.4,
                        color, 1)
        msg = self.bridge.cv2_to_imgmsg(img, "bgr8")
        msg.header = header
        self.debug_pub.publish(msg)

    def log_summary(self):
        self.get_logger().info(
            f"{self.frames} frames, {self.accepted} detections, "
            f"{len(self.tracker.floating)} floating candidates, "
            f"{len(self.tracker.candidates)} candidates, {len(self.tracker.victims)} victims, "
            f"{len(self.others.victims)} non-victim boxes"
            + (f", {self.no_tf} frames without TF" if self.no_tf else ""))


def main(args=None):
    rclpy.init(args=args)
    node = PerceptionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.log_summary()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
