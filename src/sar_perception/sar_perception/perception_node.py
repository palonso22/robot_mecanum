"""ROS node: live victim detection (Stage 6c). detector.py + LiDAR fusion + tracker.py.

Inputs:
- `/cam_1/color/image_raw`, `/cam_1/depth/image_raw` (depth registered to colour; paired by
  timestamp), `/cam_1/color/camera_info` (intrinsics, once);
- TF `map -> <optical frame>` **at each image's timestamp**: a frame taken while turning is
  placed where the camera was, not where it is now. SLAM publishes map -> odom once per scan,
  so the pose for a new image is often not there yet: frames wait in a short queue
  (`pending_max`) and are processed as soon as their pose is, dropped after `pending_max_age_s`
  of sim time;
- `/scan`: box-shaped clusters (lidar_boxes.find_boxes), placed in `map` with TF at the
  scan's timestamp (queued like the frames);
- `/slam/keyframes` (SLAM keyframe poses): every detection and viewpoint is also stored
  relative to the newest keyframe (tracker.py); when a loop closure moves the keyframes,
  candidates, victims and proposals move with them (Stage 7c);
- `/map` (latest): with fusion, to tell free-standing boxes from wall ends among the
  proposals; with `fusion:=false`, for the tracker's map check (gate 5).

Per frame: `detector.detect()` (gates 1-4); with `fusion` (default), each accepted blob is
paired with a LiDAR box of the scan nearest in time (fusion.pair) and placed at the box's
centre, or rejected if there is none; frames wait for that scan. Without, it is placed from
the depth image and the map check applies. Then `tracker.Tracker.add()` (gate 6). Fully
visible LiDAR boxes also go to a third tracker, **proposals**: boxes of unknown colour.

Outputs:
- `/sar/candidates`, `/sar/victims` (geometry_msgs/PoseArray, map frame; victims latched,
  i.e. transient local, so a late subscriber still gets them);
- `/sar/to_inspect` (std_msgs/String, JSON, latched): what the mission (Stage 7) should go
  and look at, as a list of {kind, id, xy, viewpoints (camera positions it was seen from),
  detections}: every unconfirmed red candidate (kind "red") and every undecided proposal
  (kind "box");
- `/sar/markers` (visualization_msgs/MarkerArray), to see what the method is doing:
  confirmed victims (red cylinders), confirmed **non-victims** (blue cubes: boxes of the
  right size that aren't red, found with the same geometry gates and tracked the same way,
  for display only), LiDAR **proposals** (boxes of any colour; fusion.look_at votes on
  them: enough clear views with no red make one a non-victim (blue cube "NOT A VICTIM"),
  whatever its colour, as in the jar_challenge; views of something taller than a box mark a
  wall end, not shown, and so does the map (fusion.free_standing: a box is a small blob of
  occupied cells, a wall end the tip of a long one); still undecided: grey cubes "box?"), unconfirmed candidates of either (small spheres, orange / light blue;
  grey while the map has nothing solid there yet), and every single detection where it was
  placed (dots: orange red, light blue other colour), each labelled with detections and
  viewpoints;
- `/sar/debug_image` (sensor_msgs/Image): the colour image with every red blob boxed, green =
  accepted (with its distance), yellow = rejected (with the gate), and grey "not red" boxes
  round other strongly coloured blobs, such as the blue false victims (display only: the
  detector ignores them at its colour gate);
- `/sar/seen` (nav_msgs/OccupancyGrid, latched, every `seen_period_s`): the floor the camera
  has seen (100) or not (0), from the depth image of every `seen_every`-th frame
  (coverage.py), on a fixed 20 x 20 m grid; the mission's search (Stage 7b) reads it;
- the log: every new victim, and a summary every `summary_period_s`.
"""
import collections
import dataclasses
import json
import math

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
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from std_msgs.msg import ColorRGBA, String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from sar_perception.detector import (DetectorConfig, Intrinsics, colour_name, detect,
                                     other_colour_blobs, other_mask, red_mask)
from sar_perception.fusion import (FusionConfig, StandConfig, free_standing, look_at,
                                   nearest_scan, pair)
from sar_perception.coverage import CoverageConfig, SeenGrid, view_rays
from sar_perception.fusion import to_map as boxes_to_map
from sar_perception.lidar_boxes import BoxConfig, find_boxes
from sar_perception.tracker import Tracker, TrackerConfig


def _yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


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
        self.fusion = p("fusion", True)
        self.fus_cfg = FusionConfig(**{
            n: p(f"fusion_cfg.{n}", getattr(FusionConfig, n))
            for n in FusionConfig.__dataclass_fields__})
        self.box_cfg = BoxConfig(**{
            n: p(f"lidar_boxes.{n}", getattr(BoxConfig, n))
            for n in BoxConfig.__dataclass_fields__})
        self.tracker = Tracker(self.trk_cfg)
        # Proposals: whole LiDAR boxes, whatever their colour (fusion only).
        self.proposals = Tracker(dataclasses.replace(self.trk_cfg, max_points=p(
            "proposal_max_points", 100)))
        self.scans = collections.deque(maxlen=30)          # (stamp, [MapBox]) in map
        self.pending_scans = collections.deque(maxlen=20)
        self.no_lidar = 0
        # Camera votes on proposals: id -> {"red", "not red", "wall"} counts; a verdict once
        # `votes_not_red` "not red" (non-victim) or `votes_wall` "wall" votes (wall end).
        self.votes = {}
        self.votes_not_red = p("votes_not_red", 4)
        self.votes_wall = p("votes_wall", 3)
        self.verdicts = {}                                  # proposal id -> verdict logged
        # Proposal id -> fusion.free_standing on the latest map: True (a box), False (the
        # tip of a wall: not a proposal), None (not in the map yet: not inspected yet).
        self.standing = {}
        self.stand_cfg = StandConfig(**{
            n: p(f"stand.{n}", getattr(StandConfig, n))
            for n in StandConfig.__dataclass_fields__})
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
        self.create_subscription(PoseArray, "/slam/keyframes", self.on_keyframes, map_qos)
        self.keyframes = []
        self.reanchored, self.max_move = 0, 0.0             # loop closures that moved things
        if self.fusion:
            self.create_subscription(LaserScan, p("scan_topic", "/scan"), self.on_scan,
                                     qos_profile_sensor_data)
        color = message_filters.Subscriber(self, Image, p("color_topic", "/cam_1/color/image_raw"),
                                           qos_profile=qos_profile_sensor_data)
        depth = message_filters.Subscriber(self, Image, p("depth_topic", "/cam_1/depth/image_raw"),
                                           qos_profile=qos_profile_sensor_data)
        self.sync = message_filters.ApproximateTimeSynchronizer([color, depth], 5, 0.02)
        self.sync.registerCallback(self.on_frame)

        self.cand_pub = self.create_publisher(PoseArray, "/sar/candidates", 10)
        self.victim_pub = self.create_publisher(PoseArray, "/sar/victims", map_qos)
        self.inspect_pub = self.create_publisher(String, "/sar/to_inspect", map_qos)
        self.cov_cfg = CoverageConfig()
        self.seen = SeenGrid(self.cov_cfg)
        self.seen_every = p("seen_every", 2)
        self.seen_pub = self.create_publisher(OccupancyGrid, "/sar/seen", map_qos)
        self.create_timer(p("seen_period_s", 1.0), self.publish_seen)
        self.marker_pub = self.create_publisher(MarkerArray, "/sar/markers", 10)
        self.debug_pub = self.create_publisher(Image, "/sar/debug_image", 10)
        self.create_timer(0.05, self.process_pending)
        self.create_timer(self.summary_period, self.log_summary)
        self.get_logger().info(
            "Perception: detector " + ("+ LiDAR fusion " if self.fusion else "(camera only) ")
            + "+ tracker on /cam_1, publishing /sar/candidates, /sar/victims, /sar/markers")

    # --- inputs ---------------------------------------------------------------------------

    def on_info(self, msg):
        if self.intrinsics is None:
            self.intrinsics = Intrinsics.from_k(msg.k)

    def on_map(self, msg):
        info = msg.info
        data = np.asarray(msg.data, dtype=np.int16).reshape(info.height, info.width)
        self.grid = (data, info.resolution, (info.origin.position.x, info.origin.position.y))
        if self.fusion:
            # The LiDAR pairing replaces the tracker's map check; the map tells proposals
            # (box-shaped LiDAR clusters) that stand free from the tips of walls.
            for c in self.proposals.candidates:
                self.standing[c.id] = free_standing(self.grid, c.position, self.stand_cfg)
            self.publish(msg.header.stamp)
            return
        # Gate 5 again on the new map: a box drawn into it now confirms its candidate.
        for c in self.tracker.update_map(self.grid):
            x, y = c.position
            self.get_logger().info(f"VICTIM #{c.id} confirmed at ({x:.2f}, {y:.2f}) once the "
                                   f"map showed the box: {len(c.points)} detections, "
                                   f"{len(c.viewpoints)} viewpoints")
        self.others.update_map(self.grid)
        if self.tracker.candidates or self.others.candidates:
            self.publish(msg.header.stamp)

    def on_keyframes(self, msg):
        """New keyframe poses. Usually one more keyframe and the rest unchanged: only record
        them. After a loop closure the old ones moved: move everything anchored to them."""
        poses = [(q.position.x, q.position.y, _yaw(q.orientation)) for q in msg.poses]
        n = min(len(poses), len(self.keyframes))
        shift = max((max(abs(a[0] - b[0]), abs(a[1] - b[1]), abs(a[2] - b[2]))
                     for a, b in zip(poses[:n], self.keyframes[:n])), default=0.0)
        self.keyframes = poses
        trackers = (self.tracker, self.others, self.proposals)
        if shift < 1e-4:
            for t in trackers:
                t.keyframes = list(poses)
            return
        results = [t.move_keyframes(poses) for t in trackers]
        moved = max(m for m, _ in results)
        self.reanchored += 1
        self.max_move = max(self.max_move, moved)
        for c in results[0][1]:
            x, y = c.position
            self.get_logger().info(f"VICTIM #{c.id} confirmed at ({x:.2f}, {y:.2f}) after a loop "
                                   f"closure joined its detections: {len(c.points)} detections "
                                   f"from {len(c.viewpoints)} viewpoints")
        for c in self.proposals.candidates:
            if self.grid is not None and self.fusion:
                self.standing[c.id] = free_standing(self.grid, c.position, self.stand_cfg)
        if moved >= 0.01:
            self.get_logger().info(f"keyframes moved (loop closure): victims and boxes moved "
                                   f"up to {100 * moved:.1f} cm")
        self.publish(msg.header.stamp)

    def on_frame(self, color_msg, depth_msg):
        if self.intrinsics is None:
            return
        self.frames += 1
        self.pending.append((color_msg, depth_msg))
        self.process_pending()

    def on_scan(self, msg):
        self.pending_scans.append(msg)

    def process_scans(self, now):
        """Queued scans, oldest first, once TF has the LiDAR's pose at their stamp: their
        box-shaped clusters in `map`."""
        while self.pending_scans:
            msg = self.pending_scans[0]
            stamp = Time.from_msg(msg.header.stamp)
            try:
                map_from_laser = _matrix(self.tf_buffer.lookup_transform(
                    self.map_frame, msg.header.frame_id, stamp).transform)
            except TransformException:
                if (now - stamp).nanoseconds * 1e-9 > self.pending_max_age:
                    self.pending_scans.popleft()
                    continue
                return
            self.pending_scans.popleft()
            n = len(msg.ranges)
            angles = msg.angle_min + msg.angle_increment * np.arange(n)
            t = stamp.nanoseconds * 1e-9
            boxes = boxes_to_map(find_boxes(np.asarray(msg.ranges), angles, msg.range_min,
                                            msg.range_max, self.box_cfg), map_from_laser, t)
            self.scans.append((t, boxes))
            new = False
            for b in boxes:
                if not b.hidden:
                    new |= self.proposals.add(t, b.center, b.sensor)[1] == "confirmed"
            if new:
                self.publish(msg.header.stamp)

    def process_pending(self):
        """Process queued frames, oldest first, as soon as TF has their camera pose (and,
        with fusion, a scan at least as new as the frame has been processed)."""
        now = self.get_clock().now()
        if self.fusion:
            self.process_scans(now)
        while self.pending:
            color_msg, depth_msg = self.pending[0]
            stamp = Time.from_msg(color_msg.header.stamp)
            optical = color_msg.header.frame_id
            age = (now - stamp).nanoseconds * 1e-9
            if (self.fusion and age <= self.pending_max_age
                    and (not self.scans or self.scans[-1][0] < stamp.nanoseconds * 1e-9)):
                return                                        # wait for the next scan
            try:
                map_from_optical = _matrix(self.tf_buffer.lookup_transform(
                    self.map_frame, optical, stamp).transform)
                base_from_optical = _matrix(self.tf_buffer.lookup_transform(
                    self.base_frame, optical, stamp).transform)
            except TransformException:
                if age > self.pending_max_age:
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
        if self.frames % self.seen_every == 0:
            self.seen.mark(*view_rays(depth, self.intrinsics, map_from_optical, self.cov_cfg))
        camera = map_from_optical[:2, 3]
        t = stamp.nanoseconds * 1e-9
        changed = False
        scan = nearest_scan(self.scans, t, self.fus_cfg) if self.fusion else None
        optical_from_map = np.linalg.inv(map_from_optical)
        grid = None if self.fusion else self.grid
        for b in blobs:
            if not b.accepted:
                continue
            xy = self.place(b, map_from_optical, optical_from_map, scan)
            if xy is None:
                continue
            self.accepted += 1
            c, what = self.tracker.add(t, xy, camera, grid)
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
            xy = self.place(b, map_from_optical, optical_from_map, scan, count=False)
            if xy is None:
                continue
            c, what = self.others.add(t, xy, camera, grid)
            self.dots.append((float(xy[0]), float(xy[1]), "other"))
            changed = True
            self.other_colour[c.id] = colour_name(bgr, b.bbox)
            if what == "confirmed":
                x, y = c.position
                self.get_logger().info(
                    f"not a victim: {self.other_colour[c.id]} box #{c.id} at ({x:.2f}, {y:.2f})")
        if self.fusion:
            changed |= self.vote(bgr, depth, optical_from_map)
        if changed:
            self.publish(color_msg.header.stamp)
        if self.debug_pub.get_subscription_count():
            self.publish_debug(bgr, blobs, color_msg.header)

    def vote(self, bgr, depth, optical_from_map):
        """The camera's vote on every proposal it has a clear view of in this frame
        (fusion.look_at). True if a proposal got its verdict."""
        red = None
        new = False
        for c in self.proposals.candidates:
            if len(c.points) < self.trk_cfg.min_detections:
                continue
            if red is None:
                red = red_mask(bgr, self.det_cfg)
            v = look_at(c.position, optical_from_map, self.intrinsics, depth, red, self.fus_cfg)
            if v is None:
                continue
            self.votes.setdefault(c.id, {"red": 0, "not red": 0, "wall": 0})[v] += 1
            state = self.proposal_state(c)
            if state in ("not a victim", "wall") and self.verdicts.get(c.id) != state:
                self.verdicts[c.id] = state
                new = True
                x, y = c.position
                vt = self.votes[c.id]
                self.get_logger().info(
                    f"not a victim: box #{c.id} at ({x:.2f}, {y:.2f}), "
                    f"{self.proposal_colour(c)}, {vt['not red']} clear views with no red"
                    if state == "not a victim" else
                    f"box? #{c.id} at ({x:.2f}, {y:.2f}) is a wall end: taller than a box in "
                    f"{vt['wall']} views")
        return new

    def proposal_state(self, c):
        """"red" (a red candidate there: the red tracker decides), "wall" (the camera saw
        it taller than a box), "not a victim" (enough clear views with no red), "wall end"
        (in the map, the tip of a wall), "unmapped" (not in the map yet), or "undecided"
        (a free-standing box nobody has decided: to inspect)."""
        r2 = self.trk_cfg.assoc_radius ** 2
        x, y = c.position
        if any((x - a) ** 2 + (y - b) ** 2 <= r2
               for a, b in (r.position for r in self.tracker.candidates)):
            return "red"
        vt = self.votes.get(c.id, {"red": 0, "not red": 0, "wall": 0})
        if vt["wall"] >= self.votes_wall and vt["wall"] > vt["not red"]:
            return "wall"
        if vt["not red"] >= self.votes_not_red:
            return "not a victim"
        standing = self.standing.get(c.id)
        if standing is False:
            return "wall end"
        if standing is None:
            return "unmapped"
        return "undecided"

    def proposal_colour(self, c):
        """Colour name from a box of another colour the camera found there, else "not red"."""
        r2 = self.trk_cfg.assoc_radius ** 2
        x, y = c.position
        for o in self.others.candidates:
            if (x - o.position[0]) ** 2 + (y - o.position[1]) ** 2 <= r2:
                return self.other_colour.get(o.id, "not red")
        return "not red"

    def place(self, blob, map_from_optical, optical_from_map, scan, count=True):
        """Map position of an accepted blob: its LiDAR box's centre (fusion; None if no box
        matches), or the depth image's estimate."""
        if not self.fusion:
            return (map_from_optical @ np.append(blob.point, 1.0))[:2]
        box = scan and pair(blob, scan[1], optical_from_map, self.intrinsics, self.fus_cfg)
        if not box:
            if count:
                self.no_lidar += 1
            blob.rejected_by = "no_lidar"                     # for the debug image
            return None
        return box.center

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
        self.inspect_pub.publish(String(data=json.dumps([
            {"kind": "red", "id": c.id, "xy": [round(v, 3) for v in c.position],
             "viewpoints": [[round(v, 3) for v in vp] for vp in c.viewpoints],
             "detections": len(c.points)}
            for c in self.tracker.candidates if not c.confirmed]
            + [{"kind": "box", "id": c.id, "xy": [round(v, 3) for v in c.position],
                "viewpoints": [], "detections": len(c.points)}
               for c in self.proposals.victims if self.proposal_state(c) == "undecided"])))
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
        shown = [o.position for o in self.others.victims]
        r2 = self.trk_cfg.assoc_radius ** 2
        for c in self.proposals.victims:
            state = self.proposal_state(c)
            x, y = c.position
            if state == "undecided" or (state == "not a victim" and all(
                    (x - a) ** 2 + (y - b) ** 2 > r2 for a, b in shown)):
                out.markers += self.proposal_markers(c, state, stamp)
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

    def proposal_markers(self, c, state, stamp):
        """Undecided: grey cube "box?". Non-victim by votes: blue cube "NOT A VICTIM"."""
        x, y = c.position
        undecided = state == "undecided"
        ns = "box, undecided" if undecided else "not a victim (votes)"
        m = Marker(ns=ns, id=20000 + c.id, type=Marker.CUBE, action=Marker.ADD)
        m.header.frame_id, m.header.stamp = self.map_frame, stamp
        m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, 0.15
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = 0.25 if undecided else 0.3
        m.scale.z = 0.3 if undecided else 0.4
        m.pose.position.z = 0.15 if undecided else 0.2
        m.color = (ColorRGBA(r=0.55, g=0.55, b=0.55, a=0.6) if undecided
                   else ColorRGBA(r=0.1, g=0.3, b=1.0, a=0.85))
        label = Marker(ns=ns + " label", id=20000 + c.id,
                       type=Marker.TEXT_VIEW_FACING, action=Marker.ADD)
        label.header = m.header
        label.pose.position.x, label.pose.position.y, label.pose.position.z = x, y, 0.45
        label.pose.orientation.w = 1.0
        label.scale.z = 0.1
        label.color = ColorRGBA(r=0.85, g=0.85, b=0.85, a=1.0)
        vt = self.votes.get(c.id, {"red": 0, "not red": 0, "wall": 0})
        label.text = (f"box? #{c.id} (LiDAR; camera votes: {vt['not red']} not red, "
                      f"{vt['wall']} wall)" if undecided else
                      f"NOT A VICTIM ({self.proposal_colour(c)})  {vt['not red']} views, no red")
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

    def publish_seen(self):
        msg = OccupancyGrid()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        c = self.cov_cfg
        n = self.seen.seen.shape[0]
        msg.info.resolution = c.resolution
        msg.info.width = msg.info.height = n
        msg.info.origin.position.x, msg.info.origin.position.y = c.origin
        msg.info.origin.orientation.w = 1.0
        msg.data = (self.seen.seen.astype(np.int8) * 100).ravel().tolist()
        self.seen_pub.publish(msg)

    def proposal_counts(self):
        out = {"undecided": 0, "not a victim": 0, "wall": 0, "wall end": 0, "unmapped": 0,
               "red": 0}
        for c in self.proposals.victims:
            out[self.proposal_state(c)] += 1
        return out

    def log_summary(self):
        self.get_logger().info(
            f"{self.frames} frames, {self.accepted} detections, "
            f"{len(self.tracker.floating)} floating candidates, "
            f"{len(self.tracker.candidates)} candidates, {len(self.tracker.victims)} victims, "
            f"{len(self.others.victims)} non-victim boxes"
            + (f", {self.no_lidar} red blobs with no LiDAR box, proposals: "
               + ", ".join(f"{n} {k}" for k, n in self.proposal_counts().items())
               if self.fusion else "")
            + (f", {self.no_tf} frames without TF" if self.no_tf else "")
            + (f", keyframes moved {self.reanchored} times (victims and boxes up to "
               f"{100 * self.max_move:.1f} cm)" if self.reanchored else ""))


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
