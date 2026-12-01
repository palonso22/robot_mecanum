"""ROS node: autonomous exploration (Stage 5c). Frontiers on the live SLAM map -> Nav2 goals.

Inputs:
- `/map` (nav_msgs/OccupancyGrid, transient local) from mecanum_slam;
- TF `map -> base_footprint` (SLAM's map -> odom on top of odometry): where the robot is;
- Nav2's `navigate_to_pose` action.

Every `replan_period_s` (1 s, the map's own rate) it runs `frontiers.find_frontiers()` on
the latest map and:

- **no goal yet**: sends the best frontier's goal to Nav2;
- **driving to a goal**: if the goal's frontier has been seen (no frontier cell within
  `seen_radius` of the goal any more), the trip is no longer worth finishing: it sends the
  next best goal straight away (a new goal preempts the current one in Nav2, no cancel
  needed). It also blacklists the goal and moves on if the robot has not moved
  `stuck_distance` in `stuck_timeout_s`;
- **Nav2 finished**: aborted -> blacklist the goal; succeeded but the frontier is still
  there (unknown space the LiDAR can't see into from there) -> blacklist it too, otherwise
  the robot would be sent back to it forever.
- **no reachable frontier** for `done_confirmations` cycles in a row (one empty map is not
  enough: right after a loop closure the map is being rebuilt) -> mapping complete: drive
  back to where exploration started, then stop.

Exploration starts on its own once Nav2's action server is up, the first map has arrived and
TF gives the robot's pose; that pose is the "start" it returns to.

Outputs:
- `/explore/markers` (visualization_msgs/MarkerArray): frontier clusters (green = reachable,
  grey = blacklisted, red = unreachable), the current goal (orange sphere) and blacklisted
  points (black);
- the log: every goal, why it was dropped, and a summary at the end (time, distance driven,
  goals).

Parameters: the timing ones below plus every field of `frontiers.FrontierConfig`
(free_threshold, robot_radius, min_size_m, gain_weight, distance_weight, ...).
"""
import dataclasses
import math

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point, PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import ColorRGBA
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from sar_exploration.frontiers import FrontierConfig, find_frontiers

EXPLORING, RETURNING, DONE = "exploring", "returning", "done"


def _yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _color(r, g, b, a=1.0):
    return ColorRGBA(r=float(r), g=float(g), b=float(b), a=float(a))


class ExplorerNode(Node):
    def __init__(self, name="explorer"):
        super().__init__(name)
        p = lambda name, default: self.declare_parameter(name, default).value  # noqa: E731
        self.map_frame = p("map_frame", "map")
        self.base_frame = p("base_frame", "base_footprint")
        self.seen_radius = p("seen_radius", 0.3)
        self.stuck_distance = p("stuck_distance", 0.3)
        self.stuck_timeout = p("stuck_timeout_s", 30.0)
        self.done_confirmations = p("done_confirmations", 3)
        self.return_to_start = p("return_to_start", True)
        self.cfg = FrontierConfig(**{
            f.name: p(f.name, f.default) for f in dataclasses.fields(FrontierConfig)})

        self.map = None                    # latest OccupancyGrid
        self.state = None                  # None until started, then EXPLORING/RETURNING/DONE
        self.start_pose = None             # (x, y, yaw) where exploration began
        self.goal = None                   # (x, y) Nav2 is driving to, or None
        self.goal_handle = None
        self.goal_seq = 0                  # tells results of old goals from the current one
        self.blacklist = []
        self.empty_cycles = 0
        self.progress = None               # (time, (x, y)) of the last real movement
        self.last_xy = None
        self.driven = 0.0
        self.goals_sent = 0
        self.t_start = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, map_qos)
        self.marker_pub = self.create_publisher(MarkerArray, "/explore/markers", 10)
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.create_timer(p("replan_period_s", 1.0), self.step)
        self.get_logger().info("Explorer: waiting for /map, TF and Nav2's navigate_to_pose")

    # --- inputs ---------------------------------------------------------------------------

    def on_map(self, msg):
        self.map = msg

    def robot_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
        except TransformException:
            return None
        t = tf.transform.translation
        return (t.x, t.y, _yaw(tf.transform.rotation))

    def grid(self):
        info = self.map.info
        data = np.asarray(self.map.data, dtype=np.int16).reshape(info.height, info.width)
        return data, info.resolution, (info.origin.position.x, info.origin.position.y)

    # --- the loop -------------------------------------------------------------------------

    def step(self):
        pose = self.robot_pose()
        if self.state is None:
            if self.map is None or pose is None or not self.nav.server_is_ready():
                return
            self.state, self.start_pose = EXPLORING, pose
            self.t_start = self.now()
            self.get_logger().info(
                f"Exploration started at ({pose[0]:.2f}, {pose[1]:.2f})")
        if pose is None or self.state == DONE:
            return
        self.track_motion(pose)
        if self.state == RETURNING:
            return

        data, res, origin = self.grid()
        result = find_frontiers(data, res, origin, pose[:2], self.cfg, self.blacklist)
        self.publish_markers(result, res)
        if result.start is None:
            self.get_logger().warn("Robot is not on a passable cell of the map; waiting",
                                   throttle_duration_sec=5.0)
            return
        best = result.best

        if self.goal is not None:
            if self.stuck():
                self.drop_goal(f"no progress for {self.stuck_timeout:.0f} s")
            elif not self.still_frontier(self.goal, result):
                if best is not None:
                    self.get_logger().info("Goal's frontier has been seen; next one")
                    self.send(best)
                else:
                    self.get_logger().info("Goal's frontier has been seen; none left")
                    self.cancel()
            return

        if best is None:
            self.empty_cycles += 1
            if self.empty_cycles >= self.done_confirmations:
                self.finish_exploring(result)
            return
        self.empty_cycles = 0
        self.send(best)

    def still_frontier(self, goal, result):
        r2 = self.seen_radius ** 2
        for f in result.frontiers:
            x, y = self.cell_xy(f.cells)
            if np.any((x - goal[0]) ** 2 + (y - goal[1]) ** 2 <= r2):
                return True
        return False

    def cell_xy(self, cells):
        info = self.map.info
        return (info.origin.position.x + (cells[:, 1] + 0.5) * info.resolution,
                info.origin.position.y + (cells[:, 0] + 0.5) * info.resolution)

    def track_motion(self, pose):
        xy, now = pose[:2], self.now()
        if self.last_xy is not None:
            self.driven += math.hypot(xy[0] - self.last_xy[0], xy[1] - self.last_xy[1])
        self.last_xy = xy
        if self.progress is None or math.hypot(
                xy[0] - self.progress[1][0], xy[1] - self.progress[1][1]) >= self.stuck_distance:
            self.progress = (now, xy)

    def stuck(self):
        return self.now() - self.progress[0] > self.stuck_timeout

    def drop_goal(self, why):
        self.get_logger().warn(f"Blacklisting goal ({self.goal[0]:.2f}, {self.goal[1]:.2f}): "
                               f"{why}")
        self.blacklist.append(self.goal)
        self.cancel()

    def finish_exploring(self, result):
        n = len(result.frontiers)
        self.get_logger().info(
            f"Mapping complete: no reachable frontier ({n} left unreachable or blacklisted, "
            f"{len(self.blacklist)} blacklisted goals), {self.summary()}")
        if self.return_to_start:
            self.state = RETURNING
            self.get_logger().info(f"Returning to start ({self.start_pose[0]:.2f}, "
                                   f"{self.start_pose[1]:.2f})")
            self.send_pose(self.start_pose[:2])
        else:
            self.state = DONE

    def summary(self):
        return (f"{self.now() - self.t_start:.0f} s, {self.driven:.1f} m driven, "
                f"{self.goals_sent} goals sent")

    # --- Nav2 -----------------------------------------------------------------------------

    def send(self, frontier):
        self.get_logger().info(
            f"Goal ({frontier.goal[0]:.2f}, {frontier.goal[1]:.2f}): frontier "
            f"{frontier.size:.2f} m wide, {frontier.distance:.2f} m away")
        self.send_pose(frontier.goal)                    # no heading: no turn at the end

    def send_pose(self, xy, yaw=None):
        """Drive to xy. yaw: the heading to end with, or None (no orientation in the goal:
        the navigator doesn't turn there; at a frontier or home a turn is just a risk near
        wall corners)."""
        msg = NavigateToPose.Goal()
        msg.pose = PoseStamped()
        msg.pose.header.frame_id = self.map_frame        # stamp 0: latest transform
        msg.pose.pose.position.x, msg.pose.pose.position.y = float(xy[0]), float(xy[1])
        if yaw is not None:
            msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
            msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        else:                                             # all zeros: "no heading"
            msg.pose.pose.orientation.w = 0.0
        self.goal_seq += 1
        seq = self.goal_seq
        self.goal = tuple(xy)
        self.goals_sent += 1
        self.progress = (self.now(), self.last_xy)
        future = self.nav.send_goal_async(msg)
        future.add_done_callback(lambda f: self.on_goal_response(f, seq))

    def on_goal_response(self, future, seq):
        handle = future.result()
        if seq != self.goal_seq:
            return                                       # already replaced
        if not handle.accepted:
            self.get_logger().warn("Nav2 rejected the goal")
            self.goal_finished(GoalStatus.STATUS_ABORTED)
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(
            lambda f: self.on_result(f.result().status, seq))

    def on_result(self, status, seq):
        if seq != self.goal_seq:
            return                                       # preempted by a newer goal
        self.goal_finished(status)

    def goal_finished(self, status):
        goal, self.goal, self.goal_handle = self.goal, None, None
        if self.state == RETURNING:
            ok = status == GoalStatus.STATUS_SUCCEEDED
            self.get_logger().info(("Back at the start" if ok else
                                    "Could not get back to the start") + f": {self.summary()}")
            self.state = DONE
            return
        if status == GoalStatus.STATUS_SUCCEEDED:
            # Reached it: if its frontier is still there, being there doesn't clear it.
            if self.map is not None and self.last_xy is not None:
                data, res, origin = self.grid()
                result = find_frontiers(data, res, origin, self.last_xy, self.cfg,
                                        self.blacklist)
                if self.still_frontier(goal, result):
                    self.get_logger().warn(f"Reached ({goal[0]:.2f}, {goal[1]:.2f}) but its "
                                           "frontier is still there; blacklisting it")
                    self.blacklist.append(goal)
        elif status == GoalStatus.STATUS_ABORTED:
            self.get_logger().warn(f"Nav2 gave up on ({goal[0]:.2f}, {goal[1]:.2f}); "
                                   "blacklisting it")
            self.blacklist.append(goal)
        # STATUS_CANCELED: we cancelled it ourselves, already handled.

    def cancel(self):
        self.goal_seq += 1                               # ignore the old goal's result
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        self.goal, self.goal_handle = None, None

    # --- RViz -----------------------------------------------------------------------------

    def publish_markers(self, result, res):
        stamp = self.get_clock().now().to_msg()
        markers = MarkerArray()
        clear = Marker(action=Marker.DELETEALL)
        markers.markers.append(clear)

        def marker(ns, mid, kind, scale, color):
            m = Marker(ns=ns, id=mid, type=kind, action=Marker.ADD)
            m.header.frame_id, m.header.stamp = self.map_frame, stamp
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = scale
            m.color = color
            return m

        for k, f in enumerate(result.frontiers):
            color = (_color(0.0, 0.8, 0.2) if f.reachable and not f.blacklisted else
                     _color(0.4, 0.4, 0.4) if f.blacklisted else _color(0.9, 0.1, 0.1))
            m = marker("frontiers", k, Marker.CUBE_LIST, res, color)
            m.scale.z = 0.02
            x, y = self.cell_xy(f.cells)
            m.points = [Point(x=float(a), y=float(b), z=0.02) for a, b in zip(x, y)]
            markers.markers.append(m)
        if self.goal is not None:
            m = marker("goal", 0, Marker.SPHERE, 0.2, _color(1.0, 0.5, 0.0))
            m.pose.position.x, m.pose.position.y = self.goal
            markers.markers.append(m)
        if self.blacklist:
            m = marker("blacklist", 0, Marker.SPHERE_LIST, 0.12, _color(0.0, 0.0, 0.0))
            m.points = [Point(x=float(a), y=float(b), z=0.05) for a, b in self.blacklist]
            markers.markers.append(m)
        self.marker_pub.publish(markers)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9


def main(args=None):
    rclpy.init(args=args)
    node = ExplorerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
