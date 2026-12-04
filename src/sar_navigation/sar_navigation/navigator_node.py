"""ROS node: our navigator. Nav2's planner + our LiDAR-checked mecanum follower (follower.py).

Offers the same `navigate_to_pose` action (nav2_msgs/NavigateToPose) as Nav2's BT
navigator, so the explorer works with either; Nav2's controller server and BT navigator are
not started (nav.launch.py controller:=ours).

Per goal:
- asks Nav2's planner (`compute_path_to_pose`, Smac 2D on the global costmap) for a path,
  again every `replan_period_s` (the map grows while the robot drives);
- every cycle: robot pose from TF (map -> base_footprint), the latest /scan as points in the
  robot frame (laser mount from TF), its velocity from /odom, `follower.follow()` ->
  /cmd_vel, with a limit on how fast the command may change;
- within `goal_tolerance` of the goal, **turns in place** to the goal's heading (within
  `yaw_tolerance`; every turn command checked against the LiDAR like the rest), then
  **succeeds**. Turning blocked for `blocked_patience_s`, or longer than `turn_timeout_s`:
  it succeeds anyway (the position is reached) and says so. A goal with no orientation (all
  zeros) skips the turn. The mission needs this: an inspection pose is only useful facing
  the candidate;
- **recovery**: blocked (no safe command) for `blocked_patience_s`, less than
  `progress_distance` moved in `progress_timeout_s`, or no path from the planner (after a
  tight squeeze the robot's centre can be "in lethal space" in the global costmap, whose
  walls come from the SLAM map and are thicker than the real ones): back off up to
  `back_off_distance` toward the side with the most clearance, replan, try again; the
  second time, **abort** (the explorer then blacklists the goal);
- **a path that ends short of the goal** (the goal in a spot the footprint doesn't fit;
  `follower.path_end_decision`): at its end, a goal with no heading within
  `short_goal_tolerance` succeeds at once; anything else, at the end for
  `path_end_patience_s`, aborts instead of after `progress_timeout_s`;
- a new goal preempts the current one (the old one is aborted), as in Nav2.

Publishes /nav/markers: the carrot (orange), the footprint where the chosen command takes the
robot after `horizon` s (green; red when blocked), and in gap mode the measured gap (yellow:
the line between its two side points and its axis).
"""
import collections
import math
import threading
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PoseStamped, Twist
from nav_msgs.msg import Odometry
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import ColorRGBA
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from sar_navigation.follower import (FollowerConfig, back_off_direction, follow, is_safe,
                                     path_end_decision, trajectory_clearance)


def _yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class NavigatorNode(Node):
    def __init__(self):
        super().__init__("navigator")
        p = lambda name, default: self.declare_parameter(name, default).value  # noqa: E731
        self.map_frame = p("map_frame", "map")
        self.base_frame = p("base_frame", "base_footprint")
        self.rate_hz = p("rate_hz", 10.0)
        self.replan_period = p("replan_period_s", 1.0)
        self.goal_tolerance = p("goal_tolerance", 0.15)
        # The path can end short of the goal (a frontier point in a tight spot: Smac stops
        # where the footprint fits). At its end (within `path_end_tolerance`), a goal with no
        # heading within `short_goal_tolerance` is reached at once; anything else fails after
        # `path_end_patience_s` (maze_3: 30 s dithering at a path end 18 cm short of a
        # frontier goal). 8 cm, not 5: in a tight corner the follower slid 3-6 cm round an
        # end it couldn't reach (generated maze 2, 6 s), in and out of a 5 cm tolerance.
        self.path_end_tolerance = p("path_end_tolerance", 0.08)
        self.short_goal_tolerance = p("short_goal_tolerance", 0.30)
        self.path_end_patience = p("path_end_patience_s", 2.0)
        self.yaw_tolerance = p("yaw_tolerance", 0.17)       # rad, ~10 deg
        self.turn_timeout = p("turn_timeout_s", 15.0)
        self.final_turn_speed = p("final_turn_speed", 0.6)  # rad/s, at most
        self.blocked_patience = p("blocked_patience_s", 1.0)
        self.progress_distance = p("progress_distance", 0.2)
        self.progress_timeout = p("progress_timeout_s", 15.0)
        self.back_off_distance = p("back_off_distance", 0.3)
        self.max_accel = p("max_accel", 1.0)                # m/s^2
        self.max_turn_accel = p("max_turn_accel", 3.0)      # rad/s^2
        self.planner_id = p("planner_id", "GridBased")
        self.cfg = FollowerConfig(**{
            name: p(name, getattr(FollowerConfig, name))
            for name in FollowerConfig.__dataclass_fields__})

        self.group = ReentrantCallbackGroup()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=True)
        self.points = np.empty((0, 2))
        self.mount = None                                   # laser (x, y, yaw) on the robot
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data,
                                 callback_group=self.group)
        # The robot's velocity (base frame, wheel odometry): commands are checked as reached
        # from it at the drive's acceleration limit, then braked from (follower).
        self.velocity = None
        self.create_subscription(Odometry, p("odom_topic", "/odom"), self.on_odom, 10,
                                 callback_group=self.group)
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.marker_pub = self.create_publisher(MarkerArray, "/nav/markers", 10)
        self.planner = ActionClient(self, ComputePathToPose, "compute_path_to_pose",
                                    callback_group=self.group)
        self.lock = threading.Lock()
        self.active = None                                  # the goal handle being executed
        self.server = ActionServer(
            self, NavigateToPose, "navigate_to_pose", execute_callback=self.execute,
            goal_callback=lambda goal: GoalResponse.ACCEPT,
            cancel_callback=lambda handle: CancelResponse.ACCEPT,
            handle_accepted_callback=self.on_accepted, callback_group=self.group)
        self.get_logger().info("Navigator: Nav2 planner + LiDAR-checked mecanum follower, "
                               "serving navigate_to_pose")

    # --- inputs ---------------------------------------------------------------------------

    def on_scan(self, msg):
        if self.mount is None:
            try:
                tf = self.tf_buffer.lookup_transform(self.base_frame, msg.header.frame_id, Time())
            except TransformException:
                return
            t = tf.transform.translation
            self.mount = (t.x, t.y, _yaw(tf.transform.rotation))
        r = np.asarray(msg.ranges, dtype=float)
        a = msg.angle_min + np.arange(len(r)) * msg.angle_increment
        ok = np.isfinite(r) & (r >= msg.range_min) & (r <= msg.range_max)
        mx, my, myaw = self.mount
        x, y = r[ok] * np.cos(a[ok] + myaw), r[ok] * np.sin(a[ok] + myaw)
        self.points = np.stack([mx + x, my + y], 1)

    def on_odom(self, msg):
        v = msg.twist.twist
        self.velocity = (v.linear.x, v.linear.y, v.angular.z)

    def pose(self):
        try:
            tf = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
        except TransformException:
            return None
        t = tf.transform.translation
        return (t.x, t.y, _yaw(tf.transform.rotation))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # --- goals ----------------------------------------------------------------------------

    def on_accepted(self, handle):
        with self.lock:
            self.active = handle                            # preempts the running goal
        handle.execute()

    def execute(self, handle):
        goal = handle.request.pose
        gx, gy = goal.pose.position.x, goal.pose.position.y
        q = goal.pose.orientation
        gyaw = None if (q.x, q.y, q.z, q.w) == (0.0, 0.0, 0.0, 0.0) else _yaw(q)
        if gyaw is None:
            # The planner gets a valid (identity) orientation: a zero quaternion is none.
            goal = PoseStamped(header=goal.header, pose=goal.pose)
            goal.pose.orientation.w = 1.0
        self.get_logger().info(f"Goal ({gx:.2f}, {gy:.2f})")
        turning = None                                      # time the final turn started
        at_path_end = None                                  # since when at a short path's end
        recent = collections.deque(maxlen=int(5 * self.rate_hz))  # last 5 s of choices
        state = {"path": None, "pending": False, "failed": False, "asked": -math.inf}
        index = 0
        cmd_prev = (0.0, 0.0, 0.0)
        recoveries = 0
        memory = {}                                         # follower state for this goal
        blocked_since = None
        blocked_at = None                                   # where the robot was blocked
        progress = None
        result = NavigateToPose.Result()
        period = 1.0 / self.rate_hz

        def finish(how, why="", stop=True):
            if stop:                                        # not when a new goal takes over
                self.publish_cmd(0.0, 0.0, 0.0)
            if why:
                self.get_logger().info(f"Goal ({gx:.2f}, {gy:.2f}) {how}: {why}")
            getattr(handle, how)()
            return result

        next_tick = self.now()
        while rclpy.ok():
            # 10 Hz of *simulated* time, like Nav2's controller: at 0.1x real time a
            # wall-clock 10 Hz would run ~100 cycles per simulated second for nothing.
            next_tick += period
            while rclpy.ok() and self.now() < next_tick:
                time.sleep(0.005)
            if self.now() - next_tick > period:             # fell behind: don't catch up
                next_tick = self.now()
            with self.lock:
                if self.active is not handle:
                    return finish("abort", "preempted by a newer goal", stop=False)
            if handle.is_cancel_requested:
                return finish("canceled", "cancelled")
            pose = self.pose()
            if pose is None:
                continue
            t = self.now()
            if progress is None:
                progress = (t, pose[:2])

            # Path: ask the planner again every replan_period (the map keeps growing).
            if not state["pending"] and t - state["asked"] >= self.replan_period:
                self.request_path(goal, state)
                state["asked"] = t
            if state["failed"] and state["path"] is None:
                # Usually the start: after squeezing past a wall (our follower keeps 3 cm
                # to the real LiDAR points) the robot's centre can sit where the global
                # costmap, built from the SLAM map's thicker walls, says "lethal", and Smac
                # won't plan from there. Backing off moves it away from the walls.
                if recoveries >= 1:
                    return finish("abort", "the planner found no path, also after backing off")
                recoveries += 1
                self.get_logger().warn("the planner found no path: backing off")
                self.back_off(handle)
                state.update(failed=False, asked=-math.inf)
                progress, cmd_prev = None, (0.0, 0.0, 0.0)
                continue
            if state["path"] is None:
                continue
            if state.pop("new", False):
                index = 0

            to_goal = math.hypot(gx - pose[0], gy - pose[1])
            end = state["path"][-1]
            decision = None if turning is not None else path_end_decision(
                to_goal, math.hypot(end[0] - pose[0], end[1] - pose[1]), gyaw is not None,
                0.0 if at_path_end is None else t - at_path_end, self.goal_tolerance,
                self.path_end_tolerance, self.short_goal_tolerance, self.path_end_patience)
            if decision == "succeed":
                return finish("succeed", f"reached the end of the path, "
                                         f"{100 * to_goal:.0f} cm short of the goal")
            if decision == "abort":
                return finish("abort", f"the path ends {100 * to_goal:.0f} cm short of "
                                       "the goal")
            at_path_end = (at_path_end if at_path_end is not None else t) if decision else None
            if turning is not None or to_goal <= self.goal_tolerance:
                # At the goal: turn in place to its heading (once there, stay in this phase:
                # turning may shift the centre a little past the tolerance).
                if gyaw is None:
                    return finish("succeed", "reached")
                err = math.atan2(math.sin(gyaw - pose[2]), math.cos(gyaw - pose[2]))
                if abs(err) <= self.yaw_tolerance:
                    return finish("succeed", "reached" + (", turned to its heading"
                                                          if turning is not None else ""))
                if turning is None:
                    turning, blocked_since = t, None
                if t - turning > self.turn_timeout:
                    return finish("succeed", f"reached, but not turned to its heading "
                                             f"({math.degrees(err):.0f} deg off) in "
                                             f"{self.turn_timeout:.0f} s")
                wz = math.copysign(min(self.final_turn_speed, max(0.2, 1.5 * abs(err))), err)
                smoothed = self.smooth((0.0, 0.0, wz), cmd_prev, period)
                if not is_safe(self.points, *smoothed, self.cfg, self.velocity):
                    smoothed = (0.0, 0.0, 0.0)
                    blocked_since = blocked_since or t
                    if t - blocked_since > self.blocked_patience:
                        return finish("succeed", f"reached, but turning to its heading is "
                                                 f"blocked ({math.degrees(err):.0f} deg off)")
                else:
                    blocked_since = None
                cmd_prev = smoothed
                self.publish_cmd(*cmd_prev)
                continue

            cmd, index = follow(state["path"], pose, self.points, self.cfg, index,
                                self.velocity, memory)
            recent.append(cmd.reason.split(" (")[0] if not cmd.blocked else "blocked")
            self.publish_markers(cmd, pose)
            if math.hypot(pose[0] - progress[1][0], pose[1] - progress[1][1]) \
                    >= self.progress_distance:
                progress = (t, pose[:2])
            stuck = t - progress[0] > self.progress_timeout
            if cmd.blocked:
                if blocked_since is None:
                    ahead = state["path"][index:index + 12:3]
                    self.get_logger().warn(
                        f"blocked at ({pose[0]:.2f}, {pose[1]:.2f}, "
                        f"{math.degrees(pose[2]):.0f} deg), carrot ({cmd.carrot[0]:.2f}, "
                        f"{cmd.carrot[1]:.2f}), path ahead "
                        + " ".join(f"({x:.2f},{y:.2f})" for x, y in ahead)
                        + f"; clearance now {100 * cmd.clearance:.1f} cm; {cmd.reason}")
                if blocked_since is None:
                    blocked_since, blocked_at = t, pose[:2]
            elif blocked_at is not None and math.hypot(pose[0] - blocked_at[0],
                                                       pose[1] - blocked_at[1]) > 0.05:
                # Only real movement ends being blocked: an odd small turn that passes the
                # check in between must not reset the clock (the robot dithered in place).
                blocked_since = blocked_at = None
            if stuck or (blocked_since and t - blocked_since > self.blocked_patience):
                why = "no progress" if stuck else "blocked"
                tried = collections.Counter(recent).most_common(6)
                self.get_logger().warn(
                    f"{why} at ({pose[0]:.2f}, {pose[1]:.2f}, {math.degrees(pose[2]):.0f} deg); "
                    "last 5 s: " + ", ".join(f"{r} x{n}" for r, n in tried))
                if recoveries >= 1:
                    return finish("abort", f"{why} again after backing off")
                recoveries += 1
                self.get_logger().warn(f"{why}: backing off")
                self.back_off(handle)
                state["asked"] = -math.inf                  # replan from where we are now
                blocked_since = blocked_at = None
                progress, cmd_prev = None, (0.0, 0.0, 0.0)
                continue
            smoothed = self.smooth((cmd.vx, cmd.vy, cmd.wz), cmd_prev, period)
            # The smoothed command is a blend of the last one and the checked one: check it
            # too (near a wall the blend can be the unsafe one). If it fails, stop this
            # cycle; the next one starts again from standstill toward the checked command.
            if not is_safe(self.points, *smoothed, self.cfg, self.velocity):
                smoothed = (0.0, 0.0, 0.0)
            cmd_prev = smoothed
            self.publish_cmd(*cmd_prev)
        return finish("abort", "shutting down")

    def request_path(self, goal, state):
        if not self.planner.server_is_ready():
            return
        req = ComputePathToPose.Goal()
        req.goal = goal
        req.planner_id = self.planner_id
        req.use_start = False                               # from the robot's current pose
        state["pending"] = True

        def on_result(future):
            state["pending"] = False
            res = future.result()
            path = res.result.path.poses if res is not None else []
            if len(path) < 1:
                state["failed"] = True
                return
            state["path"] = np.array([[q.pose.position.x, q.pose.position.y] for q in path])
            state["new"] = True
            state["failed"] = False

        def on_goal(future):
            gh = future.result()
            if not gh.accepted:
                state["pending"], state["failed"] = False, True
                return
            gh.get_result_async().add_done_callback(on_result)

        self.planner.send_goal_async(req).add_done_callback(on_goal)

    def back_off(self, handle):
        """Translate up to back_off_distance toward the side with the most clearance."""
        a = back_off_direction(self.points, self.cfg, self.back_off_distance)
        if a is None:
            self.get_logger().warn("no direction to back off")
            return
        speed = 0.1
        vx, vy = speed * math.cos(a), speed * math.sin(a)
        start = self.pose()
        t0 = self.now()
        while rclpy.ok() and self.active is handle and not handle.is_cancel_requested:
            pose = self.pose()
            if pose and start and math.hypot(pose[0] - start[0], pose[1] - start[1]) \
                    >= self.back_off_distance:
                break
            if self.now() - t0 > self.back_off_distance / speed * 2:
                break
            if trajectory_clearance(self.points, vx, vy, 0.0, self.cfg) < 0.005:
                break
            self.publish_cmd(vx, vy, 0.0)
            time.sleep(1.0 / self.rate_hz)
        self.publish_cmd(0.0, 0.0, 0.0)

    # --- outputs --------------------------------------------------------------------------

    def smooth(self, want, prev, dt):
        dv, dw = self.max_accel * dt, self.max_turn_accel * dt
        clip = lambda w, p, d: p + max(-d, min(d, w - p))  # noqa: E731
        return (clip(want[0], prev[0], dv), clip(want[1], prev[1], dv),
                clip(want[2], prev[2], dw))

    def publish_cmd(self, vx, vy, wz):
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = float(vx), float(vy), float(wz)
        self.cmd_pub.publish(msg)

    def publish_markers(self, cmd, pose):
        stamp = self.get_clock().now().to_msg()
        out = MarkerArray()
        if cmd.carrot is not None:
            m = Marker(ns="carrot", id=0, type=Marker.SPHERE, action=Marker.ADD)
            m.header.frame_id, m.header.stamp = self.map_frame, stamp
            m.pose.position.x, m.pose.position.y = cmd.carrot
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = 0.08
            m.color = ColorRGBA(r=1.0, g=0.5, b=0.0, a=1.0)
            out.markers.append(m)
        # Footprint after `horizon` s of the chosen command (robot frame -> map).
        h = self.cfg.horizon
        x, y, th = cmd.vx * h, cmd.vy * h, cmd.wz * h       # small-angle approximation
        lx, ly = self.cfg.length / 2, self.cfg.width / 2
        c0, s0 = math.cos(pose[2]), math.sin(pose[2])
        m = Marker(ns="projected", id=0, type=Marker.LINE_STRIP, action=Marker.ADD)
        m.header.frame_id, m.header.stamp = self.map_frame, stamp
        m.pose.orientation.w = 1.0
        m.scale.x = 0.01
        m.color = (ColorRGBA(r=0.9, g=0.1, b=0.1, a=1.0) if cmd.blocked
                   else ColorRGBA(r=0.1, g=0.8, b=0.2, a=1.0))
        for cx, cy in ((lx, ly), (lx, -ly), (-lx, -ly), (-lx, ly), (lx, ly)):
            rx = x + math.cos(th) * cx - math.sin(th) * cy
            ry = y + math.sin(th) * cx + math.cos(th) * cy
            m.points.append(Point(x=pose[0] + c0 * rx - s0 * ry,
                                  y=pose[1] + s0 * rx + c0 * ry, z=0.02))
        out.markers.append(m)
        # The measured gap: yellow line between its two side points, arrow along its axis.
        g = Marker(ns="gap", id=0, type=Marker.LINE_LIST, action=Marker.ADD)
        g.header.frame_id, g.header.stamp = self.map_frame, stamp
        g.pose.orientation.w = 1.0
        g.scale.x = 0.015
        g.color = ColorRGBA(r=1.0, g=0.9, b=0.0, a=1.0)
        if cmd.gap is not None:
            gp = cmd.gap
            to_map = lambda px, py: Point(x=pose[0] + c0 * px - s0 * py,  # noqa: E731
                                          y=pose[1] + s0 * px + c0 * py, z=0.03)
            ax, ay = math.cos(gp.axis), math.sin(gp.axis)
            cx, cy = gp.center
            g.points = [to_map(*gp.left), to_map(*gp.right),
                        to_map(cx - 0.3 * ax, cy - 0.3 * ay), to_map(cx + 0.3 * ax, cy + 0.3 * ay)]
        else:
            g.action = Marker.DELETE
        out.markers.append(g)
        self.marker_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = NavigatorNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_cmd(0.0, 0.0, 0.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
