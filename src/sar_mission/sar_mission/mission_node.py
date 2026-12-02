"""ROS node: the search-and-rescue mission (Stage 7). Explorer + inspection + return.

It is sar_exploration's explorer (frontier goals until the map is complete: MAPPING, same
parameters, same `/explore/markers`) with `mission.Mission` deciding when to stop and look:
while mapping, a candidate that can be seen from a pose at most `mission.near_drive` metres
away pauses the frontier goal for an inspection, then mapping resumes; after mapping, the
rest; then, instead of driving straight home as the explorer does:

- **INSPECTING**: perception lists the candidates that need a look on `/sar/to_inspect`
  (std_msgs/String, JSON: kind, id, xy, viewpoints, detections; latched). For the chosen one
  `inspection.inspection_pose()` finds a new place to see it from on the current map (with
  the explorer's passable cells and driving distances); the robot drives there, faces it and
  waits `look_s` while perception gets frames from there. A drive that makes no progress for
  `stuck_timeout_s` is cancelled and counts as a failed attempt;
- **SEARCHING** (7b): perception publishes the floor its camera has seen on `/sar/seen`;
  with less than `search.coverage_goal` of the floor that matters seen, `search.search_pose()`
  finds the pose that would see the most unseen floor per metre driven; drive there, face
  that way, look; until enough is seen or no pose is worth it;
- **RETURNING** to where it started, then **DONE**, with a summary in the log. A failed
  drive home is retried (`mission.return_attempts`).

At any time before returning (7c, mission.go_home_reason): once `mission.expected_victims`
victims are confirmed (`/sar/victims`), or when the time left of `mission.time_limit_s` is
no more than the drive home needs, the current goal is dropped and the robot goes home.

Outputs: `/mission/markers` (the target being inspected and the pose it is seen from),
the log (every decision; a summary at the end).
"""
import dataclasses
import json
import math

import numpy as np

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point, PoseArray
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray

from sar_exploration.explorer_node import DONE, EXPLORING, RETURNING, ExplorerNode
from sar_exploration.frontiers import find_frontiers
from sar_mission.inspection import InspectConfig, inspection_pose
from sar_mission.search import SearchConfig, box_could_hide, search_pose
from sar_perception.coverage import CoverageConfig, cell_centres, target_cells
from sar_mission import mission as M

INSPECTING = "inspecting"


class MissionNode(ExplorerNode):
    def __init__(self):
        super().__init__("mission")
        p = lambda name, default: self.declare_parameter(name, default).value  # noqa: E731
        self.ins_cfg = InspectConfig(**{
            f.name: p(f"inspect.{f.name}", f.default)
            for f in dataclasses.fields(InspectConfig)})
        self.mission = M.Mission(M.MissionConfig(**{
            f.name: p(f"mission.{f.name}", f.default)
            for f in dataclasses.fields(M.MissionConfig)}))
        self.logged = 0                                    # mission.log entries printed
        self.inspection = None                             # (target xy, InspectionPose)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/sar/to_inspect", self.on_targets, latched)
        self.search_cfg = SearchConfig(**{
            f.name: p(f"search.{f.name}", f.default) for f in dataclasses.fields(SearchConfig)})
        self.coverage_goal = p("search.coverage_goal", 0.95)
        self.search_enabled = p("search.enabled", True)
        self.seen = None                                   # latest /sar/seen
        self.coverage = None                               # fraction, last computed
        self.create_subscription(OccupancyGrid, "/sar/seen", self.on_seen, latched)
        self.victims = 0                                   # confirmed, from /sar/victims
        self.create_subscription(PoseArray, "/sar/victims", self.on_victims, latched)
        self.return_tries = 0
        self.mission_pub = self.create_publisher(MarkerArray, "/mission/markers", 10)
        self.get_logger().info("Mission: explore, then inspect /sar/to_inspect, then return")

    def on_seen(self, msg):
        self.seen = msg

    def on_victims(self, msg):
        self.victims = len(msg.poses)

    def drive_home(self, pose):
        """Metres of path from pose to the start on the current map (straight line if the
        start isn't reachable on it)."""
        straight = math.hypot(self.start_pose[0] - pose[0], self.start_pose[1] - pose[1])
        data, res, origin = self.grid()
        i = int(math.floor((self.start_pose[1] - origin[1]) / res))
        j = int(math.floor((self.start_pose[0] - origin[0]) / res))
        if not (0 <= i < data.shape[0] and 0 <= j < data.shape[1]):
            return straight
        d = find_frontiers(data, res, origin, pose[:2], self.cfg).distance[i, j]
        return float(d) if np.isfinite(d) else straight

    def check_go_home(self, pose):
        """Go home now if mission.go_home_reason says so. True if it did."""
        cfg = self.mission.cfg
        if cfg.time_limit_s <= 0 and cfg.expected_victims <= 0:
            return False
        drive = self.drive_home(pose) if cfg.time_limit_s > 0 else 0.0
        why = M.go_home_reason(cfg, self.now() - self.t_start, drive, self.victims)
        if why is None:
            return False
        self.get_logger().info(f"Going home early ({why}) while {self.state}: "
                               f"{self.summary()}")
        self.cancel()
        self.inspection = None
        self.publish_mission_markers()
        self.start_return()
        return True

    def unseen_on_map(self):
        """(unseen floor that matters on the map's grid, fraction seen), or (None, None)."""
        if self.seen is None or self.map is None:
            return None, None
        grid = self.grid()
        target = target_cells(grid, CoverageConfig())
        i = self.seen.info
        seen = np.asarray(self.seen.data, dtype=np.int8).reshape(i.height, i.width) > 50
        xy = cell_centres(grid)
        sj = np.floor((xy[..., 0] - i.origin.position.x) / i.resolution).astype(int)
        si = np.floor((xy[..., 1] - i.origin.position.y) / i.resolution).astype(int)
        ok = (si >= 0) & (si < i.height) & (sj >= 0) & (sj < i.width)
        seen_map = np.zeros(target.shape, dtype=bool)
        seen_map[ok] = seen[si[ok], sj[ok]]
        n = int(target.sum())
        return target & ~seen_map, (float((target & seen_map).sum()) / n if n else 1.0)

    def searcher(self, pose):
        """search() -> SearchPose or None (enough floor seen, or no pose worth a trip)."""
        if not self.search_enabled:
            return None

        def search():
            unseen, frac = self.unseen_on_map()
            if unseen is None:
                return None
            self.coverage = frac
            if frac >= self.coverage_goal:
                self.get_logger().info(f"Search done: the camera has seen {100 * frac:.1f} % "
                                       "of the floor")
                return None
            data, res, origin = self.grid()
            # Only where the LiDAR can't rule a box out (next to its blind spots).
            unseen = unseen & box_could_hide(data, res, self.search_cfg)
            result = find_frontiers(data, res, origin, pose[:2], self.cfg)
            sp = search_pose(data, res, origin, unseen, result.passable, result.distance,
                             self.mission.search_poses, self.search_cfg)
            if sp is None:
                self.get_logger().info(
                    f"Search done: {100 * frac:.1f} % of the floor seen; "
                    f"{unseen.sum() * res ** 2:.2f} m2 unseen where a box could hide from the "
                    "LiDAR, no pose would see enough of it")
            return sp
        return search

    def on_targets(self, msg):
        try:
            self.mission.update_targets(json.loads(msg.data))
        except (ValueError, KeyError) as e:
            self.get_logger().warn(f"bad /sar/to_inspect message: {e}")

    # --- MAPPING -> INSPECTING ------------------------------------------------------------

    def finish_exploring(self, result):
        n = len(result.frontiers)
        self.get_logger().info(
            f"Mapping complete: no reachable frontier ({n} left unreachable or blacklisted, "
            f"{len(self.blacklist)} blacklisted goals), {self.summary()}")
        self.mission.mapping_done()
        self.state = INSPECTING
        open_ = self.mission.open_targets
        self.get_logger().info(
            f"Inspecting: {len(open_)} candidate(s) to look at"
            + "".join(f", {t.key[0]} #{t.key[1]} at ({t.xy[0]:.2f}, {t.xy[1]:.2f}) "
                      f"{t.detections} det, {len(t.viewpoints)} views" for t in open_))

    def planner(self, pose):
        """plan(target) -> InspectionPose or None, on the current map from `pose`."""
        data, res, origin = self.grid()
        result = find_frontiers(data, res, origin, pose[:2], self.cfg)

        def plan(target):
            # New view: away from where perception saw it and from our earlier poses.
            return inspection_pose(data, res, origin, target.xy,
                                   target.viewpoints + target.tried,
                                   result.passable, result.distance, self.ins_cfg)
        return plan

    def step(self):
        if self.state in (EXPLORING, INSPECTING) and self.map is not None:
            pose = self.robot_pose()
            if pose is not None and self.check_go_home(pose):
                return
        if self.state == EXPLORING and self.mission.open_targets:
            # Mapping: a candidate near enough for a short detour is looked at right away.
            pose = self.robot_pose()
            if pose is not None and self.map is not None:
                action = self.mission.step(self.now(), self.planner(pose))
                self.print_log()
                if action is not None and action.kind == "goto":
                    self.get_logger().info("Pausing mapping: a candidate is near")
                    self.cancel()                          # the frontier goal
                    self.state = INSPECTING
                    self.do(action)
                    self.publish_mission_markers()
                    return
        if self.state != INSPECTING:
            super().step()
            return
        pose = self.robot_pose()
        if pose is None:
            return
        self.track_motion(pose)
        if self.goal is not None and self.stuck():
            self.get_logger().warn(f"no progress for {self.stuck_timeout:.0f} s; giving "
                                   "up this inspection pose")
            self.cancel()
            self.mission.arrived(False, self.now())
        action = self.mission.step(self.now(), self.planner(pose), self.searcher(pose))
        self.print_log()
        if action is not None:
            self.do(action)
        self.publish_mission_markers()

    def do(self, action):
        if action.kind == "goto" and action.target.key[0] == "search":
            sp = action.pose
            ahead = (sp.x + math.cos(sp.yaw), sp.y + math.sin(sp.yaw))
            self.inspection = (ahead, sp)
            self.get_logger().info(
                f"Searching ({100 * (self.coverage or 0):.1f} % of the floor seen): from "
                f"({sp.x:.2f}, {sp.y:.2f}) facing {math.degrees(sp.yaw):.0f} deg, "
                f"{sp.gain:.2f} m2 unseen, {sp.drive:.1f} m drive")
            self.send_pose((sp.x, sp.y), sp.yaw)
        elif action.kind == "goto":
            t, ip = action.target, action.pose
            self.inspection = (t.xy, ip)
            self.get_logger().info(
                f"Inspecting {t.key[0]} #{t.key[1]} at ({t.xy[0]:.2f}, {t.xy[1]:.2f}) from "
                f"({ip.x:.2f}, {ip.y:.2f}), {ip.range:.2f} m away, {ip.drive:.1f} m drive "
                f"(attempt {t.attempts + 1})")
            self.send_pose((ip.x, ip.y), ip.yaw)
        elif action.kind == "cancel":
            self.get_logger().info(f"Cancelling the drive: {action.why}")
            self.cancel()
            self.inspection = None
        elif action.kind == "resume":
            self.inspection = None
            self.state = EXPLORING                         # the explorer picks a frontier
            self.get_logger().info(f"Back to mapping ({action.why})")
        elif action.kind == "return":
            self.inspection = None
            c = self.mission.counts()
            self.get_logger().info(
                f"Inspection and search over ({action.why}): {c['settled']} settled, "
                f"{c['given up']} given up, {self.summary()}")
            self.start_return()

    def start_return(self):
        if self.return_to_start:
            self.state = RETURNING
            self.get_logger().info(f"Returning to start ({self.start_pose[0]:.2f}, "
                                   f"{self.start_pose[1]:.2f})")
            self.send_pose(self.start_pose[:2])
        else:
            self.state = DONE

    def goal_finished(self, status):
        if (self.state == RETURNING and status != GoalStatus.STATUS_SUCCEEDED
                and self.return_tries < self.mission.cfg.return_attempts - 1):
            self.return_tries += 1
            self.goal, self.goal_handle = None, None
            self.get_logger().warn(f"Could not get back to the start; trying again "
                                   f"({self.return_tries + 1} of "
                                   f"{self.mission.cfg.return_attempts})")
            self.send_pose(self.start_pose[:2])
            return
        if self.state != INSPECTING:
            super().goal_finished(status)
            return
        goal, self.goal, self.goal_handle = self.goal, None, None
        ok = status == GoalStatus.STATUS_SUCCEEDED
        what = ("search" if self.mission.current is not None
                and self.mission.current.key[0] == "search" else "inspection")
        if not ok:
            self.get_logger().warn(f"Could not reach the {what} pose "
                                   f"({goal[0]:.2f}, {goal[1]:.2f})")
        else:
            look = (self.mission.cfg.search_look_s if what == "search"
                    else self.mission.cfg.look_s)
            self.get_logger().info(f"At the {what} pose; looking for {look:.0f} s")
        self.mission.arrived(ok, self.now())

    def print_log(self):
        for t, text in self.mission.log[self.logged:]:
            self.get_logger().info(text)
        self.logged = len(self.mission.log)

    # --- RViz -----------------------------------------------------------------------------

    def publish_mission_markers(self):
        out = MarkerArray()
        out.markers.append(Marker(action=Marker.DELETEALL))
        stamp = self.get_clock().now().to_msg()
        if self.inspection is not None:
            (tx, ty), ip = self.inspection
            arrow = Marker(ns="inspection pose", id=0, type=Marker.ARROW, action=Marker.ADD)
            arrow.header.frame_id, arrow.header.stamp = self.map_frame, stamp
            arrow.points = [Point(x=ip.x, y=ip.y, z=0.1), Point(x=tx, y=ty, z=0.1)]
            arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.04, 0.1, 0.12
            arrow.color = ColorRGBA(r=1.0, g=0.85, b=0.0, a=0.9)
            out.markers.append(arrow)
        for k, t in enumerate(self.mission.targets.values()):
            m = Marker(ns="inspection targets", id=k, type=Marker.CYLINDER, action=Marker.ADD)
            m.header.frame_id, m.header.stamp = self.map_frame, stamp
            m.pose.position.x, m.pose.position.y, m.pose.position.z = t.xy[0], t.xy[1], 0.01
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = 0.45
            m.scale.z = 0.02
            m.color = {"open": ColorRGBA(r=1.0, g=0.85, b=0.0, a=0.5),
                       "settled": ColorRGBA(r=0.2, g=0.8, b=0.2, a=0.5),
                       "given up": ColorRGBA(r=0.4, g=0.4, b=0.4, a=0.5)}[t.status]
            out.markers.append(m)
        self.mission_pub.publish(out)

    def summary(self):
        s = super().summary() + f", {self.victims} victims"
        if self.state in (INSPECTING, RETURNING, DONE) and self.mission.targets:
            c = self.mission.counts()
            s += f", inspections: {c['settled']} settled, {c['given up']} given up"
        if self.mission.search_poses or self.coverage is not None:
            s += (f", search poses: {len(self.mission.search_poses)}"
                  + (f", floor seen by the camera {100 * self.coverage:.1f} %"
                     if self.coverage is not None else ""))
        return s


def main(args=None):
    rclpy.init(args=args)
    node = MissionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

