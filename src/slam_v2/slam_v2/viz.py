"""ROS messages for watching the SLAM in RViz (nothing here changes the estimate).

poses_msg:   pose graph nodes  -> PoseArray (one arrow per keyframe)
graph_msg:   pose graph        -> MarkerArray: keyframe dots, sequential edges (blue),
             loop closures (pink), like the first SLAM
path_msg:    list of poses     -> Path (the ground truth line)
cloud_msg:   2D points         -> PointCloud2 (the current scan)

All poses are (x, y, theta) arrays; `frame` is the frame they are expressed in.
"""
import math

from geometry_msgs.msg import Point, Pose, PoseArray, PoseStamped
from nav_msgs.msg import Path
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from visualization_msgs.msg import Marker, MarkerArray


def to_pose(p):
    pose = Pose()
    pose.position.x, pose.position.y = float(p[0]), float(p[1])
    pose.orientation.z = math.sin(p[2] / 2.0)
    pose.orientation.w = math.cos(p[2] / 2.0)
    return pose


def poses_msg(poses, frame, stamp):
    msg = PoseArray()
    msg.header.frame_id, msg.header.stamp = frame, stamp
    msg.poses = [to_pose(p) for p in poses]
    return msg


def graph_msg(poses, edges, frame, stamp):
    """The pose graph drawn like the first SLAM (branch `slam`): keyframes as blue dots,
    sequential edges (i -> i+1) as thin blue lines, loop closures as pink lines."""
    msg = MarkerArray()
    for mid, (ns, kind, color, width) in enumerate((
            ("keyframes", Marker.SPHERE_LIST, (0.1, 0.4, 0.9), 0.06),
            ("sequential", Marker.LINE_LIST, (0.1, 0.4, 0.9), 0.015),
            ("loop", Marker.LINE_LIST, (0.9, 0.1, 0.8), 0.02))):
        m = Marker()
        m.header.frame_id, m.header.stamp = frame, stamp
        m.ns, m.id, m.type, m.action = ns, mid, kind, Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = width
        m.color.r, m.color.g, m.color.b = color
        m.color.a = 1.0
        if ns == "keyframes":
            ids = range(len(poses))
        else:   # an edge i -> i+1 is odometry/ICP between neighbours; any other is a loop
            ids = [q for i, j, _, _ in edges if (j != i + 1) == (ns == "loop") for q in (i, j)]
        m.points = [Point(x=float(poses[q][0]), y=float(poses[q][1]), z=0.05) for q in ids]
        msg.markers.append(m)
    return msg


def path_msg(poses, frame, stamp):
    msg = Path()
    msg.header.frame_id, msg.header.stamp = frame, stamp
    for p in poses:
        ps = PoseStamped()
        ps.header = msg.header
        ps.pose = to_pose(p)
        msg.poses.append(ps)
    return msg


def cloud_msg(points, frame, stamp):
    header = Header(frame_id=frame, stamp=stamp)
    return point_cloud2.create_cloud_xyz32(header, [(float(x), float(y), 0.0) for x, y in points])
