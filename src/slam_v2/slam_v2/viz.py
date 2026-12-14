"""ROS messages for watching the SLAM in RViz (nothing here changes the estimate).

poses_msg:   pose graph nodes  -> PoseArray (one arrow per keyframe)
edges_msg:   pose graph edges  -> Marker LINE_LIST (one segment per edge)
path_msg:    list of poses     -> Path (the ground truth line)
cloud_msg:   2D points         -> PointCloud2 (the current scan)

All poses are (x, y, theta) arrays; `frame` is the frame they are expressed in.
"""
import math

from geometry_msgs.msg import Point, Pose, PoseArray, PoseStamped
from nav_msgs.msg import Path
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from visualization_msgs.msg import Marker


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


def edges_msg(poses, edges, frame, stamp):
    msg = Marker()
    msg.header.frame_id, msg.header.stamp = frame, stamp
    msg.ns, msg.id = "pose_graph_edges", 0
    msg.type, msg.action = Marker.LINE_LIST, Marker.ADD
    msg.pose.orientation.w = 1.0
    msg.scale.x = 0.02                                   # line width, m
    msg.color.r, msg.color.g, msg.color.b, msg.color.a = 1.0, 0.6, 0.0, 1.0   # orange
    for i, j, _, _ in edges:
        msg.points.append(Point(x=float(poses[i][0]), y=float(poses[i][1])))
        msg.points.append(Point(x=float(poses[j][0]), y=float(poses[j][1])))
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
