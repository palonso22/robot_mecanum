"""Read trajectories out of a recorded run (rosbag2). Needs ROS 2 sourced.

A run folder (from `ros2 run sar_bringup record_run`) is `<run>/run.yaml` + `<run>/bag/`;
a plain bag folder (with `metadata.yaml`) is accepted too.
"""
import math
import os

from trajectory import Trajectory


def resolve_bag(path):
    """The bag folder for a run folder or a bag folder."""
    for candidate in (path, os.path.join(path, "bag")):
        if os.path.isfile(os.path.join(candidate, "metadata.yaml")):
            return candidate
    raise FileNotFoundError(f"{path}: no rosbag2 metadata.yaml here or in {path}/bag")


def run_info(path):
    """Contents of `<run>/run.yaml`, or {} for a plain bag."""
    info_path = os.path.join(path, "run.yaml")
    if not os.path.isfile(info_path):
        return {}
    import yaml
    with open(info_path, encoding="utf-8") as f:
        return yaml.safe_load(f) or {}


def _yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _open(path, topics):
    import rosbag2_py
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=resolve_bag(path), storage_id="sqlite3"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    available = {t.name for t in reader.get_all_topics_and_types()}
    missing = [t for t in topics if t not in available]
    if missing:
        raise KeyError(f"topics {missing} not in bag (has: {', '.join(sorted(available))})")
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(topics)))
    return reader


def read_scans(path, topic="/scan"):
    """All scans: (stamps (N,), ranges (N × rays), angles (rays,), range_min, range_max, frame).

    Assumes every scan has the same geometry (true for the simulated LiDAR); raises otherwise.
    """
    import numpy as np
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import LaserScan

    reader = _open(path, [topic])
    stamps, ranges, geometry = [], [], None
    while reader.has_next():
        _, data, _ = reader.read_next()
        msg = deserialize_message(data, LaserScan)
        g = (len(msg.ranges), msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max,
             msg.header.frame_id)
        if geometry is None:
            geometry = g
        elif g != geometry:
            raise ValueError(f"scan geometry changed during the bag: {geometry} -> {g}")
        stamps.append(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
        ranges.append(np.asarray(msg.ranges, dtype=np.float32))
    if geometry is None:
        raise ValueError(f"no messages on {topic}")
    n, angle_min, inc, range_min, range_max, frame = geometry
    angles = angle_min + inc * np.arange(n)
    order = np.argsort(stamps, kind="stable")
    return (np.asarray(stamps)[order], np.vstack(ranges)[order], angles, range_min, range_max,
            frame)


def read_static_transform(path, parent, child):
    """(x, y, yaw) of `child` in `parent`, chaining the bag's /tf_static (2D part only)."""
    from rclpy.serialization import deserialize_message
    from tf2_msgs.msg import TFMessage

    reader = _open(path, ["/tf_static"])
    up = {}                                    # child frame -> (parent frame, x, y, yaw)
    while reader.has_next():
        _, data, _ = reader.read_next()
        for tf in deserialize_message(data, TFMessage).transforms:
            t = tf.transform.translation
            up[tf.child_frame_id] = (tf.header.frame_id, t.x, t.y, _yaw(tf.transform.rotation))
    chain, frame = [], child
    while frame != parent:
        if frame not in up:
            raise KeyError(f"no static transform chain from {parent} to {child} "
                           f"(stuck at {frame})")
        p, x, y, yaw = up[frame]
        chain.append((x, y, yaw))
        frame = p
    x, y, yaw = 0.0, 0.0, 0.0                  # compose parent -> ... -> child
    for bx, by, byaw in reversed(chain):
        c, s = math.cos(yaw), math.sin(yaw)
        x, y, yaw = x + c * bx - s * by, y + s * bx + c * by, yaw + byaw
    return x, y, math.atan2(math.sin(yaw), math.cos(yaw))


def read_tf_trajectory(path, parent, child):
    """Trajectory of `child` in `parent`, chaining the bag's /tf and /tf_static (2D part).

    Example: ("map", "base_footprint") composes our SLAM's map→odom with odometry's
    odom→base_footprint. The result is sampled at the timestamps of the fastest-changing
    edge next to `child`; every other edge is interpolated there (held at its first/last
    value outside its own time span; static edges are constant).
    """
    import numpy as np
    from rclpy.serialization import deserialize_message
    from tf2_msgs.msg import TFMessage

    reader = _open(path, ["/tf", "/tf_static"])
    edges = {}                                  # child -> (parent, [t], [x], [y], [yaw])
    two_parents = {}                            # child -> its other parent
    while reader.has_next():
        _, data, _ = reader.read_next()
        for tf in deserialize_message(data, TFMessage).transforms:
            e = edges.setdefault(tf.child_frame_id, (tf.header.frame_id, [], [], [], []))
            if e[0] != tf.header.frame_id:
                # Only a problem if this frame is on the requested chain (checked below):
                # the simulator's ground_truth_base display frame moves from odom to map
                # once SLAM runs.
                two_parents[tf.child_frame_id] = tf.header.frame_id
                continue
            t = tf.transform.translation
            e[1].append(tf.header.stamp.sec + tf.header.stamp.nanosec * 1e-9)
            e[2].append(t.x)
            e[3].append(t.y)
            e[4].append(_yaw(tf.transform.rotation))
    chain, frame = [], child
    while frame != parent:
        if frame not in edges:
            raise KeyError(f"no TF chain from {parent} to {child} (stuck at {frame})")
        if frame in two_parents:
            raise ValueError(f"frame {frame} has two parents: {edges[frame][0]} and "
                             f"{two_parents[frame]}")
        chain.append(Trajectory(*edges[frame][1:]))
        frame = edges[frame][0]
    chain.reverse()                             # parent -> ... -> child
    stamps = chain[-1].t
    x = np.zeros(len(stamps))
    y = np.zeros(len(stamps))
    yaw = np.zeros(len(stamps))
    for edge in chain:
        # Plain arrays, not Trajectory: np.interp holds the first/last value outside the
        # edge's time span, which repeats values; a Trajectory would drop the repeated stamps.
        ex = np.interp(stamps, edge.t, edge.x)
        ey = np.interp(stamps, edge.t, edge.y)
        eyaw = np.interp(stamps, edge.t, np.unwrap(edge.yaw))
        c, s = np.cos(yaw), np.sin(yaw)
        x, y, yaw = x + c * ex - s * ey, y + s * ex + c * ey, yaw + eyaw
    return Trajectory(stamps, x, y, yaw)


def read_odometry(path, topics):
    """{topic: Trajectory} for `nav_msgs/Odometry` topics, stamped with their headers."""
    import rosbag2_py
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=resolve_bag(path), storage_id="sqlite3"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    available = {t.name: t.type for t in reader.get_all_topics_and_types()}
    for topic in topics:
        if topic not in available:
            raise KeyError(f"topic {topic} not in bag (has: {', '.join(sorted(available))})")
        if available[topic] != "nav_msgs/msg/Odometry":
            raise TypeError(f"{topic} is {available[topic]}, expected nav_msgs/msg/Odometry")
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(topics)))
    samples = {topic: ([], [], [], []) for topic in topics}
    while reader.has_next():
        topic, data, _ = reader.read_next()
        msg = deserialize_message(data, Odometry)
        t, x, y, yaw = samples[topic]
        t.append(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
        x.append(msg.pose.pose.position.x)
        y.append(msg.pose.pose.position.y)
        yaw.append(_yaw(msg.pose.pose.orientation))
    return {topic: Trajectory(*cols) for topic, cols in samples.items()}
