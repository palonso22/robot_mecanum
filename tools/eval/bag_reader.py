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
