"""Replay a recording into slam_v2: the node, the robot's static transforms and the bag player.

    ros2 launch slam_v2 replay.launch.py bag:=<run folder>/bag [start_offset:=105] [rate:=1.0]
                                         [rviz:=true] [gazebo:=false]

e.g. bag:=$HOME/robot_mecanum/bags/20261127_111458_maze1_ideal/bag start_offset:=105
(in maze1_ideal the robot stands still for the first 106 s).

Why the static transforms are published here: the bag has only one /tf_static message, at
second 0, so playing with start_offset skips it and the node never learns where the LiDAR is.
The values below are the robot's mount, read from that message. The LiDAR is mounted turned
180 deg (yaw = pi).

RViz (rviz/replay.rviz) shows, in the odom frame: the pose graph (keyframe arrows and edge
lines), the ground truth (green), the current scan at the SLAM pose and /slam/pose.

gazebo:=true also opens Gazebo with the recording's world (from run.yaml next to the bag), and
a static copy of the robot follows the recorded ground truth (gazebo_follower.py). That
Gazebo has no ROS bridges, so it doesn't publish a /clock or /tf of its own.

The player starts 2 s after the node, so the node is already listening, and everything shuts
down when the bag ends. Our recordings contain /clock, so the player gets no --clock.
"""
import os
import re
import shutil

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess,
                            IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler,
                            TimerAction)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def static_tf(parent, child, x=0.0, y=0.0, z=0.0, yaw=0.0):
    return Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name=f"tf_{child}",
        arguments=["--frame-id", parent, "--child-frame-id", child,
                   "--x", str(x), "--y", str(y), "--z", str(z), "--yaw", str(yaw)],
        parameters=[{"use_sim_time": True}],
    )


def gazebo(context):
    """Gazebo server + window with the recording's world, and the ghost robot follower."""
    if LaunchConfiguration("gazebo").perform(context).lower() not in ("true", "1", "yes"):
        return []
    bag = LaunchConfiguration("bag").perform(context).rstrip("/")
    with open(os.path.join(os.path.dirname(bag), "run.yaml")) as f:
        world = yaml.safe_load(f)["world"]                       # e.g. maze_1_6x5
    pkg_gz = get_package_share_directory("yahboom_rosmaster_gazebo")
    world_path = os.path.join(pkg_gz, "worlds", world + ".world")
    with open(world_path) as f:
        world_name = re.search(r'<world name="([^"]+)"', f.read()).group(1)

    ign = shutil.which("ign")
    resources = os.pathsep.join([os.path.join(pkg_gz, "models"), os.path.join(pkg_gz, "worlds")])
    env = {"IGN_GAZEBO_RESOURCE_PATH": resources, "GZ_SIM_RESOURCE_PATH": resources,
           "LIBGL_ALWAYS_SOFTWARE": "0", "QT_QPA_PLATFORM": "xcb"}
    return [
        # `ign` is a ruby script; called through ruby, like the simulator does (version pin)
        ExecuteProcess(cmd=["ruby", ign, "gazebo", "-r", "-s", world_path, "--force-version", "6"],
                       additional_env=env, sigterm_timeout="3", output="log"),
        TimerAction(period=4.0, actions=[ExecuteProcess(
            cmd=["ruby", ign, "gazebo", "-g", "--force-version", "6", "--render-engine-gui", "ogre"],
            additional_env=env, sigterm_timeout="3", output="log")]),
        Node(package="slam_v2", executable="gazebo_follower", name="gazebo_follower",
             parameters=[{"world_name": world_name}], additional_env=env, output="screen"),
    ]


def generate_launch_description():
    player = ExecuteProcess(
        cmd=["ros2", "bag", "play", LaunchConfiguration("bag"),
             "--start-offset", LaunchConfiguration("start_offset"),
             "--rate", LaunchConfiguration("rate"),
             "--disable-keyboard-controls"],
        output="screen",
    )
    return LaunchDescription([
        DeclareLaunchArgument("bag", description="The recording: <run folder>/bag"),
        DeclareLaunchArgument("start_offset", default_value="0.0",
                              description="Seconds of the bag to skip"),
        DeclareLaunchArgument("rate", default_value="1.0", description="Playback speed"),
        DeclareLaunchArgument("rviz", default_value="true", description="Open RViz"),
        DeclareLaunchArgument("gazebo", default_value="false",
                              description="Open Gazebo with a robot that follows the ground truth"),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([FindPackageShare("slam_v2"), "launch", "slam.launch.py"])),
            launch_arguments={"use_sim_time": "true"}.items(),
        ),
        static_tf("base_footprint", "base_link", z=0.0714),
        static_tf("base_link", "laser_link", x=0.043, z=0.11, yaw=3.141592653589793),

        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            arguments=["-d", PathJoinSubstitution([FindPackageShare("slam_v2"), "rviz",
                                                   "replay.rviz"])],
            parameters=[{"use_sim_time": True}],
            condition=IfCondition(LaunchConfiguration("rviz")),
        ),

        OpaqueFunction(function=gazebo),

        TimerAction(period=2.0, actions=[player]),
        RegisterEventHandler(OnProcessExit(target_action=player,
                                           on_exit=[EmitEvent(event=Shutdown())])),
    ])
