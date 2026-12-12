"""Replay a recording into slam_v2: the node, the robot's static transforms and the bag player.

    ros2 launch slam_v2 replay.launch.py bag:=<run folder>/bag [start_offset:=105] [rate:=1.0]

e.g. bag:=$HOME/robot_mecanum/bags/20261127_111458_maze1_ideal/bag start_offset:=105
(in maze1_ideal the robot stands still for the first 106 s).

Why the static transforms are published here: the bag has only one /tf_static message, at
second 0, so playing with start_offset skips it and the node never learns where the LiDAR is.
The values below are the robot's mount, read from that message. The LiDAR is mounted turned
180 deg (yaw = pi).

The player starts 2 s after the node, so the node is already listening, and everything shuts
down when the bag ends. Our recordings contain /clock, so the player gets no --clock.
"""
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess,
                            IncludeLaunchDescription, RegisterEventHandler, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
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

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([FindPackageShare("slam_v2"), "launch", "slam.launch.py"])),
            launch_arguments={"use_sim_time": "true"}.items(),
        ),
        static_tf("base_footprint", "base_link", z=0.0714),
        static_tf("base_link", "laser_link", x=0.043, z=0.11, yaw=3.141592653589793),

        TimerAction(period=2.0, actions=[player]),
        RegisterEventHandler(OnProcessExit(target_action=player,
                                           on_exit=[EmitEvent(event=Shutdown())])),
    ])
