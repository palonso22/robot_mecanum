"""Our SLAM node.

    ros2 launch mecanum_slam slam.launch.py [use_sim_time:=true]

Needs /scan and TF odom → base_footprint → laser (the simulator, or a replayed recording
with `ros2 bag play`; our recordings contain /clock, so no `--clock`). Publishes /map,
TF map → odom and /slam/pose.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true",
                              description="Use /clock (simulator or replayed recording)"),
        Node(
            package="mecanum_slam",
            executable="slam_node",
            name="mecanum_slam",
            output="screen",
            parameters=[{"use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"),
                                                        value_type=bool)}],
        ),
    ])
