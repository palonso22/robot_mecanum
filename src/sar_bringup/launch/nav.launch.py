"""Nav2 on our SLAM's live map (Stage 5).

    ros2 launch sar_bringup nav.launch.py [params_file:=<path>] [controller:=nav2|ours]

Starts planner_server (Smac 2D), controller_server (Regulated Pure Pursuit),
behavior_server (spin, back up, wait), bt_navigator and a lifecycle manager that brings them
up. There is no map_server and no AMCL: the global costmap reads /map from mecanum_slam and
map -> odom comes from SLAM, so start SLAM first (stage0.launch.py slam:=true nav:=true does
both). The controller publishes /cmd_vel: don't run keyboard teleop at the same time, it
publishes /cmd_vel continuously and the two would fight.

Send a goal with RViz's "2D Goal Pose" tool (stage5.rviz).

controller:=ours (Stage 6): only Nav2's planner runs; our navigator (sar_navigation
navigator_node) serves navigate_to_pose and drives with its own LiDAR-checked mecanum
follower instead of the controller server, behaviour server and BT navigator.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

NODES = [
    ("nav2_planner", "planner_server"),
    ("nav2_controller", "controller_server"),
    ("nav2_behaviors", "behavior_server"),
    ("nav2_bt_navigator", "bt_navigator"),
]


def _nodes(context):
    params = LaunchConfiguration("params_file")
    ours = LaunchConfiguration("controller").perform(context) == "ours"
    servers = NODES[:1] if ours else NODES                  # planner only, with ours
    nodes = [Node(package=package, executable=name, name=name, output="screen",
                  parameters=[params], respawn=False)
             for package, name in servers]
    nodes.append(Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_navigation",
        output="screen",
        parameters=[{"use_sim_time": True, "autostart": True,
                     "node_names": [name for _, name in servers],
                     # SLAM's map -> odom may be briefly missing at start-up.
                     "bond_timeout": 10.0}],
    ))
    if ours:
        nodes.append(Node(package="sar_navigation", executable="navigator_node",
                          name="navigator", output="screen",
                          parameters=[{"use_sim_time": True}]))
    return nodes


def generate_launch_description():
    default_params = os.path.join(get_package_share_directory("sar_bringup"), "config",
                                  "nav2.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("params_file", default_value=default_params,
                              description="Nav2 parameters"),
        DeclareLaunchArgument("controller", default_value="nav2",
                              description="nav2 (Regulated Pure Pursuit) or ours "
                                          "(sar_navigation)"),
        OpaqueFunction(function=_nodes),
    ])
