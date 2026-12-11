"""Stage 0: simulator + RViz showing what the robot senses and how its odometry drifts.

    ros2 launch sar_bringup stage0.launch.py [world:=maze_1_6x5.world]
        [motion_profile:=ideal|stress] [motion_bias:=true] [odom_drift:=0..3 odom_drift_seed:=1]
        [gui:=false]
        [teleop:=true] [record:=true run_name:=maze1_ideal camera:=true]
        [slam:=true rviz_config:=stage2.rviz] [nav:=true] [controller:=ours] [explore:=true]
        [perception:=true] [mission:=true]
        [rgbd_camera:=false] [camera_rate:=10]

- Simulator: jar_bringup/sim.launch.py (render-engine handling), with its own RViz off.
- RViz: rviz/stage0.rviz, fixed frame `odom`: LiDAR, robot, TF, and two paths, red = what
  wheel odometry believes, green = the simulator's ground truth. `rviz_config` picks another
  file from sar_bringup/rviz (or a path), e.g. stage2.rviz for the SLAM map.
- slam:=true: also starts a SLAM, chosen by slam_type: toolbox (default; slam_toolbox,
  config/slam_toolbox.yaml) or v2 (our new SLAM, package slam_v2, being written on branch
  slam-v2; the first one, mecanum_slam, is on branch slam).
- rgbd_camera:=false: the simulator skips the RGB-D camera (LiDAR only). The camera is the
  most expensive sensor; without it the simulation runs much faster. Not with camera:=true.
- camera_rate:=10: render the camera at 10 Hz instead of 30 (Stage 6), much cheaper.
- nav:=true: also starts Nav2 on our SLAM's map (nav.launch.py); needs slam:=true. Use
  rviz_config:=stage5.rviz to see the costmaps and send goals. Not together with teleop.
- controller:=ours: with nav, our navigator (sar_navigation) instead of Nav2's controller.
- perception:=true: also starts the victim detector + tracker (sar_perception
  perception_node); needs slam:=true and rgbd_camera:=true (camera_rate:=10 is enough).
- explore:=true: also starts the explorer (sar_exploration explorer_node), which drives to
  frontiers until the map is complete and then returns to the start; needs nav:=true.
- mission:=true: the mission (sar_mission mission_node) instead of the explorer: explores
  the same way, then inspects the candidates perception lists on /sar/to_inspect, then
  returns; needs nav:=true and perception:=true. time_limit:=<s> (default 600, 0 = none)
  and expected_victims:=<n> (default 0 = unknown) make it go home early (Stage 7c).
- path_publisher: builds those two paths from TF (in `map` with slam:=true, so the SLAM
  estimate is compared with the ground truth; in `odom` without, for wheel odometry).
- teleop:=true: keyboard teleop in its own xterm (jar_bringup/teleop.launch.py).
- record:=true: records the run with `record_run` into ./bags/<date>_<run_name>/
  (relative to the directory the launch is started from).

Everything runs on simulated time.
"""
import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _is_true(value):
    return value.lower() in ("true", "1", "yes")


def _launch(context):
    arg = {name: LaunchConfiguration(name).perform(context) for name in (
        "world", "motion_profile", "motion_bias", "odom_drift", "odom_drift_seed", "gui", "teleop", "record", "run_name",
        "camera", "bags_dir", "rviz_config", "slam", "slam_type", "slam_toolbox_config", "nav", "rgbd_camera", "explore", "camera_rate", "controller", "perception", "mission",
        "time_limit", "expected_victims")}
    jar = get_package_share_directory("jar_bringup")
    sar = get_package_share_directory("sar_bringup")
    rviz_config = arg["rviz_config"]
    if not os.path.isabs(rviz_config):
        rviz_config = os.path.join(sar, "rviz", rviz_config)

    actions = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(jar, "launch", "sim.launch.py")),
            launch_arguments={
                "world": arg["world"],
                "motion_profile": arg["motion_profile"],
                "motion_bias": arg["motion_bias"],
                "odom_drift": arg["odom_drift"],
                "odom_drift_seed": arg["odom_drift_seed"],
                "rgbd_camera": arg["rgbd_camera"],
                "camera_rate": arg["camera_rate"],
                "gui": arg["gui"],
                "headless": "false" if _is_true(arg["gui"]) else "true",
                "rviz": "false",
                "use_sim_time": "true",
            }.items(),
        ),
        Node(
            package="sar_bringup",
            executable="path_publisher",
            output="screen",
            parameters=[{"use_sim_time": True,
                         "fixed_frame": "map" if _is_true(arg["slam"]) else "odom"}],
        ),
        # Delayed like jar_bringup's RViz so the robot description is already published.
        TimerAction(period=5.0, actions=[Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", rviz_config],
            parameters=[{"use_sim_time": True}],
            # The viewer stays on the GPU even when the server needs llvmpipe.
            additional_env={"LIBGL_ALWAYS_SOFTWARE": "0"},
            output="screen",
        )]),
    ]

    if _is_true(arg["slam"]) and arg["slam_type"] == "toolbox":
        # slam_toolbox: /map and TF map -> odom; no /slam/pose or /slam/keyframes (victims
        # then stay where they were placed in map).
        actions.append(Node(
            package="slam_toolbox", executable="async_slam_toolbox_node", name="slam_toolbox",
            output="screen", parameters=[arg["slam_toolbox_config"] or
                                         os.path.join(sar, "config", "slam_toolbox.yaml")]))
    elif _is_true(arg["slam"]) and arg["slam_type"] == "v2":
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory("slam_v2"), "launch", "slam.launch.py")),
            launch_arguments={"use_sim_time": "true"}.items(),
        ))

    if _is_true(arg["nav"]):
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(sar, "launch", "nav.launch.py")),
            launch_arguments={"controller": arg["controller"]}.items()))

    if _is_true(arg["mission"]):
        actions.append(Node(
            package="sar_mission",
            executable="mission_node",
            output="screen",
            parameters=[{"use_sim_time": True,
                         "mission.time_limit_s": float(arg["time_limit"]),
                         "mission.expected_victims": int(arg["expected_victims"])}],
        ))
    elif _is_true(arg["explore"]):
        actions.append(Node(
            package="sar_exploration",
            executable="explorer_node",
            output="screen",
            parameters=[{"use_sim_time": True}],
        ))

    if _is_true(arg["perception"]):
        actions.append(Node(
            package="sar_perception",
            executable="perception_node",
            output="screen",
            parameters=[{"use_sim_time": True}],
        ))

    if _is_true(arg["teleop"]):
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(jar, "launch", "teleop.launch.py")),
            launch_arguments={"own_window": "true", "use_sim_time": "true"}.items(),
        ))

    if _is_true(arg["record"]):
        world = os.path.basename(arg["world"]).removesuffix(".world")
        # The installed script itself, not `ros2 run`: record_run replaces its process with
        # `ros2 bag record`, so the launch's SIGINT reaches the recorder directly and it
        # writes the bag's metadata.yaml. Through `ros2 run` the signal did not get there in
        # time, the recorder was killed, and the bag was left without metadata.
        recorder = os.path.join(get_package_prefix("sar_bringup"), "lib", "sar_bringup",
                                "record_run")
        cmd = [recorder, "--name", arg["run_name"], "--world", world,
               "--motion-profile", arg["motion_profile"], "--bags-dir", arg["bags_dir"]]
        if _is_true(arg["motion_bias"]):
            cmd.append("--bias")
        if arg["odom_drift"] != "0":
            cmd += ["--odom-drift", arg["odom_drift"], "--odom-drift-seed", arg["odom_drift_seed"]]
        if _is_true(arg["camera"]):
            cmd.append("--camera")
        actions.append(ExecuteProcess(cmd=cmd, output="screen", sigterm_timeout="20"))

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value="maze_1_6x5.world",
                              description="World in yahboom_rosmaster_gazebo/worlds, or a path"),
        DeclareLaunchArgument("motion_profile", default_value="ideal",
                              description="Wheel contact physics: ideal or stress (slip)"),
        DeclareLaunchArgument("motion_bias", default_value="false",
                              description="Uncalibrated-motor drift model"),
        DeclareLaunchArgument("odom_drift", default_value="0",
                              description="Odometry error level 0-3, to test SLAM against"),
        DeclareLaunchArgument("odom_drift_seed", default_value="1",
                              description="Seed of the odometry error"),
        DeclareLaunchArgument("gui", default_value="true", description="Gazebo window"),
        DeclareLaunchArgument("teleop", default_value="false",
                              description="Keyboard teleop in its own xterm"),
        DeclareLaunchArgument("record", default_value="false",
                              description="Record the run into bags_dir"),
        DeclareLaunchArgument("run_name", default_value="stage0",
                              description="Name of the recorded run"),
        DeclareLaunchArgument("camera", default_value="false",
                              description="Also record the RGB-D camera (~8 MB/s)"),
        DeclareLaunchArgument("bags_dir", default_value="bags",
                              description="Where recordings go, relative to the launch cwd"),
        DeclareLaunchArgument("rviz_config", default_value="stage0.rviz",
                              description="RViz file in sar_bringup/rviz, or an absolute path"),
        DeclareLaunchArgument("slam", default_value="false",
                              description="Also start a SLAM (slam_type)"),
        DeclareLaunchArgument("slam_type", default_value="toolbox", choices=["toolbox", "v2"],
                              description="toolbox: slam_toolbox (config/slam_toolbox.yaml); "
                                          "v2: our new SLAM (slam_v2)"),
        DeclareLaunchArgument("slam_toolbox_config", default_value="",
                              description="slam_toolbox parameters file (default: "
                                          "config/slam_toolbox.yaml)"),
        DeclareLaunchArgument("rgbd_camera", default_value="true",
                              description="Simulate the RGB-D camera (false: LiDAR only)"),
        DeclareLaunchArgument("nav", default_value="false",
                              description="Also start Nav2 on our SLAM's map (needs slam)"),
        DeclareLaunchArgument("controller", default_value="nav2",
                              description="With nav: nav2 (RPP) or ours (sar_navigation)"),
        DeclareLaunchArgument("camera_rate", default_value="30",
                              description="RGB-D camera frames per second"),
        DeclareLaunchArgument("perception", default_value="false",
                              description="Also start the victim detector + tracker"),
        DeclareLaunchArgument("explore", default_value="false",
                              description="Also start the frontier explorer (needs nav)"),
        DeclareLaunchArgument("mission", default_value="false",
                              description="The mission instead of the explorer (needs nav, "
                                          "perception)"),
        DeclareLaunchArgument("time_limit", default_value="600",
                              description="Mission: s before it must be home (0 = none)"),
        DeclareLaunchArgument("expected_victims", default_value="0",
                              description="Mission: go home once this many victims are "
                                          "confirmed (0 = unknown)"),
        OpaqueFunction(function=_launch),
    ])
