#!/usr/bin/env bash
# tools/perception/views_run.sh <world> <run_name> [launch args]: Stage 6a test data. Starts
# the simulator with the camera (10 Hz), SLAM, Nav2's planner + our navigator, records the
# run with the camera (record:=true camera:=true), drives to every box's viewpoints with
# view_boxes.py, saves the live map and stops cleanly. Run inside the container, e.g.
#   docker exec robot_mecanum_sim tools/perception/views_run.sh maze_1_6x5_victimas.world maze1v_views
# Job control: otherwise bash starts the background launch with SIGINT ignored.
set -m
cd /home/alumno/robot_mecanum && source install/setup.bash && export XAUTHORITY=/tmp/.xauth_host
# Live processes only: the container keeps dead "zombie" entries named slam_node.
if pgrep -r R,S,D -x "slam_node|explorer_node" >/dev/null || pgrep -r R,S,D -f "^ign gazebo" >/dev/null; then
  echo "a simulator / SLAM / explorer is already running: stop it first"; exit 1; fi
LOG=build/views_$2.log
ros2 launch sar_bringup stage0.launch.py world:=$1 gui:=false slam:=true nav:=true \
  controller:=ours rgbd_camera:=true camera_rate:=10 camera:=true rviz_config:=stage6.rviz \
  record:=true run_name:=$2 "${@:3}" > $LOG 2>&1 &
LAUNCH=$!
WORLD=$(ros2 pkg prefix yahboom_rosmaster_gazebo)/share/yahboom_rosmaster_gazebo/worlds/$1
python3 tools/perception/view_boxes.py $WORLD 2>&1 | grep -v "^\[INFO\]" | tee build/views_$2.txt
RUN=$(ls -td bags/*_$2 | head -1)
python3 tools/exploration/save_map.py $RUN/live_map.npz
kill -INT $LAUNCH; wait $LAUNCH
cp $LOG $RUN/launch.log; cp build/views_$2.txt $RUN/views.txt
ls $RUN $RUN/bag
