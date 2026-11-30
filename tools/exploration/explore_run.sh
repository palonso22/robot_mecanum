#!/usr/bin/env bash
# tools/exploration/explore_run.sh <world> <run_name>: recorded exploration run (Stage 5),
# live /map saved with save_map.py, clean stop. Run inside the container, e.g.
#   docker exec robot_mecanum_sim tools/exploration/explore_run.sh maze_1_6x5.world maze1_explore
# Job control: otherwise bash starts the background launch with SIGINT ignored.
set -m
cd /home/alumno/robot_mecanum && source install/setup.bash && export XAUTHORITY=/tmp/.xauth_host
# Live processes only: the container keeps dead "zombie" entries named slam_node.
if pgrep -r R,S,D -x "slam_node|explorer_node" >/dev/null || pgrep -r R,S,D -f "^ign gazebo" >/dev/null; then
  echo "a simulator / SLAM / explorer is already running: stop it first"; exit 1; fi
LOG=build/explore_$2.log
ros2 launch sar_bringup stage0.launch.py world:=$1 gui:=false slam:=true nav:=true explore:=true \
  rgbd_camera:=false rviz_config:=stage5.rviz record:=true run_name:=$2 > $LOG 2>&1 &
LAUNCH=$!
end=$((SECONDS+1500))
until grep -q "Back at the start\|Could not get back" $LOG || [ $SECONDS -ge $end ]; do sleep 5; done
RUN=$(ls -td bags/*_$2 | head -1)
python3 tools/exploration/save_map.py $RUN/live_map.npz
kill -INT $LAUNCH; wait $LAUNCH
cp $LOG $RUN/launch.log
grep "\[explorer\]" $LOG | sed 's/.*\[explorer\]: //' | grep -v "^Goal (\|seen; next"
ls $RUN $RUN/bag
