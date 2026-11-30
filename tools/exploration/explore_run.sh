#!/usr/bin/env bash
# tools/exploration/explore_run.sh <world> <run_name>: recorded exploration run (Stage 5),
# live /map saved with save_map.py, clean stop. Run inside the container, e.g.
#   docker exec robot_mecanum_sim tools/exploration/explore_run.sh maze_1_6x5.world maze1_explore
# Extra arguments go to the launch, e.g. rgbd_camera:=true camera_rate:=10 camera:=true
# (camera off unless rgbd_camera is given).
# Job control: otherwise bash starts the background launch with SIGINT ignored.
set -m
cd /home/alumno/robot_mecanum && source install/setup.bash && export XAUTHORITY=/tmp/.xauth_host
# Live processes only: the container keeps dead "zombie" entries named slam_node.
if pgrep -r R,S,D -x "slam_node|explorer_node" >/dev/null || pgrep -r R,S,D -f "^ign gazebo" >/dev/null; then
  echo "a simulator / SLAM / explorer is already running: stop it first"; exit 1; fi
LOG=build/explore_$2.log
EXTRA="${@:3}"
[[ "$EXTRA" == *rgbd_camera:=* ]] || EXTRA="$EXTRA rgbd_camera:=false"
# RViz: with the camera on, stage6.rviz (adds the camera image), else stage5.rviz.
if [[ "$EXTRA" != *rviz_config:=* ]]; then
  if [[ "$EXTRA" == *rgbd_camera:=true* ]]; then EXTRA="$EXTRA rviz_config:=stage6.rviz"
  else EXTRA="$EXTRA rviz_config:=stage5.rviz"; fi
fi
ros2 launch sar_bringup stage0.launch.py world:=$1 gui:=false slam:=true nav:=true explore:=true \
  record:=true run_name:=$2 $EXTRA > $LOG 2>&1 &
LAUNCH=$!
end=$((SECONDS+1500))
until grep -q "Back at the start\|Could not get back" $LOG || [ $SECONDS -ge $end ]; do
  sleep 5
  # The simulator sometimes fails to start under load: the wheel controller never comes up,
  # so there is no odometry and nothing moves. Stop instead of waiting 25 minutes.
  if grep -q "Could not contact service /controller_manager" $LOG; then
    echo "simulator start-up failed (controller manager not reachable): stopping"
    kill -INT $LAUNCH; wait $LAUNCH; exit 2
  fi
done
RUN=$(ls -td bags/*_$2 | head -1)
python3 tools/exploration/save_map.py $RUN/live_map.npz
# With perception:=true, the victims the robot reports (latched /sar/victims).
[[ "$EXTRA" == *perception:=true* ]] && python3 tools/perception/save_victims.py $RUN/victims_live.json
kill -INT $LAUNCH; wait $LAUNCH
cp $LOG $RUN/launch.log
grep "\[explorer\]" $LOG | sed 's/.*\[explorer\]: //' | grep -v "^Goal (\|seen; next"
ls $RUN $RUN/bag
