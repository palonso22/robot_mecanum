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
if pgrep -r R,S,D -x "slam_node|async_slam_tool|explorer_node" >/dev/null || pgrep -r R,S,D -f "^ign gazebo" >/dev/null; then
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
# Stop the launch: Ctrl-C (clean: the bag gets its metadata), then, if it hasn't stopped in
# 30 s, SIGTERM and SIGKILL to its whole process group. Ctrl-C alone isn't enough when this
# script was itself started in the background of a non-interactive shell (`bash -c '... &'`):
# the launch then inherits SIGINT ignored, and nothing can undo that, so it kept running
# (and recording, 3.7 GB) after a run had finished.
stop_launch() {
  kill -INT $LAUNCH 2>/dev/null
  for _ in $(seq 30); do kill -0 $LAUNCH 2>/dev/null || break; sleep 1; done
  if kill -0 $LAUNCH 2>/dev/null; then
    echo "launch ignored Ctrl-C: SIGTERM to its process group"
    kill -TERM -$LAUNCH 2>/dev/null; sleep 10; kill -KILL -$LAUNCH 2>/dev/null
  fi
  wait $LAUNCH 2>/dev/null
}
end=$((SECONDS+1500))
# "Could not get back to the start:" is the final failure; the mission's retries log
# "Could not get back to the start; trying again" and the run goes on.
until grep -q "Back at the start\|Could not get back to the start:" $LOG || [ $SECONDS -ge $end ]; do
  sleep 5
  # The simulator sometimes fails to start under load: the wheel controller never comes up,
  # so there is no odometry and nothing moves. Stop instead of waiting 25 minutes.
  if grep -q "Could not contact service /controller_manager" $LOG; then
    echo "simulator start-up failed (controller manager not reachable): stopping"
    stop_launch; exit 2
  fi
done
RUN=$(ls -td bags/*_$2 | head -1)
python3 tools/exploration/save_map.py $RUN/live_map.npz
# With perception:=true, the victims the robot reports (latched /sar/victims).
[[ "$EXTRA" == *perception:=true* ]] && python3 tools/perception/save_victims.py $RUN/victims_live.json
stop_launch
cp $LOG $RUN/launch.log
grep "\[explorer\]\|\[mission\]" $LOG | sed 's/.*\[\(explorer\|mission\)\]: //' | grep -v "^Goal (\|seen; next"
ls $RUN $RUN/bag
