#!/usr/bin/env bash
# Watch our SLAM in RViz on a recorded run: starts the node and RViz (stage3.rviz), plays
# the recording, and leaves RViz open at the end so the final map can be inspected. Closing
# RViz stops everything.
#
#   tools/slam/watch_replay.sh bags/<run> [rate]
#
# Inside the container, with the workspace sourced and a display (DISPLAY, XAUTHORITY).
# Nothing is recorded or scored: for numbers use tools/slam/replay_slam.sh.
set -o pipefail

RUN="${1:?usage: $0 bags/<run> [rate]}"
RATE="${2:-1}"
RUN="${RUN%/}"
[[ -f "$RUN/bag/metadata.yaml" ]] || { echo "no recording at $RUN/bag"; exit 1; }
if pgrep -x -r R,S,D slam_node >/dev/null; then
  echo "a mecanum_slam node is already running; stop it first (it would publish map->odom too)"
  exit 1
fi
RVIZ_CONFIG="$(ros2 pkg prefix sar_bringup)/share/sar_bringup/rviz/stage3.rviz"

LAUNCH_PID=""
RVIZ_PID=""
stop() {
  [[ -n "$LAUNCH_PID" ]] && kill -TERM "$LAUNCH_PID" 2>/dev/null
  [[ -n "$RVIZ_PID" ]] && kill -TERM "$RVIZ_PID" 2>/dev/null
  sleep 2
  pkill -KILL -x slam_node 2>/dev/null
  LAUNCH_PID=""; RVIZ_PID=""
}
trap stop EXIT

ros2 launch mecanum_slam slam.launch.py use_sim_time:=true &
LAUNCH_PID=$!
rviz2 -d "$RVIZ_CONFIG" --ros-args -p use_sim_time:=true > /dev/null 2>&1 &
RVIZ_PID=$!
sleep 5                                     # let the node and RViz start
echo "Replaying $RUN at rate $RATE ... (close RViz to stop)"
# No --clock: the recording already contains the simulator's /clock (see replay_slam.sh).
ros2 bag play "$RUN/bag" --rate "$RATE" > /dev/null 2>&1 &
PLAY_PID=$!
while kill -0 "$RVIZ_PID" 2>/dev/null && kill -0 "$PLAY_PID" 2>/dev/null; do sleep 1; done
if kill -0 "$RVIZ_PID" 2>/dev/null; then
  echo "Replay finished; RViz stays open with the final map. Close it to stop."
  wait "$RVIZ_PID"
fi
kill -INT "$PLAY_PID" 2>/dev/null
