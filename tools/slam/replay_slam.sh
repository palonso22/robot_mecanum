#!/usr/bin/env bash
# Replay a recorded run through ROS with our SLAM node, record what it publishes, score it.
#
#   tools/slam/replay_slam.sh bags/<run> [rate] [output folder, default <run>/slam_replay]
#
# 1. starts `ros2 launch mecanum_slam slam.launch.py use_sim_time:=true`;
# 2. records /tf, /tf_static, /slam/pose and /ground_truth/odom into <run>/slam_replay/bag;
# 3. plays the recording with `ros2 bag play`, including its recorded /clock (rate: playback
#    speed, default 1);
# 4. stops everything and runs tools/eval/ate.py on the estimate map -> base_footprint.
#
# Needs ROS 2 and the workspace sourced (inside the container). Unlike the offline runner,
# this goes through TF, timestamps and QoS exactly as on the live robot.
set -o pipefail

RUN="${1:?usage: $0 bags/<run> [rate]}"
RATE="${2:-1}"
RUN="${RUN%/}"
OUT="${3:-$RUN/slam_replay}"
HERE="$(cd "$(dirname "$0")" && pwd)"
[[ -f "$RUN/bag/metadata.yaml" ]] || { echo "no recording at $RUN/bag"; exit 1; }
[[ -e "$OUT" ]] && { echo "$OUT already exists; remove it to replay again"; exit 1; }
mkdir -p "$OUT"
cp "$RUN/run.yaml" "$OUT/run.yaml" 2>/dev/null
echo "notes: 'replay of $RUN through mecanum_slam slam_node at rate $RATE'" >> "$OUT/run.yaml"

# Background jobs of a non-interactive script ignore SIGINT, and `ros2 launch` keeps that, so
# Ctrl+C-style stops don't reach the node: it kept running into the next replay (two SLAM
# nodes publishing map->odom at once). The recorder gets SIGINT (it handles it and closes the
# bag cleanly), the launch gets SIGTERM; anything still alive after 10 s is killed, and the
# script checks that no SLAM node is left (only live processes count: dead "zombie" entries
# of earlier nodes stay listed in the container, which has no init to clean them up).
LAUNCH_PID=""
RECORD_PID=""
stop() {
  [[ -n "$RECORD_PID" ]] && kill -INT "$RECORD_PID" 2>/dev/null
  [[ -n "$LAUNCH_PID" ]] && kill -TERM "$LAUNCH_PID" 2>/dev/null
  for _ in $(seq 1 20); do
    node_alive=0; recorder_alive=0
    pgrep -x -r R,S,D slam_node >/dev/null && node_alive=1
    [[ -n "$RECORD_PID" ]] && kill -0 "$RECORD_PID" 2>/dev/null && recorder_alive=1
    [[ $node_alive == 0 && $recorder_alive == 0 ]] && break
    sleep 0.5
  done
  [[ -n "$RECORD_PID" ]] && kill -KILL "$RECORD_PID" 2>/dev/null
  [[ -n "$LAUNCH_PID" ]] && kill -KILL "$LAUNCH_PID" 2>/dev/null
  pkill -KILL -x slam_node 2>/dev/null
  LAUNCH_PID=""; RECORD_PID=""
}
trap stop EXIT

if pgrep -x -r R,S,D slam_node >/dev/null; then
  echo "a mecanum_slam node is already running; stop it first (it would publish map->odom too)"
  exit 1
fi
ros2 launch mecanum_slam slam.launch.py use_sim_time:=true > "$OUT/slam_node.log" 2>&1 &
LAUNCH_PID=$!
ros2 bag record --output "$OUT/bag" /tf /tf_static /slam/pose /ground_truth/odom \
  > "$OUT/record.log" 2>&1 &
RECORD_PID=$!
sleep 4                                     # let the node and the recorder subscribe
echo "Replaying $RUN at rate $RATE ..."
# No --clock: the recording already contains the simulator's /clock (sim time), which is what
# every timestamp in it refers to. --clock would add a second clock based on the recording's
# wall-clock receive times, the node's time would jump between the two, and TF would drop its
# history on every backward jump.
ros2 bag play "$RUN/bag" --rate "$RATE" > "$OUT/play.log" 2>&1
sleep 3                                     # last messages
stop
if pgrep -x -r R,S,D slam_node >/dev/null; then
  echo "ERROR: a mecanum_slam node is still running after the replay"; exit 1
fi
grep -E "fallbacks|dropping scan|Traceback|ERROR" "$OUT/slam_node.log" | tail -3
python3 "$HERE/../eval/ate.py" "$OUT" --estimate-tf map:base_footprint --plot "$OUT/ate.png" \
  2>&1 | grep -v rosbag2_storage
