#!/usr/bin/env bash
# Replay a recorded run through slam_toolbox, record what it publishes, score it (Stage 4/8:
# compare it with our SLAM on identical data, tune its parameters offline).
#
#   tools/slam/replay_toolbox.sh bags/<run> <params.yaml> <output folder> [rate]
#
# 1. starts slam_toolbox (async) with <params.yaml>, use_sim_time;
# 2. relays the recorded /tf without its map -> odom (the recording's own SLAM:
#    tools/slam/tf_without_map.py), so slam_toolbox sees only odometry and the laser mount;
# 3. records /tf, /tf_static and /ground_truth/odom into <output>/bag;
# 4. plays /scan, /tf (as /tf_recorded), /tf_static, /clock and /ground_truth/odom from the
#    recording (rate: playback speed, default 2);
# 5. stops everything and runs tools/eval/ate.py on map -> base_footprint (<output>/ate.json).
#
# Run inside the container, never while a simulator or another SLAM is running.
set -o pipefail
RUN="${1:?usage: $0 bags/<run> <params.yaml> <output> [rate]}"
PARAMS="${2:?params file}"
OUT="${3:?output folder}"
RATE="${4:-2}"
RUN="${RUN%/}"
HERE="$(cd "$(dirname "$0")" && pwd)"
[[ -f "$RUN/bag/metadata.yaml" ]] || { echo "no recording at $RUN/bag"; exit 1; }
[[ -e "$OUT" ]] && { echo "$OUT already exists; remove it to replay again"; exit 1; }
if pgrep -r R,S,D -x "slam_node|async_slam_tool" >/dev/null || pgrep -r R,S,D -f "^ign gazebo" >/dev/null; then
  echo "a simulator or SLAM is already running: stop it first"; exit 1; fi
mkdir -p "$OUT"
cp "$RUN/run.yaml" "$OUT/run.yaml" 2>/dev/null
echo "notes: 'replay of $RUN through slam_toolbox ($PARAMS) at rate $RATE'" >> "$OUT/run.yaml"

PIDS=()
stop() {
  for p in "${PIDS[@]}"; do kill -INT "$p" 2>/dev/null; done
  for _ in $(seq 1 20); do
    alive=0; for p in "${PIDS[@]}"; do kill -0 "$p" 2>/dev/null && alive=1; done
    [[ $alive == 0 ]] && break; sleep 0.5
  done
  for p in "${PIDS[@]}"; do kill -KILL "$p" 2>/dev/null; done
  pkill -KILL -x async_slam_tool 2>/dev/null
  pkill -KILL -f tf_without_map.py 2>/dev/null
  PIDS=()
}
trap stop EXIT

ros2 run slam_toolbox async_slam_toolbox_node --ros-args --params-file "$PARAMS" \
  -p use_sim_time:=true > "$OUT/slam_toolbox.log" 2>&1 &
PIDS+=($!)
python3 "$HERE/tf_without_map.py" --ros-args -p use_sim_time:=true > "$OUT/relay.log" 2>&1 &
PIDS+=($!)
ros2 bag record --output "$OUT/bag" /tf /tf_static /ground_truth/odom > "$OUT/record.log" 2>&1 &
PIDS+=($!)
sleep 4                                     # let the nodes and the recorder subscribe
# No --clock: the recording has the simulator's /clock (see replay_slam.sh).
ros2 bag play "$RUN/bag" --rate "$RATE" --topics /scan /tf /tf_static /clock /ground_truth/odom \
  --remap /tf:=/tf_recorded > "$OUT/play.log" 2>&1
sleep 3
stop
python3 "$HERE/../eval/ate.py" "$OUT" --estimate-tf map:base_footprint --plot "$OUT/ate.png" \
  --json "$OUT/ate.json" 2>&1 | grep -v rosbag2_storage
