#!/usr/bin/env bash
# Stage 8: generate mazes, run the mission live in each, score every run into one CSV.
# Run inside the container, in the foreground of a background tool call:
#   docker exec robot_mecanum_sim tools/eval/stage8_batch.sh <tag> <seeds> [odometry...]
# e.g. tools/eval/stage8_batch.sh baseline "1 2 3" ideal stress
#   <tag>       label for this parameter set (CSV column `tag`, run names)
#   <seeds>     maze seeds (tools/worlds/make_maze.py; the maze is made if it doesn't exist)
#   odometry    ideal (default) and/or stress (motion_profile:=stress motion_bias:=true),
#               drift1 / drift2 / drift3 (ideal wheels, odom_drift:=1-3: a worse odometry)
# Extra launch arguments for every run (a parameter set): STAGE8_ARGS="..." in the environment,
# e.g. STAGE8_ARGS="slam_toolbox_config:=<file>" for other slam_toolbox parameters.
# Results: build/stage8/<tag>.csv; worlds: worlds/generated/maze_gen_<seed>.*
cd /home/alumno/robot_mecanum && source install/setup.bash
set -u                     # after sourcing: setup.bash reads unset variables
TAG=$1; SEEDS=$2; shift 2
PROFILES="${*:-ideal}"
CSV=build/stage8/$TAG.csv
mkdir -p build/stage8 worlds/generated
for SEED in $SEEDS; do
  W=$PWD/worlds/generated/maze_gen_$SEED
  [[ -f $W.world ]] || python3 tools/worlds/make_maze.py --seed "$SEED" --out-dir worlds/generated
  for P in $PROFILES; do
    case $P in
      ideal) ODO="" ;;
      stress) ODO="motion_profile:=stress motion_bias:=true" ;;
      drift[123]) ODO="odom_drift:=${P#drift}" ;;
      *) echo "unknown odometry $P"; exit 1 ;;
    esac
    NAME=s8_${TAG}_${SEED}_$P
    # A run records ~1.3 GB (camera images): stop before the disk fills up mid-run.
    FREE=$(df -Pm bags | awk 'NR==2 {print $4}')
    if (( FREE < 3000 )); then echo "only $FREE MB free on disk: stopping before $NAME"; exit 2; fi
    echo "== $NAME ($(date +%H:%M))"
    tools/exploration/explore_run.sh "$W.world" "$NAME" rgbd_camera:=true camera_rate:=10 \
      camera:=true controller:=ours perception:=true mission:=true $ODO ${STAGE8_ARGS:-} \
      > "build/explore_$NAME.out" 2>&1
    R=$(ls -td bags/*_"$NAME" 2>/dev/null | head -1)
    if [[ -z "$R" || ! -f "$R/victims_live.json" ]]; then
      echo "   no recording for $NAME: skipped"; continue; fi
    python3 tools/eval/score_run.py "$R" --world "$W.world" --reference "$W.yaml" \
      --log "build/explore_$NAME.log" --csv "$CSV" --tag "$TAG" 2>/dev/null \
      | grep -E "^ +(found|false_distractor|false_nothing|collisions|lost_s|score|failed):" | tr -s ' ' | tr '\n' ' '
    echo
  done
done
echo "results: $CSV"
