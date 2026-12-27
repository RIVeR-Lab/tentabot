#!/bin/bash
# Test the released policies and planners in headless Gazebo and compare with Fig. 7 of the paper.
# Variables: METHODS, MAPS, EPISODES, OUT_DIR, RUN_LIMIT (seconds per method and map); for tests of the timing
# and of the failure rule: STEP_SLEEP, GAZEBO_RATE, COLLISION_RANGE (see tentabot_headless.launch).
set -o pipefail
METHODS=${METHODS:-Tentabot_1DCNN_FC}
MAPS=${MAPS:-M1}
EPISODES=${EPISODES:-3}
STEP_SLEEP=${STEP_SLEEP:-0.15}
RUN_LIMIT=${RUN_LIMIT:-3600}
GAZEBO_RATE=${GAZEBO_RATE:-1000}
COLLISION_RANGE=${COLLISION_RANGE:-0.25}
OUT_DIR=${OUT_DIR:-$(mktemp -d)}

# shellcheck disable=SC1091
source /catkin_ws/devel/setup.bash
pkg=$(rospack find tentabot)
ROS_LOG_DIR=$(mktemp -d)
export ROS_LOG_DIR
Xvfb :99 -screen 0 640x480x24 -nolisten tcp > "$ROS_LOG_DIR/xvfb.log" 2>&1 &
xvfb=$!
export DISPLAY=:99

# Start (x y yaw) and goal (x y) of get_init_pose and get_goal_location in openai_ros
declare -A TASK=(
    [M1]="validation_overtaking -0.25 0 0 5.5 0"
    [M2]="validation_passing 0 -4 0 5.5 -4"
    [M3]="validation_crossing -4 0 3.1415 -9.5 0"
    [M4]="museum_static 8 5 -0.785 14 -5"
    [M5]="museum_static_and_dynamic 17 5 -0.785 24 -6"
)

for map in $MAPS; do
    read -r world x y yaw gx gy <<< "${TASK[$map]}"
    for method in $METHODS; do
        out=$OUT_DIR/$map/$method
        if [ -e "$out/done" ]; then continue; fi
        rm -rf "$out" && mkdir -p "$out"
        model=
        if [ -d "$pkg/dataset/benchmark/2022_IROS/training_data/IROS22_$method" ]; then
            zip=$(ls "$pkg/dataset/benchmark/2022_IROS/training_data/IROS22_$method"/*/trained_model.zip)
            model=$(realpath --relative-to="$pkg" "$(dirname "$zip")")/
        fi
        echo "[demo] $map $method: $EPISODES episodes"
        timeout -s INT -k 30 "$RUN_LIMIT" roslaunch "$pkg/docker/demo/tentabot_headless.launch" \
            method:="$method" env_world:="$world" episodes:="$EPISODES" \
            out_dir:="$out/" out_rel:="$(realpath --relative-to="$pkg" "$out")/" model_path:="$model" \
            step_sleep:="$STEP_SLEEP" gazebo_rate:="$GAZEBO_RATE" collision_range:="$COLLISION_RANGE" \
            x:="$x" y:="$y" yaw:="$yaw" goal_x:="$gx" goal_y:="$gy" \
            > "$out/console.log" 2>&1
        python3 "$pkg/docker/demo/evaluate.py" --one "$out" && touch "$out/done"
    done
done
kill "$xvfb"
python3 "$pkg/docker/demo/evaluate.py" "$OUT_DIR"
