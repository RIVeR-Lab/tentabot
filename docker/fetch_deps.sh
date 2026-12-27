#!/bin/bash
# Fetch the pinned ROS packages and the Gazebo models used by worlds/validation.world.
# Usage: fetch_deps.sh <catkin src folder> <gazebo models folder>
set -euo pipefail
src=$1
models=$2

fetch() {  # <url> <commit> <target folder> <sub-folder>...
    local url=$1 commit=$2 target=$3
    shift 3
    git clone -q --filter=blob:none --no-checkout "$url" "$target"
    if [ $# -gt 0 ]; then
        git -C "$target" sparse-checkout init --cone
        git -C "$target" sparse-checkout set "$@"
    fi
    git -C "$target" checkout -q "$commit"
    rm -rf "$target/.git"
}

fetch https://github.com/RIVeR-Lab/openai_ros.git 560619d13d95146c5106a0e3e9ea2d883c9a3c32 "$src/openai_ros"
fetch https://github.com/RIVeR-Lab/pedsim_ros.git c46e706478275a4749a5b94413c082ed72a129a7 "$src/pedsim_ros"
fetch https://github.com/RIVeR-Lab/turtlebot3.git 4540430e6184f0eed7110e8a89a0bf7d1cd5e6d8 "$src/turtlebot3" \
    turtlebot3_description
fetch https://github.com/RIVeR-Lab/LMS1xx.git dfd0c448441b62ab80b701c71dec18a80ae8c924 "$src/LMS1xx"
fetch https://github.com/RIVeR-Lab/rotors_simulator.git 15a6480397ad53b1d6c9f30c6776bb9666ab0ec3 \
    "$src/rotors_simulator" rotors_control
fetch https://github.com/ethz-asl/mav_comm.git 56122218eb1ec34deaa641598ebacf24e26c349b "$src/mav_comm" mav_msgs
fetch https://github.com/ethz-asl/forest_gen.git 4ca3e45cd4fe8f5d8ac9fd13daafec67c0d0417d "$src/forest_gen"
fetch https://github.com/catkin/catkin_simple.git 0e62848b12da76c8cc58a1add42b4f894d1ac21e "$src/catkin_simple"

# Without these meshes the obstacles of maps M4 and M5 would be missing from the simulation
fetch https://github.com/osrf/gazebo_models.git 8163eb4b5e7e21985c6591d1c0bfb56468c0093f "$models" \
    brick_box_3x1x3 cafe_table fire_hydrant lamp_post mailbox postbox table_marble
