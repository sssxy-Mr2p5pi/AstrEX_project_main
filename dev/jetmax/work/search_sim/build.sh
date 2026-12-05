#!/usr/bin/env bash
set -eo pipefail
sim_dir="$(cd "$(dirname "$0")" && pwd -P)"
source "$sim_dir/../scripts/ros_env.sh"
build_root="$sim_dir/.cache/colcon"
mkdir -p "$build_root"
cd "$build_root"
exec colcon --log-base log build --base-paths "$sim_dir/interfaces" "$sim_dir/../ros2_ws/src/jetmax_sim_bridge" --build-base build --install-base install --event-handlers console_cohesion+
