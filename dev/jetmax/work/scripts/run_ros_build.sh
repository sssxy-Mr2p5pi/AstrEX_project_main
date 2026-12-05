#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/ros_env.sh"
cd "$JETMAX_ROOT/dev/jetmax/work/ros2_ws"
[ "$PWD" = /home/sssxy/Projects/AstrEX_worktrees/jetmax-ros2-isaac/dev/jetmax/work/ros2_ws ]
colcon build --packages-select jetmax_sim_bridge --symlink-install
python3 "$JETMAX_ROOT/dev/jetmax/work/scripts/ros_prepare.py"
