#!/usr/bin/env bash
# Source only in a dedicated system-ROS process, never in Isaac Python.
JETMAX_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../../.." && pwd -P)"
if [ "$JETMAX_ROOT" != /home/sssxy/Projects/AstrEX_worktrees/jetmax-ros2-isaac ]; then
    echo 'Wrong JetMax checkout' >&2; return 2
fi
export JETMAX_ROOT
unset PYTHONHOME PYTHONPATH LD_LIBRARY_PATH AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH VIRTUAL_ENV
unset CONDA_PREFIX CONDA_DEFAULT_ENV CONDA_PROMPT_MODIFIER CONDA_SHLVL
export PATH="/usr/bin:/bin:$PATH"
source /opt/ros/jazzy/setup.bash
JETMAX_DEPS="$JETMAX_ROOT/runtime/mobile_manipulation_deps/root"
JETMAX_PREFIX="$JETMAX_DEPS/opt/ros/jazzy"
export AMENT_PREFIX_PATH="$JETMAX_PREFIX:${AMENT_PREFIX_PATH:-}"
export CMAKE_PREFIX_PATH="$JETMAX_PREFIX:${CMAKE_PREFIX_PATH:-}"
export LD_LIBRARY_PATH="$JETMAX_PREFIX/lib:$JETMAX_DEPS/usr/lib/x86_64-linux-gnu:$JETMAX_DEPS/usr/lib:${LD_LIBRARY_PATH:-}"
export PYTHONPATH="$JETMAX_ROOT/dev/jetmax/work/python:$JETMAX_PREFIX/lib/python3.12/site-packages:$JETMAX_PREFIX/local/lib/python3.12/dist-packages:${PYTHONPATH:-}"
export PATH="$JETMAX_PREFIX/bin:$PATH"
jetmax_domain=$(/usr/bin/python3 -B "$JETMAX_ROOT/dev/jetmax/work/ros2_ws/src/jetmax_sim_bridge/jetmax_sim_bridge/sim_backend.py") || return 2
if [[ -n ${JETMAX_SIM_BACKEND:-} && -n ${ROS_DOMAIN_ID:-} && $ROS_DOMAIN_ID != "$jetmax_domain" ]]; then
    echo "JetMax $JETMAX_SIM_BACKEND requires ROS domain $jetmax_domain" >&2
    return 2
fi
export ROS_DOMAIN_ID="$jetmax_domain" ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp PYTHONDONTWRITEBYTECODE=1
export ROS_LOG_DIR="${JETMAX_STATIC_RUN_DIR:-${JETMAX_OCCLUSION_RUN_DIR:-${JETMAX_VISUAL_GRASP_RUN:-$JETMAX_ROOT/dev/jetmax/evidence/s3}}}/ros_logs"
jetmax_install="${JETMAX_SIM_INSTALL-$JETMAX_ROOT/dev/jetmax/work/ros2_ws/install}"
if [ -n "$jetmax_install" ] && [ -f "$jetmax_install/local_setup.bash" ]; then
    source "$jetmax_install/local_setup.bash"
fi
