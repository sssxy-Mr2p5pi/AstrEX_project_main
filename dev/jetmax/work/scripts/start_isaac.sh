#!/usr/bin/env bash
set -euo pipefail
jetmax_work="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
jetmax_checkout="$(cd -- "$jetmax_work/../../.." && pwd -P)"
if [[ "$jetmax_checkout" != /home/sssxy/Projects/AstrEX_worktrees/jetmax-ros2-isaac ]]; then
    echo "Unexpected JetMax checkout: $jetmax_checkout" >&2
    exit 2
fi
source "$jetmax_checkout/scripts/lib/isaac_common.sh"
export ASTREX_ISAAC_OUTPUT_ROOT="$jetmax_checkout/dev/jetmax/evidence"
export ROS_DOMAIN_ID=71 ROS_DISTRO=jazzy RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
if [[ -n ${JETMAX_SIM_DDS_PROFILE:-} ]]; then
    export FASTRTPS_DEFAULT_PROFILES_FILE="$JETMAX_SIM_DDS_PROFILE"
    export FASTDDS_DEFAULT_PROFILES_FILE="$JETMAX_SIM_DDS_PROFILE"
fi
jetmax_sim_site="$ASTREX_CONDA_ROOT/envs/$ASTREX_ISAAC_CONDA_ENV/lib/python3.11/site-packages/isaacsim"
export LD_LIBRARY_PATH="$jetmax_sim_site/exts/isaacsim.ros2.bridge/jazzy/lib"
export PYTHONDONTWRITEBYTECODE=1
exec python -B "$jetmax_work/scripts/run_isaac.py" "$@"

