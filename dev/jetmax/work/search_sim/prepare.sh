#!/usr/bin/env bash
# Prepare the project-local Python environments, simulation assets and Jazzy overlay.
set -eo pipefail
sim_dir="$(cd "$(dirname "$0")" && pwd -P)"
repo="$(git -C "$sim_dir" rev-parse --show-toplevel)"
git -C "$repo" submodule update --init -- apps/adapters/astrbot/A.E.B
source "$repo/config/isaac_baseline.env"
sim_python="${JETMAX_YOLO_PYTHON:-$ASTREX_CONDA_ROOT/envs/$ASTREX_ISAAC_CONDA_ENV/bin/python}"
site="$("$sim_python" -c 'import sysconfig; print(sysconfig.get_paths()["purelib"])')"
kit="$site/isaacsim/kit"
usd=("$site"/isaacsim/extscache/omni.usd.libs-*)
cache="$sim_dir/.cache"
mkdir -p "$cache"
PYTHONPATH="${usd[0]}" LD_LIBRARY_PATH="${usd[0]}/bin:$kit:$kit/kernel/plugins" \
    "$sim_python" -B "$sim_dir/prepare_assets.py" "$@"
/usr/bin/python3 -m venv --system-site-packages "$cache/ex"
"$cache/ex/bin/python" -m pip install 'pyzmq==27.2.0' 'websockets==15.0.1'
/usr/bin/python3 -m venv --system-site-packages "$cache/mujoco"
"$cache/mujoco/bin/python" -m pip install 'mujoco==3.8.0'
"$sim_python" -m pip install --no-deps --target "$cache/yolo" 'ultralytics==8.3.228' \
    'ultralytics-thop==2.2.5' 'polars==1.44.2' 'polars-runtime-32==1.44.2'
bash "$sim_dir/build.sh"

