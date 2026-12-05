#!/usr/bin/env bash
# Activate an installed or privately extracted Jazzy/Harmonic runtime for this process.
set -eo pipefail
jetmax_gz_scripts=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
jetmax_gz_local="$jetmax_gz_scripts/../generated/gazebo_harmonic"
if [[ -z ${JETMAX_GZ_PREFIX:-} && -d "$jetmax_gz_local/root" ]]; then
    export JETMAX_GZ_PREFIX="$jetmax_gz_local/root"
fi
source "$jetmax_gz_scripts/gazebo_harmonic_env.sh"
export PYTHONPATH="${JETMAX_GZ_NATIVE_DIR:-$jetmax_gz_local/python}:${PYTHONPATH:-}"
export GZ_PARTITION="${GZ_PARTITION:-jetmax_matrix_$$}"
exec "$@"
