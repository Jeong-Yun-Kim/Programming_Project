#!/usr/bin/env bash
# Separate observer process; never starts or alters the Stock/parking lifecycle.
set -eo pipefail
nmpc_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$nmpc_root"
source /opt/ros/humble/setup.bash
source "$HOME/autoware/install/setup.bash"
source ros2_ws/install/setup.bash
# Bound BLAS resource use only in this observer, before NumPy/CasADi import.
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
exec "$nmpc_root/.venv/nmpc/bin/python" -m project_support.nmpc_shadow_node "$@"
