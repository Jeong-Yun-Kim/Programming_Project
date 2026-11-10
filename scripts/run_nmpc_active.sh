#!/usr/bin/env bash
# Explicit, reversible actual-road-control validation. Existing stack owns CARLA.
set -eo pipefail
nmpc_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$nmpc_root"
source /opt/ros/humble/setup.bash
source "$HOME/autoware/install/setup.bash"
source ros2_ws/install/setup.bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
exec "$nmpc_root/.venv/nmpc/bin/python" scripts/run_nmpc_active.py "$@"
