#!/usr/bin/env bash
# Existing CARLA interface remains the sole tick and vehicle-control writer.
set -eo pipefail
parking_nmpc_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$parking_nmpc_root"
source /opt/ros/humble/setup.bash
source "$HOME/autoware/install/setup.bash"
source ros2_ws/install/setup.bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
exec "$parking_nmpc_root/.venv/nmpc/bin/python" scripts/run_nmpc_parking.py "$@"
