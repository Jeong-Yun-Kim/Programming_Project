#!/usr/bin/env bash
# Context policy validation on the existing Common NMPC ownership chain.
set -eo pipefail
context_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$context_root"
source /opt/ros/humble/setup.bash
source "$HOME/autoware/install/setup.bash"
source ros2_ws/install/setup.bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
exec "$context_root/.venv/nmpc/bin/python" scripts/run_context_adaptive_nmpc.py "$@"
