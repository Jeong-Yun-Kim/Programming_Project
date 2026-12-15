#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
case "${1:-}" in
  prepare|reset)
    source scripts/midterm_demo_env.sh
    ulimit -c 0
    export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
    ;;
esac
exec .venv/nmpc/bin/python scripts/final_demo.py "$@"
