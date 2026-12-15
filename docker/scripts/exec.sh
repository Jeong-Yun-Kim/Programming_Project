#!/usr/bin/env bash
# Run a command in the running project container as the mapped host user.
#   docker/scripts/exec.sh build            colcon build project_support
#   docker/scripts/exec.sh check            container self check (evidence)
#   docker/scripts/exec.sh shell            interactive shell, env sourced
#   docker/scripts/exec.sh run <cmd...>     e.g. run bash scripts/run_full_mission_main.sh stack
#   docker/scripts/exec.sh active           list project processes
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/compose_env.sh"
project_container_running || { echo "project container is not running (docker/scripts/up.sh)" >&2; exit 1; }
tty_args=(-T)
[[ -t 0 && -t 1 ]] && tty_args=()
exec docker compose "${project_compose_files[@]}" exec "${tty_args[@]}" --user aw project \
  /opt/project/docker/scripts/in_container.sh "$@"
