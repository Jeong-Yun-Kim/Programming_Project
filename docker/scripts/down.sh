#!/usr/bin/env bash
# Stop the containers without killing a live run.
#   docker/scripts/down.sh            refuse if project processes are active
#   docker/scripts/down.sh --force    SIGINT them, wait (<=150 s), then stop
#   docker/scripts/down.sh --volumes  also delete the ros2_ws build volumes
# Never touches host processes, the host checkout's build dirs or evidence.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/compose_env.sh"

force=0
remove_volumes=()
for argument in "$@"; do
  case "${argument}" in
    --force) force=1 ;;
    --volumes) remove_volumes=(--volumes) ;;
    -h|--help) sed -n '2,6p' "${BASH_SOURCE[0]}"; exit 0 ;;
    *) echo "unknown option ${argument}" >&2; exit 2 ;;
  esac
done
[[ -f "${XAUTH_FILE}" ]] || prepare_xauth

if project_container_running; then
  active=$("${PROJECT_ROOT}/docker/scripts/exec.sh" active)
  if [[ -n "${active}" ]]; then
    echo "active project processes in the container:" >&2
    echo "${active}" >&2
    if [[ ${force} == 0 ]]; then
      echo "stop the run first (Ctrl-C in its terminal) or use --force" >&2
      exit 1
    fi
    "${PROJECT_ROOT}/docker/scripts/exec.sh" interrupt
    for _ in $(seq 1 150); do
      [[ -z "$("${PROJECT_ROOT}/docker/scripts/exec.sh" active)" ]] && break
      sleep 1
    done
    remaining=$("${PROJECT_ROOT}/docker/scripts/exec.sh" active)
    [[ -z "${remaining}" ]] || { echo "still running after SIGINT:" >&2; echo "${remaining}" >&2; }
  fi
fi
project_compose --profile carla stop --timeout 120
project_compose --profile carla down "${remove_volumes[@]}"
