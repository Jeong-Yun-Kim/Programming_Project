#!/usr/bin/env bash
# Start the project container (and optionally the CARLA server service).
#   docker/scripts/up.sh            project container only
#   docker/scripts/up.sh --carla    + CARLA 0.9.16 server (carla service)
#   CARLA_HOST_ROOT=~/carla docker/scripts/up.sh   host CARLA at /opt/carla
# Refuses when the host preflight fails (e.g. a native CARLA/Autoware run
# is alive: one simulator/control owner at a time). Never builds or pulls.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/compose_env.sh"

with_carla=0
for argument in "$@"; do
  case "${argument}" in
    --carla) with_carla=1 ;;
    -h|--help) sed -n '2,8p' "${BASH_SOURCE[0]}"; exit 0 ;;
    *) echo "unknown option ${argument}" >&2; exit 2 ;;
  esac
done
if [[ ${with_carla} == 1 && -n "${CARLA_HOST_ROOT:-}" ]]; then
  echo "choose either --carla (server service) or CARLA_HOST_ROOT (runner-owned server)" >&2
  exit 2
fi

if project_container_running; then
  echo "project container already running; use docker/scripts/exec.sh or down.sh" >&2
  exit 1
fi
python3 "${PROJECT_ROOT}/docker/scripts/check_host.py" --out "${DOCKER_EVIDENCE_DIR}" \
  || { echo "host preflight failed; nothing started" >&2; exit 1; }
docker image inspect "${PROJECT_IMAGE}" > /dev/null 2>&1 \
  || { echo "image ${PROJECT_IMAGE} absent: run docker/scripts/build_image.sh" >&2; exit 1; }

# Mount points for the container-private paths (created as the host user so
# Docker does not create root-owned directories in the checkout).
for private in .venv build/main_planner_overlay ros2_ws/build ros2_ws/install ros2_ws/log; do
  mkdir -p "${PROJECT_ROOT}/${private}"
done
prepare_xauth

services=(project)
[[ ${with_carla} == 1 ]] && services+=(carla)
profile_args=()
[[ ${with_carla} == 1 ]] && profile_args=(--profile carla)
project_compose "${profile_args[@]}" up --detach --no-build --pull never "${services[@]}"

for _ in $(seq 1 30); do
  project_container_running && break
  sleep 1
done
project_container_running || { project_compose logs --tail 50 project >&2; exit 1; }
"${PROJECT_ROOT}/docker/scripts/exec.sh" build
"${PROJECT_ROOT}/docker/scripts/exec.sh" check
