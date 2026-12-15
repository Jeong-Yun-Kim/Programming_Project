# shellcheck shell=bash
# Sourced by docker/scripts/*.sh on the host. Exports the compose variables
# for this checkout and defines `project_compose`. Starts nothing.
docker_scripts_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)
PROJECT_ROOT=$(cd "${docker_scripts_dir}/../.." && pwd -P)
export PROJECT_ROOT
export HOST_UID=${HOST_UID:-$(id -u)}
export HOST_GID=${HOST_GID:-$(id -g)}
export AUTOWARE_MAP_DIR=${AUTOWARE_MAP_DIR:-${HOME}/autoware_data/maps}
export PROJECT_IMAGE=${PROJECT_IMAGE:-programming-project/nmpc:local}
export PROJECT_TARGET=${PROJECT_TARGET:-project}
export AUTOWARE_DEVEL_IMAGE=${AUTOWARE_DEVEL_IMAGE:-ghcr.io/autowarefoundation/autoware:universe-devel-humble-1.9.0@sha256:a852d894c44f5c8193aa3c345b4cfe38b501febe27e293b36c5906b1eb207bd4}
export CARLA_IMAGE=${CARLA_IMAGE:-carlasim/carla:0.9.16@sha256:aaf1df22702780ece072069e23d03c4879b002ae028c79744b09c4c7ddbae953}
DOCKER_RUNTIME_DIR="${PROJECT_ROOT}/docker/.runtime"
export XAUTH_FILE="${DOCKER_RUNTIME_DIR}/xauth"
DOCKER_EVIDENCE_DIR=${DOCKER_EVIDENCE_DIR:-${PROJECT_ROOT}/results/docker_validation}

project_compose_files=(-f "${PROJECT_ROOT}/compose.yaml")
if [[ -n "${CARLA_HOST_ROOT:-}" ]]; then
  CARLA_HOST_ROOT=$(cd "${CARLA_HOST_ROOT/#\~/${HOME}}" && pwd -P)
  export CARLA_HOST_ROOT
  project_compose_files+=(-f "${PROJECT_ROOT}/docker/compose.host-carla.yaml")
fi

project_compose() {
  docker compose "${project_compose_files[@]}" "$@"
}

# Ensure the cookie file exists (compose refuses to create it). With a
# display, write a hostname-independent cookie: the container has its own
# UTS/network namespace, so the host's hostname-bound entry would not match.
prepare_xauth() {
  mkdir -p "${DOCKER_RUNTIME_DIR}"
  chmod 700 "${DOCKER_RUNTIME_DIR}"
  : > "${XAUTH_FILE}"
  if [[ -n "${DISPLAY:-}" ]] && command -v xauth > /dev/null; then
    xauth nlist "${DISPLAY}" | sed -e 's/^..../ffff/' | xauth -f "${XAUTH_FILE}" nmerge - || true
  fi
  # The CARLA image user may have another UID than the host user.
  chmod 644 "${XAUTH_FILE}"
}

project_container_running() {
  [[ -n "$(project_compose ps --status running --quiet project 2> /dev/null)" ]]
}
