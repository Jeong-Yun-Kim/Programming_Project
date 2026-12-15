#!/usr/bin/env bash
# Inside the project container (user aw). Called by docker/scripts/exec.sh.
set -euo pipefail
cd "${PROJECT_ROOT:?}"

source_base() {
  set +u
  # shellcheck source=/dev/null
  source /opt/ros/humble/setup.bash
  # shellcheck source=/dev/null
  source "${HOME}/autoware/install/setup.bash"
  set -u
}

source_project() {
  [[ -f ros2_ws/install/setup.bash ]] || { echo "project_support not built: exec.sh build" >&2; exit 1; }
  set +u
  # Same environment as the native runs (domain 42, loopback Cyclone DDS).
  # shellcheck source=/dev/null
  source scripts/midterm_demo_env.sh
  set -u
}

command=${1:-shell}
shift || true
case "${command}" in
  build)
    source_base
    cd ros2_ws
    colcon build --packages-select project_support --symlink-install
    ;;
  check)
    source_project
    native=()
    [[ -f docker/.runtime/native_identity.json ]] && native=(--native-identity docker/.runtime/native_identity.json)
    python3 /opt/project/docker/scripts/check_container.py --out results/docker_validation "${native[@]}"
    ;;
  shell)
    source_project
    exec bash -i
    ;;
  run)
    [[ $# -gt 0 ]] || { echo "usage: run <command...>" >&2; exit 2; }
    source_project
    exec "$@"
    ;;
  active|interrupt)
    exec python3 /opt/project/docker/scripts/container_processes.py "${command}"
    ;;
  *)
    echo "unknown command ${command} (build|check|shell|run|active|interrupt)" >&2
    exit 2
    ;;
esac
