#!/usr/bin/env bash
# Container entrypoint (runs as root, then drops to user aw).
# - maps aw to the host UID/GID so evidence written to the bind-mounted
#   checkout keeps the host owner;
# - refuses to start unless every path the container writes inside the
#   checkout is a container-private mount (never the host's .venv, planner
#   overlay or ros2_ws build/install/log);
# - links the image's NMPC venv and verified planner overlay into those mounts.
set -euo pipefail
: "${PROJECT_ROOT:?PROJECT_ROOT must be the checkout path (same path as on the host)}"
user=${USERNAME:-aw}

if [[ -n "${HOST_UID:-}" && -n "${HOST_GID:-}" ]]; then
  [[ "$(id -g "${user}")" == "${HOST_GID}" ]] || groupmod -o -g "${HOST_GID}" "${user}"
  [[ "$(id -u "${user}")" == "${HOST_UID}" ]] || usermod -o -u "${HOST_UID}" "${user}"
fi

[[ -f "${PROJECT_ROOT}/AGENTS.md" && -d "${PROJECT_ROOT}/scripts" ]] || {
  echo "[entrypoint] ${PROJECT_ROOT} is not the bind-mounted project checkout" >&2; exit 64; }
for private in .venv build/main_planner_overlay ros2_ws/build ros2_ws/install ros2_ws/log; do
  target="${PROJECT_ROOT}/${private}"
  if ! mountpoint -q "${target}"; then
    echo "[entrypoint] refusing: ${target} is not a container-private mount;" \
         "writing there would change the host checkout" >&2
    exit 64
  fi
  chown "${user}:${user}" "${target}"
done

ln -sfn /opt/nmpc-venv "${PROJECT_ROOT}/.venv/nmpc"
overlay=$(readlink -f /opt/project_build/build/main_planner_overlay/current || true)
[[ -f "${overlay}/manifest.json" ]] || { echo "[entrypoint] planner overlay missing in image" >&2; exit 65; }
ln -sfn "${overlay}" "${PROJECT_ROOT}/build/main_planner_overlay/current"
chown -h "${user}:${user}" "${PROJECT_ROOT}/.venv/nmpc" "${PROJECT_ROOT}/build/main_planner_overlay/current"

exec gosu "${user}" "$@"
