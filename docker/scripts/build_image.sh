#!/usr/bin/env bash
# Build the project image (downloads the Autoware 1.9.0 devel image and the
# pinned autoware_universe sources; CPU-heavy). Log and image metadata go to
# a new results/docker_validation/<UTC>-build directory.
#   docker/scripts/build_image.sh                 target `project`
#   docker/scripts/build_image.sh --carla         target `project-carla`
#   docker/scripts/build_image.sh --check         Dockerfile lint only
#   MIN_BUILD_GIB=60 (free-space guard; override with --force-disk)
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/compose_env.sh"

lint=0
force_disk=0
for argument in "$@"; do
  case "${argument}" in
    --carla) export PROJECT_TARGET=project-carla PROJECT_IMAGE=${PROJECT_IMAGE/nmpc:/nmpc-carla:} ;;
    --check) lint=1 ;;
    --force-disk) force_disk=1 ;;
    -h|--help) sed -n '2,8p' "${BASH_SOURCE[0]}"; exit 0 ;;
    *) echo "unknown option ${argument}" >&2; exit 2 ;;
  esac
done

if [[ ${lint} == 1 ]]; then
  exec docker buildx build --check -f "${PROJECT_ROOT}/Dockerfile" \
    --build-context "project_scripts=${PROJECT_ROOT}/scripts" \
    --build-arg "AUTOWARE_DEVEL_IMAGE=${AUTOWARE_DEVEL_IMAGE}" \
    --build-arg "CARLA_IMAGE=${CARLA_IMAGE}" \
    --target "${PROJECT_TARGET}" "${PROJECT_ROOT}/docker"
fi

minimum=${MIN_BUILD_GIB:-60}
root=$(docker info --format '{{.DockerRootDir}}')
free_gib=$(df -P -BG "${root}" 2> /dev/null | awk 'NR==2 {gsub("G", "", $4); print $4}')
if [[ -z "${free_gib}" || ${free_gib} -lt ${minimum} ]] && [[ ${force_disk} == 0 ]]; then
  echo "only ${free_gib:-?} GiB free under ${root}; need >= ${minimum} GiB (--force-disk to override)" >&2
  exit 1
fi

folder="${DOCKER_EVIDENCE_DIR}/$(date -u +%Y%m%dT%H%M%SZ)-build"
mkdir -p "${DOCKER_EVIDENCE_DIR}"
mkdir "${folder}"
{
  echo "target=${PROJECT_TARGET} image=${PROJECT_IMAGE}"
  echo "AUTOWARE_DEVEL_IMAGE=${AUTOWARE_DEVEL_IMAGE} CARLA_IMAGE=${CARLA_IMAGE}"
  echo "head=$(git -C "${PROJECT_ROOT}" rev-parse HEAD)"
  git -C "${PROJECT_ROOT}" status --short -- Dockerfile compose.yaml docker scripts/main_mission_planner.py scripts/build_main_planner_overlay.py
} > "${folder}/build_inputs.txt"
set +e
project_compose build --progress plain project 2>&1 | tee "${folder}/build.log"
status=${PIPESTATUS[0]}
set -e
if [[ ${status} == 0 ]]; then
  docker image inspect "${PROJECT_IMAGE}" > "${folder}/image_inspect.json"
  echo "IMAGE BUILD PASS ${PROJECT_IMAGE} (${folder})"
else
  echo "IMAGE BUILD FAILED (exit ${status}); log: ${folder}/build.log" >&2
fi
exit "${status}"
