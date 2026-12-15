#!/usr/bin/env bash
# Fetch autoware_universe at the pinned tag/commit (sparse), verify the
# pristine bytes, apply the six local autoware_carla_interface changes and
# verify the result is byte-identical to the native validation PC.
# Never touches ~/autoware; runs only inside the image build.
set -euo pipefail
dest=${1:?usage: fetch_and_patch.sh <dest autoware_universe dir>}
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
url=${AUTOWARE_UNIVERSE_URL:-https://github.com/autowarefoundation/autoware_universe.git}
tag=${AUTOWARE_UNIVERSE_TAG:-0.52.0}
commit=${AUTOWARE_UNIVERSE_COMMIT:-6e477c645efec33f7909095eea684474e97f5e3d}
interface=simulator/autoware_carla_interface
planner=planning/motion_velocity_planner

[[ ! -e "${dest}" ]] || { echo "refusing to reuse existing ${dest}" >&2; exit 1; }
git clone --quiet --filter=blob:none --no-checkout --depth 1 --branch "${tag}" "${url}" "${dest}"
git -C "${dest}" sparse-checkout set "${interface}" \
  "${planner}/autoware_motion_velocity_out_of_lane_module" \
  "${planner}/autoware_motion_velocity_road_user_stop_module"
git -C "${dest}" checkout --quiet
actual=$(git -C "${dest}" rev-parse HEAD)
[[ "${actual}" == "${commit}" ]] || { echo "tag ${tag} is ${actual}, expected ${commit}" >&2; exit 1; }

cd "${dest}/${interface}"
sha256sum --strict --check "${here}/upstream.sha256"
patch --forward --fuzz=0 -p1 --no-backup-if-mismatch < "${here}/autoware_carla_interface_local.patch"
sha256sum --strict --check "${here}/patched.sha256"
rm -rf "${dest}/.git"
echo "autoware_universe ${tag} (${commit}) + 6 local interface changes: verified"
