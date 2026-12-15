#!/usr/bin/env bash
# Fail closed unless the Autoware underlay in this image is the release used
# by the native validation PC (see expected_versions.txt). Read-only.
set -euo pipefail
expected=${1:?usage: verify_autoware_versions.sh expected_versions.txt}
# shellcheck source=/dev/null
source "/opt/ros/${ROS_DISTRO:-humble}/setup.bash"
# shellcheck source=/dev/null
source /opt/autoware/setup.bash
status=0
while read -r package version; do
  [[ -z "${package}" || "${package}" == \#* ]] && continue
  share=$(python3 -c 'import sys; from ament_index_python.packages import get_package_share_directory as g; print(g(sys.argv[1]))' "${package}" 2>/dev/null) || {
    echo "MISSING  ${package} (expected ${version})"; status=1; continue; }
  found=$(python3 -c 'import sys, xml.etree.ElementTree as E; print(E.parse(sys.argv[1]).getroot().findtext("version"))' "${share}/package.xml")
  if [[ "${found}" == "${version}" ]]; then
    echo "OK       ${package} ${found}"
  else
    echo "MISMATCH ${package} found ${found} expected ${version}"; status=1
  fi
done < "${expected}"
exit "${status}"
