#!/usr/bin/env bash
set -eo pipefail
npc_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$npc_root"
source /opt/ros/humble/setup.bash
source "$HOME/autoware/install/setup.bash"
source ros2_ws/install/setup.bash
npc_stage="${1:-help}"
if [[ $# -gt 0 ]]; then shift; fi
case "$npc_stage" in
  stack)
    python3 scripts/run_npc_validation.py preflight
    exec ros2 launch project_support full_mission_npc.launch.py project_root:="$npc_root" "$@"
    ;;
  bridge|slow|stop|background|mission|clean) exec python3 scripts/run_npc_validation.py "$npc_stage" "$@" ;;
  *) echo 'Usage: bash scripts/run_full_mission_npc.sh {stack|bridge|slow|stop|background|mission|clean} [--maneuver-config PATH] [--keep-parking-scene]' ;;
esac
