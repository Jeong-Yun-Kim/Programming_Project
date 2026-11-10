#!/usr/bin/env bash
# Separate main scenario; existing NPC and Stock entry points retain defaults.
set -eo pipefail
main_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$main_root"
# Help/config/argument validation deliberately work without a sourced ROS install.
main_stage="$(python3 scripts/main_full_mission.py "$@" --validate-args)"
case "$main_stage" in
  stack|mission|clean)
    source /opt/ros/humble/setup.bash
    source "$HOME/autoware/install/setup.bash"
    source ros2_ws/install/setup.bash
    exec python3 scripts/main_full_mission.py "$@"
    ;;
  *) printf '%s\n' "$main_stage" ;;
esac
