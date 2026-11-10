#!/usr/bin/env bash
# Explicit, separate stages: no implicit CARLA startup or signal mutation.
set -eo pipefail
signal_project_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$signal_project_root"
source /opt/ros/humble/setup.bash
source "$HOME/autoware/install/setup.bash"
stage="${1:-help}"
if [[ $# -gt 0 ]]; then shift; fi
if [[ "$stage" == build ]]; then
  python3 scripts/prepare_full_mission_signals.py
  cd ros2_ws
  exec colcon build --packages-select project_support --symlink-install "$@"
fi
source ros2_ws/install/setup.bash
signal_mapping="$signal_project_root/configs/generated/traffic_signals/traffic_signal_mapping.yaml"
signal_candidate="$signal_project_root/configs/generated/validation/candidate_0136_verified/validation.yaml"
signal_scenario="$signal_project_root/configs/generated/validation/candidate_0136_verified/autoware_validation_scenario.yaml"
signal_results="${FULL_MISSION_SIGNAL_RESULTS_DIR:-$signal_project_root/results/stock/full_mission_signal_validation}"
case "$stage" in
  stack)
    exec ros2 launch project_support full_mission_signal.launch.py project_root:="$signal_project_root" "$@"
    ;;
  controller)
    exec ros2 run project_support carla_traffic_light_test_controller --ros-args \
      -p use_sim_time:=true -p mapping_file:="$signal_mapping" \
      -p candidate_file:="$signal_candidate" -p scenarios_file:="$signal_scenario" \
      -p output_dir:="$signal_results" "$@"
    ;;
  experiment)
    exec ros2 launch project_support experiment.launch.py \
      scenario:=full_mission_01_validation scenarios_file:="$signal_scenario" \
      runs:=1 run_timeout_s:=180.0 results_dir:="$signal_results/baseline" "$@"
    ;;
  inspect)
    exec ros2 topic echo /perception/traffic_light_recognition/traffic_signals \
      autoware_perception_msgs/msg/TrafficLightGroupArray "$@"
    ;;
  *)
    echo 'Usage: bash scripts/run_full_mission_signal.sh {build|stack|controller|experiment|inspect} [extra ROS arguments]'
    ;;
esac
