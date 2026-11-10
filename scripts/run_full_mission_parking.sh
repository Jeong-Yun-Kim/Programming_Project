#!/usr/bin/env bash
set -eo pipefail
parking_project_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$parking_project_root"
stage="${1:-help}"
if [[ $# -gt 0 ]]; then shift; fi
case "$stage" in
  scene-geometry|scene-static|scene-clean)
    exec python3 scripts/prepare_parking_scene.py "${stage#scene-}" "$@"
    ;;
  scene-plan|scene-drive|scene-handoff|scene-mission)
    exec bash "$0" "${stage#scene-}" --scene-config \
      "$parking_project_root/configs/generated/validation/candidate_0136_verified/realistic_parking_scene.yaml" "$@"
    ;;
  plan|drive)
    exec python3 scripts/run_parking.py "$stage" --fixture "$@"
    ;;
  handoff)
    source /opt/ros/humble/setup.bash
    source "$HOME/autoware/install/setup.bash"
    source ros2_ws/install/setup.bash
    if [[ "${PARKING_CONTROLLER_MODE:-parking_follower}" != parking_follower ]]; then
      export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
      parking_nmpc_args=()
      if [[ "$PARKING_CONTROLLER_MODE" == nmpc_parking_active ]]; then
        [[ -n "${PARKING_NMPC_PREREQUISITE:-}" ]] || { echo 'Parking NMPC requires predecessor PASS evidence'; exit 2; }
        parking_nmpc_args+=(--parking-prerequisite "$PARKING_NMPC_PREREQUISITE")
      fi
      exec "$parking_project_root/.venv/nmpc/bin/python" scripts/run_parking.py handoff \
        --parking-controller-mode "$PARKING_CONTROLLER_MODE" "${parking_nmpc_args[@]}" "$@"
    fi
    exec python3 scripts/run_parking.py handoff "$@"
    ;;
  stack)
    # Load the target world before the chase-camera client subscribes to ticks.
    # Existing CARLA clients can otherwise retain the old world's stream.
    python3 - <<'PY'
import time
import sys
import carla
sys.path.insert(0, 'ros2_ws/src/project_support')
from project_support.parking_scene import snapshot_ready
client = carla.Client('127.0.0.1', 2000)
client.set_timeout(2.)
deadline = time.monotonic()+60.
while True:
    try:
        world = client.get_world()
        break
    except RuntimeError:
        if time.monotonic() >= deadline:
            raise
        time.sleep(.5)
snapshot_ready(world, allow_bootstrap_tick=True)
vehicles = world.get_actors().filter('vehicle.*')
if any(a.attributes.get('role_name') == 'ego_vehicle' for a in vehicles):
    raise RuntimeError('Existing road ego: reuse its stack and run mission; do not start a second interface')
if world.get_map().name.rsplit('/', 1)[-1] != 'Town05':
    if vehicles:
        raise RuntimeError('Cannot change map while existing vehicles are present')
    client.set_timeout(60.)
    client.load_world('Town05')
PY
    exec bash scripts/run_full_mission_signal.sh stack \
      sensor_mapping_file:="$parking_project_root/configs/parking_sensor_mapping.yaml" "$@"
    ;;
  controller|experiment)
    exec bash scripts/run_full_mission_signal.sh "$stage" "$@"
    ;;
  mission)
    parking_handoff_args=()
    parking_road_args=()
    while [[ $# -gt 0 ]]; do
      case "$1" in
        --scene-config|--maneuver-config|--output-dir)
          [[ $# -ge 2 ]] || { echo "$1 requires a path"; exit 2; }
          parking_handoff_args+=("$1" "$2"); shift 2 ;;
        --keep-parking-scene)
          parking_handoff_args+=("$1"); shift ;;
        *) parking_road_args+=("$1"); shift ;;
      esac
    done
    # Stack/CARLA stay in their existing terminal; own only this single run.
    parking_run_dir="${PARKING_MISSION_LOG_DIR:-results/parking/mission_$(date -u +%Y%m%dT%H%M%SZ)}"
    mkdir -p "$parking_run_dir"
    parking_children=()
    parking_cleanup() {
      trap - EXIT INT TERM
      for parking_pid in "${parking_children[@]}"; do
        if kill -0 "$parking_pid" 2>/dev/null; then
          kill -INT -- "-$parking_pid" 2>/dev/null || true
        fi
      done
      for parking_pid in "${parking_children[@]}"; do wait "$parking_pid" 2>/dev/null || true; done
    }
    trap parking_cleanup EXIT
    trap 'exit 130' INT TERM
    setsid bash "$0" controller -p timeout_s:=420.0 > "$parking_run_dir/signals.log" 2>&1 &
    parking_signal_pid=$!
    parking_children+=("$parking_signal_pid")
    parking_ready=false
    for ((parking_attempt=0; parking_attempt<180; parking_attempt++)); do
      if grep -q 'READY: 2413 RED' "$parking_run_dir/signals.log"; then parking_ready=true; break; fi
      if ! kill -0 "$parking_signal_pid" 2>/dev/null; then cat "$parking_run_dir/signals.log"; exit 1; fi
      sleep 1
    done
    if [[ "$parking_ready" != true ]]; then echo 'Signal READY timeout'; exit 1; fi
    setsid bash "$0" handoff --timeout 420 "${parking_handoff_args[@]}" > "$parking_run_dir/parking.log" 2>&1 &
    parking_handoff_pid=$!
    parking_children+=("$parking_handoff_pid")
    setsid bash "$0" experiment shutdown_on_complete:=true run_timeout_s:=300.0 "${parking_road_args[@]}" > "$parking_run_dir/road.log" 2>&1 &
    parking_road_pid=$!
    parking_children+=("$parking_road_pid")
    echo "Integrated mission started. Logs: $parking_run_dir"
    parking_signal_done=false
    while kill -0 "$parking_handoff_pid" 2>/dev/null; do
      if [[ "$parking_signal_done" == false ]] && ! kill -0 "$parking_signal_pid" 2>/dev/null; then
        if ! wait "$parking_signal_pid"; then cat "$parking_run_dir/signals.log"; exit 1; fi
        parking_signal_done=true
      fi
      sleep .5
    done
    if ! wait "$parking_handoff_pid"; then cat "$parking_run_dir/parking.log"; exit 1; fi
    wait "$parking_road_pid"
    if [[ "$parking_signal_done" == false ]]; then wait "$parking_signal_pid"; fi
    tail -55 "$parking_run_dir/parking.log"
    ;;
  *)
    echo 'Usage: bash scripts/run_full_mission_parking.sh {plan|drive|handoff|stack|mission|controller|experiment|scene-geometry|scene-static|scene-clean|scene-plan|scene-drive|scene-mission} [options]'
    ;;
esac
