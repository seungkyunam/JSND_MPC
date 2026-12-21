#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "$0")" && pwd)"
source "$ROOT/scripts/common.sh"
source_ros
mkdir -p "$ROOT/bags"
stamp="$(date +%Y%m%d_%H%M%S)"
run_stack record ros2 bag record -o "$ROOT/bags/run_$stamp" \
  /car_state/odom /car_state/odom_frenet /global_waypoints /local_waypoints \
  /behavior_strategy /state_machine /scan /vesc/odom /vesc/ackermann_cmd \
  /controller/mpc_elapsed_ms /controller/mpc_status /controller/mpc_diagnostics
