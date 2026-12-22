#!/usr/bin/env bash
# Switch the final MPC controller settings between the released baseline and candidate A.
#   status  [profile]  offline: active set, effective values in race.launch load order, invariant
#   baseline | candA | c2fix | c2fix_A   copy that set's mpc_profile_obstacle_1s.yaml into the stack_master config
#                      (install is a symlink to it: no rebuild, takes effect on the NEXT launch)
#   live               read-only: values the RUNNING /controller_manager actually holds
# Only the four candidate-A keys differ between the sets; every other parameter, safety
# feature and physical limit is identical (status fails otherwise).
set -eo pipefail
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
CFG=$HOME/JSND_INT_FINAL/src/racing_stack/stack_master/config
FILE=mpc_profile_obstacle_1s.yaml
cmd=${1:-status}
case "$cmd" in
  status)
    python3 "$HERE/effective_params.py" "${2:-lowspeed}" ;;
  baseline|candA|c2fix|c2fix_A)
    if pgrep -f '[v]esc_driver_node|[r]ace.launch.xml|[c]ontroller_manager' >/dev/null; then
      echo 'ABORT: vehicle stack is running. Stop it first; parameters load only at launch.'; exit 1
    fi
    [[ -f "$HERE/$cmd/$FILE" ]] || { echo "missing $HERE/$cmd/$FILE"; exit 1; }
    [[ -L "$CFG/$FILE" ]] && { echo "ABORT: $CFG/$FILE is a symlink (unexpected)"; exit 1; }
    cp "$HERE/$cmd/$FILE" "$CFG/$FILE"
    cmp -s "$HERE/$cmd/$FILE" "$CFG/$FILE" || { echo 'ABORT: copy verification failed'; exit 1; }
    echo "$(date '+%F %T') set=$cmd" >> "$HERE/switch.log"
    python3 "$HERE/effective_params.py" lowspeed ;;
  live)
    source /opt/ros/jazzy/setup.bash
    export ROS_DOMAIN_ID=173 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    export CYCLONEDDS_URI="file://$HOME/JSND/src/racing_stack/cyclonedds.xml"
    for p in mpc_brake_lead_s mpc_cmd_max_lead_mps mpc_cmd_accel_lead_mps mpc_accel_jerk_mps3 \
             mpc_max_speed_mps mpc_max_accel_mps2 mpc_max_decel_mps2 mpc_max_lateral_accel_mps2 \
             mpc_max_steer_rad mpc_max_steer_rate_radps mpc_lateral_plan_fraction mpc_horizon \
             mpc_preview_dt mpc_preview_grid_power mpc_speed_response_tau_s control_loop_rate_hz \
             mpc_deadline_s mpc_solver_time_limit_s mpc_final_vehicle_config; do
      printf '%-28s ' "$p"; timeout 5 ros2 param get /controller_manager "$p" 2>&1 | tail -1
    done ;;
  *) echo 'usage: mpc_param_set.sh status [profile] | baseline | candA | c2fix | c2fix_A | live'; exit 2 ;;
esac
