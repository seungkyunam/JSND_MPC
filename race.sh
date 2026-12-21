#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "$0")" && pwd)"
source "$ROOT/scripts/common.sh"
require_map "$@"
source_ros
echo "Autonomy output remains stopped until the joystick safety latch is reset and RB approves autodrive."
run_stack race ros2 launch stack_master race.launch.xml map:="$1" sim:=false safety_mode:=true
