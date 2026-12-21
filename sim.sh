#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "$0")" && pwd)"
source "$ROOT/scripts/common.sh"
require_map "$@"
source_ros
run_stack sim ros2 launch stack_master race.launch.xml map:="$1" sim:=true safety_mode:=true
