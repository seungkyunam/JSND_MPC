#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "$0")" && pwd)"
source "$ROOT/scripts/common.sh"
require_map "$@"
source_ros
run_stack waypoint ros2 launch stack_master raceline_generator.launch.xml map:="$1"
