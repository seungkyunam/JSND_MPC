#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "$0")" && pwd)"
source "$ROOT/scripts/common.sh"
require_map "$@"
source_ros
run_stack mapping ros2 launch stack_master mapping.launch.xml map:="$1"
