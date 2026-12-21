#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "$0")" && pwd)"
source "$ROOT/scripts/common.sh"
source_ros
run_stack rviz ros2 launch stack_master pitwall.launch.xml
