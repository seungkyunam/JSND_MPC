#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "$0")" && pwd)"
cd "$ROOT"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-173}"
source "$ROOT/scripts/common.sh"
source_ros
exec python3 "$ROOT/gui/server.py" "$@"
