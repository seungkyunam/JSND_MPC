#!/usr/bin/env bash
set -euo pipefail

WORKSPACE_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
RUN_DIR="$WORKSPACE_ROOT/.run"

source_ros() {
  local distro="${ROS_DISTRO:-}"
  if [[ -z "$distro" ]]; then
    local setups=(/opt/ros/*/setup.bash)
    if [[ ${#setups[@]} -ne 1 || ! -f "${setups[0]}" ]]; then
      echo "Set ROS_DISTRO to the installed ROS 2 distribution." >&2
      return 1
    fi
    distro="$(basename "$(dirname "${setups[0]}")")"
  fi
  local ros_setup="/opt/ros/$distro/setup.bash"
  [[ -f "$ros_setup" ]] || { echo "Missing $ros_setup" >&2; return 1; }
  # ROS and colcon setup hooks read optional, unset environment variables.
  set +u
  # shellcheck disable=SC1090
  source "$ros_setup"
  if [[ -f "$WORKSPACE_ROOT/install/setup.bash" ]]; then
    # shellcheck disable=SC1091
    source "$WORKSPACE_ROOT/install/setup.bash"
  fi
  set -u
}

require_map() {
  [[ $# -eq 1 && "$1" =~ ^[A-Za-z0-9_.-]+$ ]] || {
    echo "Usage: $0 MAP_NAME" >&2
    return 2
  }
}

run_stack() {
  local name="$1"
  shift
  mkdir -p "$RUN_DIR"
  if [[ -f "$RUN_DIR/$name.pid" ]] && kill -0 "$(<"$RUN_DIR/$name.pid")" 2>/dev/null; then
    echo "$name is already running." >&2
    return 1
  fi
  setsid "$@" &
  local pid=$!
  echo "$pid" > "$RUN_DIR/$name.pid"
  echo "$name started (PID $pid). Press Ctrl-C to stop it safely."
  trap 'kill -INT -- -$pid 2>/dev/null || true; wait "$pid" 2>/dev/null || true; rm -f "$RUN_DIR/$name.pid"' INT TERM EXIT
  local status=0
  wait "$pid" || status=$?
  trap - INT TERM EXIT
  rm -f "$RUN_DIR/$name.pid"
  return "$status"
}
