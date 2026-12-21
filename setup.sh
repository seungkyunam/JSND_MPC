#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "$0")" && pwd)"
# shellcheck source=scripts/common.sh
source "$ROOT/scripts/common.sh"
source_ros

command -v rosdep >/dev/null || { echo "Install rosdep for the selected ROS 2 distribution." >&2; exit 1; }
rosdep install --from-paths "$ROOT" --ignore-src --rosdistro "$ROS_DISTRO" -r -y
python3 -m pip install --user -r "$ROOT/requirements.txt"
python3 -m pip install --user -e "$ROOT/race_utils/unicorn_gym/f1tenth_gym"
WITH_CUDA=OFF python3 -m pip install --user --no-build-isolation \
  -e "$ROOT/race_utils/raycaster/range_libc/pywrapper"
cd "$ROOT"
colcon build --symlink-install
echo "Build complete. Runtime scripts source install/setup.bash automatically."
