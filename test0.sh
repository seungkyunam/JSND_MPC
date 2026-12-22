#!/usr/bin/env bash
# Standalone, hardware-free test0 benchmark. No ROS setup or colcon needed.
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ -n "${PYTHON:-}" ]]; then
  python="$PYTHON"
elif [[ -x "$root/.venv-test0/bin/python" ]]; then
  python="$root/.venv-test0/bin/python"
else
  python=python3
fi
exec "$python" "$root/controller/test/run_c2fix_test0_baseline.py" "$@"
