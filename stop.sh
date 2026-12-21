#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "$0")" && pwd)"
RUN_DIR="$ROOT/.run"
shopt -s nullglob
pids=("$RUN_DIR"/*.pid)
if [[ ${#pids[@]} -eq 0 ]]; then
  echo "No managed JSND process is running."
  exit 0
fi
for file in "${pids[@]}"; do
  pid="$(<"$file")"
  if [[ "$pid" =~ ^[0-9]+$ ]] && kill -0 "$pid" 2>/dev/null; then
    kill -INT -- "-$pid" 2>/dev/null || true
    echo "Stopped $(basename "$file" .pid) (PID $pid)."
  fi
  rm -f "$file"
done
