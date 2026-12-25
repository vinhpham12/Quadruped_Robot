#!/usr/bin/env bash
# Launch continuous GPU training + live Web Dashboard + live MuJoCo 3D viewer.
# Runs indefinitely in the background/terminal until stopped with Ctrl+C or pkill.
set -euo pipefail

SIM_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PY="$SIM_DIR/.venv-warp/bin/python"
RUN_DIR="${1:-$SIM_DIR/runs/v12_locomotion}"
RESUME_ARG=()
if [[ -f "$RUN_DIR/best_model.zip" ]]; then
  RESUME_ARG=(--model "$RUN_DIR/best_model.zip")
elif [[ -f "$RUN_DIR/latest.zip" ]]; then
  RESUME_ARG=(--model "$RUN_DIR/latest.zip")
fi

mkdir -p "$RUN_DIR"

# Stop older duplicate monitor/viewer/trainer instances cleanly
pkill -f "$SIM_DIR/monitor_server.py" 2>/dev/null || true
pkill -f "$SIM_DIR/live_viewer.py" 2>/dev/null || true
pkill -f "$SIM_DIR/train_v12.py --train" 2>/dev/null || true
sleep 0.5

"$PY" "$SIM_DIR/monitor_server.py" --port 8765 --run-dir "$RUN_DIR" --target-steps 10000000 \
  >"$RUN_DIR/monitor.log" 2>&1 &
MON_PID=$!

if [[ -n "${DISPLAY:-}" ]]; then
  (
    while true; do
      env -u WAYLAND_DISPLAY DISPLAY="$DISPLAY" "$PY" "$SIM_DIR/live_viewer.py" \
        --run-dir "$RUN_DIR" --scenario arena --push-force 6.2 >>"$RUN_DIR/viewer.log" 2>&1 || true
      sleep 1
    done
  ) &
  VIEW_PID=$!
else
  VIEW_PID=""
fi

echo "Monitor PID=$MON_PID (http://127.0.0.1:8765) | Viewer PID=${VIEW_PID:-headless}"
echo "Starting CONTINUOUS GPU PPO training in $RUN_DIR (Ctrl+C to stop)..."

cleanup() {
  kill "$MON_PID" ${VIEW_PID:-} 2>/dev/null || true
}
trap cleanup EXIT

"$PY" "$SIM_DIR/train_v12.py" \
  --train --continuous --chunk-steps 2000000 --worlds 1024 \
  --run-dir "$RUN_DIR" "${RESUME_ARG[@]}"
