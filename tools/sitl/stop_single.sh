#!/usr/bin/env bash
# Stop only the SITL instance recorded in RUN_DIR/sitl.pid.
set -euo pipefail

RUN_DIR="${RUN_DIR:-/opt/sitl-run/single}"
cd "$RUN_DIR" 2>/dev/null || { echo "no run dir $RUN_DIR"; exit 0; }

if [ ! -f sitl.pid ]; then
  echo "no sitl.pid in $RUN_DIR"
  exit 0
fi

PID="$(cat sitl.pid)"
if kill -0 "$PID" 2>/dev/null; then
  kill "$PID"
  for _ in $(seq 1 20); do
    if ! kill -0 "$PID" 2>/dev/null; then break; fi
    sleep 0.25
  done
  if kill -0 "$PID" 2>/dev/null; then
    echo "SITL $PID did not stop gracefully; sending SIGKILL" >&2
    kill -9 "$PID" || true
  fi
  echo "SITL $PID stopped"
else
  echo "SITL $PID was not running"
fi
rm -f sitl.pid
