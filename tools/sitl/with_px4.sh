#!/usr/bin/env bash
# Run a command while a headless PX4 SITL (jmAVSim) instance is alive.
# Usage: with_px4.sh -- <command...>
set -euo pipefail

PX4_ROOT="${PX4_ROOT:-/opt/PX4-Autopilot}"
RUN_DIR="${RUN_DIR:-/opt/px4-run}"
PROJECT_DIR="${PROJECT_DIR:-/mnt/c/Users/surya/Downloads/SS drone OS}"

if [ "${1:-}" = "--" ]; then
  shift
fi
if [ $# -eq 0 ]; then
  echo "no command given" >&2
  exit 2
fi

mkdir -p "$RUN_DIR"
chown -R ardupilot:ardupilot "$RUN_DIR" 2>/dev/null || true
: > "$RUN_DIR/px4.log"

cd "$PX4_ROOT"
su - ardupilot -c "cd $PX4_ROOT && HEADLESS=1 make px4_sitl jmavsim" \
  > "$RUN_DIR/px4.log" 2>&1 &
MAKE_PID=$!

cleanup() {
  # Only PX4/jMAVSim instances started by this run are matched; no other PX4
  # instance is running on this machine.
  pkill -f "px4_sitl_default/bin/px4" 2>/dev/null || true
  pkill -f "jmavsim_run.jar" 2>/dev/null || true
  kill "$MAKE_PID" 2>/dev/null || true
  wait "$MAKE_PID" 2>/dev/null || true
  sleep 1
  pkill -9 -f "px4_sitl_default/bin/px4" 2>/dev/null || true
  pkill -9 -f "jmavsim_run.jar" 2>/dev/null || true
  pgrep -a px4 > "$RUN_DIR/shutdown.txt" 2>&1 || echo "no px4 processes remain" >> "$RUN_DIR/shutdown.txt"
  pgrep -af jmavsim >> "$RUN_DIR/shutdown.txt" 2>&1 || echo "no jmavsim processes remain" >> "$RUN_DIR/shutdown.txt"
}
trap cleanup EXIT INT TERM

READY=0
for _ in $(seq 1 300); do
  if grep -q "Ready for takeoff" "$RUN_DIR/px4.log" 2>/dev/null; then
    READY=1
    break
  fi
  sleep 0.5
done
if [ "$READY" -ne 1 ]; then
  echo "PX4 SITL did not become ready" >&2
  grep -a -E "ERROR|WARN|Exiting|takeoff" "$RUN_DIR/px4.log" | tail -30 >&2 || true
  exit 1
fi
echo "PX4 SITL ready (launcher pid $MAKE_PID)"

cd "$PROJECT_DIR"
set +e
"$@"
CODE=$?
set -e
{
  echo "px4 running: $(pgrep -c px4 || true)"
  ps -o pid,%cpu,%mem,rss,etime,comm -C px4,java 2>/dev/null || true
  free -h
} > "$RUN_DIR/resource_usage.txt" 2>&1 || true
echo "command exit code: $CODE"
exit "$CODE"
