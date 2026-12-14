#!/usr/bin/env bash
# Run a command while ArduCopter SITL instance(s) are alive, then stop them.
#
# Usage:
#   with_sitl.sh [--vehicles N] [--base-port P] -- <command...>
#
# All SITL processes are children of this script and are terminated on exit.
set -euo pipefail

AP_ROOT="${AP_ROOT:-/opt/ardupilot}"
PROJECT_DIR="${PROJECT_DIR:-/mnt/c/Users/surya/Downloads/SS drone OS}"
RUN_ROOT="${RUN_ROOT:-/opt/sitl-run/live}"
HOME_POS="${HOME_POS:-37.7749,-122.4194,15,0}"

VEHICLES=1
BASE_PORT=5760
while [ $# -gt 0 ]; do
  case "$1" in
    --vehicles) VEHICLES="$2"; shift 2 ;;
    --base-port) BASE_PORT="$2"; shift 2 ;;
    --) shift; break ;;
    *) break ;;
  esac
done
if [ $# -eq 0 ]; then
  echo "no command given" >&2
  exit 2
fi

rm -rf "$RUN_ROOT"
mkdir -p "$RUN_ROOT"
PIDS=()

cleanup() {
  for pid in "${PIDS[@]:-}"; do
    kill "$pid" 2>/dev/null || true
  done
  for pid in "${PIDS[@]:-}"; do
    wait "$pid" 2>/dev/null || true
  done
  {
    echo "=== shutdown $(date -Is) ==="
    pgrep -a arducopter || echo "no arducopter processes remain"
  } > "$RUN_ROOT/shutdown.txt" 2>&1 || true
}
trap cleanup EXIT INT TERM

for i in $(seq 0 $((VEHICLES - 1))); do
  dir="$RUN_ROOT/v$i"
  mkdir -p "$dir"
  port=$((BASE_PORT + i * 10))
  (
    cd "$dir"
    exec "$AP_ROOT/build/sitl/bin/arducopter" \
      -w --model quad --speedup 1 --slave 0 --instance "$i" --sysid $((i + 1)) \
      --defaults "$AP_ROOT/Tools/autotest/default_params/copter.parm" \
      --serial0 "tcp:0.0.0.0:${port}" \
      --home "$HOME_POS" \
      > sitl.log 2>&1
  ) &
  PIDS+=($!)
done

for i in $(seq 0 $((VEHICLES - 1))); do
  port=$((BASE_PORT + i * 10))
  ready=0
  for _ in $(seq 1 80); do
    if ss -ltn 2>/dev/null | grep -q ":${port} "; then
      ready=1
      break
    fi
    sleep 0.25
  done
  if [ "$ready" -ne 1 ]; then
    echo "SITL v$i did not listen on $port" >&2
    tail -20 "$RUN_ROOT/v$i/sitl.log" >&2 || true
    exit 1
  fi
  echo "SITL v$i ready on tcp:$port (pid ${PIDS[$i]})"
done

cd "$PROJECT_DIR"
set +e
"$@"
CODE=$?
set -e
{
  echo "vehicles: $VEHICLES  base_port: $BASE_PORT"
  echo "cores: $(nproc)"
  free -h
  ps -o pid,%cpu,%mem,rss,etime,comm -p "${PIDS[@]}" 2>/dev/null || true
} > "$RUN_ROOT/resource_usage.txt" 2>&1 || true
echo "command exit code: $CODE"
exit "$CODE"
