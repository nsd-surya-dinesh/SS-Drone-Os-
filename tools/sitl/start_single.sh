#!/usr/bin/env bash
# Start one detached ArduCopter SITL instance with a TCP MAVLink endpoint.
# Usage: start_single.sh  (env: PORT, SPEEDUP, RUN_DIR, HOME_POS)
set -euo pipefail

AP_ROOT="${AP_ROOT:-/opt/ardupilot}"
RUN_DIR="${RUN_DIR:-/opt/sitl-run/single}"
PORT="${PORT:-5760}"
SPEEDUP="${SPEEDUP:-1}"
HOME_POS="${HOME_POS:-37.7749,-122.4194,15,0}"

mkdir -p "$RUN_DIR"
cd "$RUN_DIR"

if [ -f sitl.pid ] && kill -0 "$(cat sitl.pid)" 2>/dev/null; then
  echo "SITL already running: pid $(cat sitl.pid) port $PORT"
  exit 0
fi

rm -f sitl.log
nohup "$AP_ROOT/build/sitl/bin/arducopter" \
  -w --model quad --speedup "$SPEEDUP" --slave 0 \
  --defaults "$AP_ROOT/Tools/autotest/default_params/copter.parm" \
  --serial0 "tcp:0.0.0.0:${PORT}" \
  --home "$HOME_POS" \
  > sitl.log 2>&1 &
echo $! > sitl.pid

for _ in $(seq 1 40); do
  if grep -q "SERIAL0 on TCP" sitl.log 2>/dev/null; then
    break
  fi
  sleep 0.5
done

if ! grep -q "SERIAL0 on TCP" sitl.log 2>/dev/null; then
  echo "SITL failed to open TCP port $PORT" >&2
  tail -20 sitl.log >&2 || true
  exit 1
fi

echo "SITL started: pid $(cat sitl.pid) port $PORT speedup $SPEEDUP"
tail -4 sitl.log
