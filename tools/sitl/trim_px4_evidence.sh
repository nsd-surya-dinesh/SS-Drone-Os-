#!/usr/bin/env bash
# Trim the huge PX4 console log to a bounded, useful excerpt.
set -euo pipefail
E="/mnt/c/Users/surya/Downloads/SS drone OS/docs/evidence/px4_sitl"
OUT="$E/px4_startup_excerpt.log"

grep -a -E "INFO|WARN|ERROR|Ready for takeoff|Offboard|offboard|commander" \
  "$E/px4_startup.log" 2>/dev/null | tail -300 > "$OUT" || true
rm -f "$E/px4_startup.log"
: > /opt/px4-run/px4.log 2>/dev/null || true

wc -l "$OUT"
tail -5 "$OUT"
