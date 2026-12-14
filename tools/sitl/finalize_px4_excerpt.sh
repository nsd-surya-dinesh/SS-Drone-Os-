#!/usr/bin/env bash
# Finalize the PX4 console excerpt: PX4 uses \r without \n, so normalize first.
set -euo pipefail
E="/mnt/c/Users/surya/Downloads/SS drone OS/docs/evidence/px4_sitl"
F="$E/px4_startup_excerpt.log"

if [ ! -f "$F" ]; then
  echo "nothing to trim"
  exit 0
fi

tr '\r' '\n' < "$F" \
  | grep -a -E "Ready for takeoff|Offboard|offboard|ERROR|WARN|commander|px4 starting|INFO  \[init\]" \
  | cut -c1-400 \
  | tail -200 > "$E/px4_startup_excerpt.tmp"

mv "$E/px4_startup_excerpt.tmp" "$F"
wc -l "$F"
du -h "$F"
