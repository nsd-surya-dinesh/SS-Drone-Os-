#!/usr/bin/env bash
# Inspect the installed ArduPilot SITL build and launcher options.
set -euo pipefail
AP_ROOT="${AP_ROOT:-/opt/ardupilot}"
cd "$AP_ROOT"

echo "=== ArduPilot source ==="
git log -1 --format="commit %H%nsubject %s%ndate %ci"

echo
echo "=== SITL binary ==="
ls -l build/sitl/bin/arducopter
build/sitl/bin/arducopter --version 2>&1 | head -5 || true

echo
echo "=== sim_vehicle.py options ==="
python3 Tools/autotest/sim_vehicle.py --help 2>&1 \
  | grep -E -- "--(no-mavproxy|out|serial|console|speedup|slave|location|wipe|no-rebuild|frame|mavproxy|instance|sysid|source-system)" \
  | head -60 || true
