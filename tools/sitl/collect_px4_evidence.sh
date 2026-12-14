#!/usr/bin/env bash
# Copy PX4 SITL runtime evidence into the project evidence directory.
set -euo pipefail
PROJECT="${PROJECT:-/mnt/c/Users/surya/Downloads/SS drone OS}"
E="$PROJECT/docs/evidence/px4_sitl"
R="$PROJECT/runs"
mkdir -p "$E"

cp -f /opt/px4-run/px4.log "$E/px4_startup.log" 2>/dev/null || true
cp -f /opt/px4-run/resource_usage.txt "$E/resource_usage.txt" 2>/dev/null || true
cp -f /opt/px4-run/shutdown.txt "$E/shutdown.txt" 2>/dev/null || true
cp -f "$R/px4_build.log" "$E/build.log" 2>/dev/null || true
cp -f "$R/px4_heartbeat_count.txt" "$E/heartbeat_count.txt" 2>/dev/null || true
cp -f "$R/px4_rate_test.txt" "$E/rate_test.txt" 2>/dev/null || true

ls -l "$E"
