#!/usr/bin/env bash
# Run ON the Raspberry Pi to record its actual environment. Read-only.
# Output is JSON on stdout; save it on the laptop with scp.
set -euo pipefail
echo "{"
echo "  \"captured_at\": \"$(date -Is)\","
echo "  \"model\": \"$(tr -d '\0' < /proc/device-tree/model 2>/dev/null || echo unknown)\","
echo "  \"os\": \"$(. /etc/os-release && echo \"$PRETTY_NAME\")\","
echo "  \"arch\": \"$(uname -m)\","
echo "  \"kernel\": \"$(uname -r)\","
echo "  \"python\": \"$(python3 --version 2>&1)\","
echo "  \"ram_total_kb\": \"$(grep MemTotal /proc/meminfo | awk '{print $2}')\","
echo "  \"disk\": \"$(df -h / | tail -1)\","
echo "  \"cpu_temp_c\": \"$(cat /sys/class/thermal/thermal_zone0/temp 2>/dev/null | awk '{print $1/1000}' || echo unknown)\","
echo "  \"throttled\": \"$(vcgencmd get_throttled 2>/dev/null || echo unavailable)\","
echo "  \"camera_interface_enabled\": \"$(raspi-config nonint get_camera 2>/dev/null || echo unknown)\","
echo "  \"libcamera_devices\": \"$(cam -l 2>/dev/null | head -20 || echo unavailable)\","
echo "  \"picamera2\": \"$(python3 -c 'import picamera2; print(picamera2.__version__)' 2>/dev/null || echo unavailable)\","
echo "  \"opencv\": \"$(python3 -c 'import cv2; print(cv2.__version__)' 2>/dev/null || echo unavailable)\""
echo "}"
