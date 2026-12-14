#!/usr/bin/env bash
# Prepare the SS Drone OS controller runtime inside WSL (Ubuntu 22.04).
# Run as root: bash install_controller_env.sh
set -euo pipefail

PROJECT_DIR="${PROJECT_DIR:-/mnt/c/Users/surya/Downloads/SS drone OS}"
VENV="${VENV:-/opt/ss-drone-venv}"
export DEBIAN_FRONTEND=noninteractive

apt-get install -y -qq software-properties-common
add-apt-repository -y ppa:deadsnakes/ppa >/dev/null
apt-get update -qq
apt-get install -y -qq python3.11 python3.11-venv python3.11-dev

if [ ! -x "$VENV/bin/python" ]; then
  python3.11 -m venv "$VENV"
fi
"$VENV/bin/pip" install --upgrade pip >/dev/null
"$VENV/bin/pip" install -e "${PROJECT_DIR}[dev,mavlink]"

echo "controller runtime ready: $VENV"
"$VENV/bin/python" --version
