#!/usr/bin/env bash
# Build PX4 SITL (v1.14.3) inside WSL. Run as root.
# Installs the build-critical Python requirements directly because PX4's
# requirements.txt contains an invalid modern-pip spec (matplotlib>=3.0.*).
set -euo pipefail
export DEBIAN_FRONTEND=noninteractive

apt-get install -y -qq \
  cmake ninja-build bc astyle openjdk-17-jdk \
  python3-pip python3-dev libxml2-dev libxslt1-dev

su - ardupilot -c "pip3 install --user argcomplete cerberus coverage 'empy==3.3.4' future jinja2 jsonschema kconfiglib lxml numpy packaging pkgconfig psutil pygments wheel pymavlink pyros-genmsg pyserial pyyaml requests setuptools six toml sympy nunavut pyulog"

# Shallow submodule clones have no tags; PX4's version header generation needs
# the NuttX release tag.
su - ardupilot -c "cd /opt/PX4-Autopilot/platforms/nuttx/NuttX/nuttx && git fetch --tags --depth 1 origin"

su - ardupilot -c "cd /opt/PX4-Autopilot && make px4_sitl_default"

echo "PX4_SITL_BUILD_OK"
ls -l /opt/PX4-Autopilot/build/px4_sitl_default/bin/px4
