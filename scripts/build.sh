#!/usr/bin/env bash
# Bangun workspace. Jalankan dari mana saja.
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
echo "Build selesai. Jalankan:  source install/setup.bash"
