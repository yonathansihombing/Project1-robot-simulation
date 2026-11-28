#!/usr/bin/env bash
# Satu perintah menjalankan simulasi (argumen tambahan diteruskan ke launch, mis. field_scale:=0.35 headless:=true)
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
source install/setup.bash
exec ros2 launch project1_sim simulation.launch.py "$@"
