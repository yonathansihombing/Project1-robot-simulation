#!/usr/bin/env bash
# Instal dependensi Project 1 pada Ubuntu 24.04 yang SUDAH memiliki ROS 2 Jazzy (apt repository ros.org).
# Panduan instal ROS 2 Jazzy: https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html
set -euo pipefail
sudo apt update
sudo apt install -y \
  ros-jazzy-desktop \
  ros-jazzy-ros-gz \
  ros-jazzy-xacro \
  ros-jazzy-robot-state-publisher \
  ros-jazzy-tf2-ros \
  ros-jazzy-rviz2 \
  python3-opencv python3-numpy python3-yaml \
  python3-colcon-common-extensions python3-pytest
echo "Selesai. Untuk pengujian offline tambahan (opsional): pip install shapely matplotlib --break-system-packages"
