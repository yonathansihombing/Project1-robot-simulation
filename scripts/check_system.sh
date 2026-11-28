#!/usr/bin/env bash
# Periksa node, topik, TF, dan laju data saat simulasi berjalan (jalankan di terminal lain).
source /opt/ros/jazzy/setup.bash; source "$(dirname "$0")/../install/setup.bash"
echo "== node =="; ros2 node list
echo "== topik =="; ros2 topic list
for t in /odom /scan /camera/image_raw /joint_states /cmd_vel; do
  echo "== laju $t =="; timeout 4 ros2 topic hz "$t" 2>&1 | tail -n 2
done
echo "== status misi =="; timeout 3 ros2 topic echo --once /mission/state
echo "== TF map->base_link =="; timeout 4 ros2 run tf2_ros tf2_echo map base_link 2>&1 | head -n 8
