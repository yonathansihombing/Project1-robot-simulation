# Perubahan alur Project 1: Kamera Overhead

## Alur baru
1. Arena dan objek tetap dibuat oleh world builder Project 1 di Gazebo.
2. Kamera statis berada di atas arena dan mengirim citra ke `/overhead_camera/image_raw`.
3. `camera_detector` membaca citra overhead untuk mendeteksi objek berwarna dan menerbitkan `/camera/detection` serta `/camera/detection_image`.
4. Posisi robot navigasi dibaca dari `/ground_truth/odom` yang diterbitkan Gazebo.
5. `path_follower` tetap menjalankan waypoint/gerbang yang sudah ada dan mengirim `/cmd_vel`.
6. RViz menampilkan citra kamera overhead dan tidak lagi menampilkan LaserScan.

## Yang diubah
- Sensor kamera depan pada robot dilepas; kamera diganti kamera statis overhead di world Gazebo.
- Sensor lidar, link/joint lidar, topic `/scan`, bridge LaserScan, node lidar aktif, dan display LaserScan RViz dihapus dari alur runtime.
- Sumber pose navigasi diubah menjadi `ground_truth`.
- Misi tidak lagi menunggu status lidar; misi menunggu pose robot dan aliran citra kamera.
- Bentuk robot, arena, objek, konfigurasi gerbang, dan waypoint Project 1 tetap dipertahankan.

## Batasan yang perlu diketahui
Navigasi saat ini masih mengikuti waypoint/gerbang yang telah dikonfigurasi di Project 1. Deteksi citra overhead diaktifkan, tetapi belum menjadi sistem SLAM/posisi visual mandiri dan belum menggantikan planner waypoint dengan deteksi gerbang dinamis seperti AAS secara penuh. Penghindaran rintangan berbasis lidar sudah tidak aktif.

## Menjalankan
Dari workspace ROS 2 Jazzy:
```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch project1_sim simulation.launch.py
```
