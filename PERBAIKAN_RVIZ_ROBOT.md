# Perbaikan RViz: model robot dan TF

Perubahan tahap ini hanya menargetkan tampilan model robot di RViz:

- Menambahkan node `ground_truth_tf` yang meneruskan pose `/ground_truth/odom` menjadi TF `map -> base_link`.
- Mengganti sumber TF dari odometri encoder agar tidak ada dua publisher TF untuk `base_link`.
- Memperbarui display Odometry RViz ke `/ground_truth/odom`.
- `RobotModel` tetap membaca `/robot_description` yang diterbitkan oleh `robot_state_publisher`.

Build dan uji lokal ROS 2/Gazebo belum dijalankan di lingkungan ini. Setelah ekstrak, build seluruh workspace dan cek `RobotModel`, `TF`, serta `Odometry` di RViz.
