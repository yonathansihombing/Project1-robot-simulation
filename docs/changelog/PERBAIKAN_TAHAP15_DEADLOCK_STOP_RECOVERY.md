# Tahap 15 — pemulihan deadlock navigasi

Perubahan utama pada `camera_gate_navigator.py`:
- Guard tabrakan masih menghentikan gerak maju ketika ruang tidak aman.
- Ketika A* gagal membuat rute baru, navigator tidak lagi memaksa `v=0,w=0` terus-menerus.
- Robot melakukan rotasi di tempat ke arah probe samping yang memiliki ruang lebih besar, lalu mencoba kembali mengikuti rute.
- Replan saat terblokir dibatasi menjadi paling banyak sekali per 0.7 detik untuk mengurangi reset jalur berulang.
- `/navigation/status` kini menampilkan `stop_reason`, `blocked_cycles`, `path_index`, `path_points`, dan `goal_distance` untuk diagnosis.

Validasi offline: 26 tes terpilih lulus. ROS 2/Gazebo belum dapat dijalankan di lingkungan pembuatan ZIP ini; verifikasi gerak tetap harus dilakukan di mesin pengguna.
