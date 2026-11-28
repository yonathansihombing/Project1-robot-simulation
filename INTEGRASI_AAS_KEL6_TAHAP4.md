# Integrasi alur navigasi kamera + A* (Tahap 4)

## Perubahan
- Launch utama memakai `camera_gate_navigator`; `path_follower` lama tidak dijalankan, sehingga tidak ada dua node yang bersaing menerbitkan `/cmd_vel`.
- Node navigasi membaca `/overhead_camera/image_raw`, mendeteksi pasangan bola merah-hijau, memproyeksikan piksel ke koordinat dunia berdasarkan coverage kamera, dan memperbarui posisi gerbang dari hasil visual.
- Memilih gerbang terdekat yang belum dilewati, merencanakan rute A* dengan gerbang lain dan kotak sebagai rintangan, lalu melewati titik pendekatan–tengah–keluar gerbang.
- Rute aktif direncanakan ulang jika posisi gerbang target berubah cukup jauh.
- Setelah 10 gerbang, urutan misi berlanjut ke sisi aman objek biru, objek hijau, lalu titik finish Project 1.
- Pusat kotak biru/hijau juga diperbarui dari citra jika kontur kotaknya terlihat; ukuran dan orientasi tetap mengikuti konfigurasi lapangan.
- Pose umpan balik memakai odometri ground-truth Gazebo. Tidak ada node atau dependensi LiDAR untuk navigasi.
- Resolusi kamera Gazebo diturunkan dari 1280x1280 menjadi 640x640 untuk mengurangi beban rendering; posisi, FOV, coverage, tinggi kamera, desain robot, arena, dan objek dipertahankan.
- Pemrosesan deteksi kotak dibatasi 5 Hz; citra debug maksimum 640 px.
- RViz menampilkan `/navigator/planned_path` sebagai rute A* aktif.

## Validasi yang dilakukan
- AST/sintaks seluruh 33 file Python dan parse YAML parameter berhasil.
- Tes fokus `test_navigation.py`, `test_field.py`, `test_detection.py`: **29 passed**.
- ZIP integrity diuji setelah arsip dibuat.

## Batas validasi
Lingkungan pembuatan ZIP ini tidak memiliki ROS 2 (`rclpy` tidak tersedia), jadi `colcon build` dan uji gerak Gazebo tidak dapat dijalankan di sini. Proyeksi kamera memakai kamera overhead tetap dan coverage arena; setelah build di Ubuntu, verifikasi apakah sumbu piksel dan koordinat dunia cocok dengan tampilan Gazebo. Jika tidak cocok, robot harus tetap berhenti pada `SAFE_STOP` sampai kalibrasi kamera dibetulkan.
