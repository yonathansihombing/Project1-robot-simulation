# Perbaikan tahap 9 — garis gate tidak menimpa roda saat dilewati

Perubahan:
- Marker gate RViz tetap statis di frame `map`, tetapi sekarang terdiri dari dua segmen dengan celah 32% di tengah gate. Celah ini mencegah garis visual melintang tepat di area roda ketika robot melewati gate.
- Overlay kamera menerapkan celah tengah yang sama; kedua ujung tetap berasal dari proyeksi posisi gate merah/hijau yang sudah dikonfigurasi, bukan posisi robot atau roda.
- Menambahkan `import math` pada `camera_detector.py`, yang dipakai untuk menghitung bentuk blob dan proyeksi kamera.
- Jalur `/mission/path` dan `/navigator/planned_path` tetap nonaktif secara default di RViz agar tidak disalahartikan sebagai garis gate.

Validasi lokal: `py_compile` untuk file yang diubah dan 31 tes offline terkait lulus. Gazebo/ROS 2 runtime belum dapat diuji di lingkungan ini.
