# Perbaikan tahap 10 — garis gate tidak menimpa roda saat dilewati

Masalah sebelumnya: celah tengah 32% hanya memberi ruang sekitar 0,128 m pada gate selebar 0,4 m. Itu lebih sempit daripada lebar lintasan roda robot (jarak roda sekitar 0,22 m, belum termasuk lebar ban), sehingga garis masih tampak menyatu/menimpa roda ketika robot melewati gate.

Perubahan:
- Celah tengah garis gate diperlebar menjadi 72% baik pada marker RViz (`rviz_markers.py`) maupun overlay kamera (`camera_detector.py`). Untuk gate selebar 0,4 m, celah menjadi sekitar 0,288 m; hanya segmen pendek dekat masing-masing bola yang digambar.
- Garis RViz tetap memakai koordinat gate tetap di frame `map`; posisi robot/roda tidak digunakan untuk menentukan ujung garis.
- Overlay kamera tetap memakai proyeksi posisi bola merah/hijau dari geometri lapangan, bukan posisi roda.
- Jalur navigasi dinamis tetap dinonaktifkan di RViz secara default agar tidak disangka garis gate.

Validasi lokal: pemeriksaan sintaks lolos; 32 tes offline terpilih lulus. Gazebo/ROS 2 runtime tidak tersedia di lingkungan pembuat ZIP, jadi perilaku aktual tetap perlu diverifikasi di simulasi pengguna.
