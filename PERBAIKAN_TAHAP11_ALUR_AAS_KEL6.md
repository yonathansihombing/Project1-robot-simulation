# Tahap 11 — Penyelarasan alur gerak dengan AAS_KEL6

Perubahan dibuat di atas Project 1 tahap 10. Geometri dunia Project 1 tetap memakai `config/field.yaml` dan `world_builder.py`; model robot, ukuran arena, posisi gate, dan posisi/ukuran kotak tidak diambil dari world AAS.

## Perubahan
- Pemilihan gate memakai cost AAS_KEL6: jarak ke titik approach + 0.35 × error heading.
- Titik approach/exit memakai `gate_approach` (0.12 m) konsisten dengan konfigurasi AAS.
- Pengendali gerak mengikuti hukum `PathFollower` dari AAS: progres path maju, lookahead, perlambatan kontinu berdasarkan heading/jarak sisa, dan kontrol angular proporsional `k_w=2.2`.
- Parameter gerak default diselaraskan ke AAS: `max_v=0.30`, `gate_speed=0.20`, `max_w=1.8`, `lookahead=0.35`.
- Gate dianggap dilewati ketika robot mencapai titik exit atau lintasan odometri memotong segmen gate; bukan hanya karena mencapai ujung waypoint secara kebetulan.
- Feedback pose tetap dari `/ground_truth/odom`; LiDAR tidak ditambahkan.
- Garis gate di RViz dan kamera tetap marker/overlay statis yang merujuk ke pasangan bola gate yang sudah ditentukan; garis rute `/navigator/planned_path` tetap terpisah.

## Verifikasi
- `py_compile` untuk modul navigasi, detektor kamera, dan marker RViz berhasil.
- Tes offline terkait: 32 lulus.
- Gazebo/ROS 2 runtime belum dijalankan dalam lingkungan pembuatan ZIP ini. Karena itu keberhasilan menyelesaikan lintasan dan bebas tabrakan harus tetap diverifikasi pada mesin ROS 2 Jazzy pengguna.
