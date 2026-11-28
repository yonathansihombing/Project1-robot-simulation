PERUBAHAN TAHAP 1 — KAMERA OVERHEAD AAS_KEL6

- Kamera dipasang di pusat arena dan menghadap tegak lurus ke bawah, dengan orientasi yang sama seperti konfigurasi AAS_KEL6.
- Horizontal FOV: 1.05 rad.
- Resolusi: 1280 x 1280 (persegi).
- Update rate: 10 Hz.
- Coverage disesuaikan ke ukuran arena Project 1: 3.0 m + margin 0.4 m, bukan memakai ukuran arena AAS_KEL6 yang lebih besar.
- Tinggi kamera dihitung dari coverage dan FOV: coverage / (2 * tan(FOV / 2)).
- Perubahan ini hanya menyentuh konfigurasi kamera pada world_builder.py; desain robot, arena, objek, RViz, dan navigasi tidak sengaja diubah.

Belum diuji dengan menjalankan Gazebo secara langsung. Setelah build dan launch, periksa apakah seluruh arena terlihat dan apakah tampilan kamera tidak terpotong.
