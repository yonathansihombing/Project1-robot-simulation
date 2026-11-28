# Tahap 7 — garis gerbang tetap dan navigasi lebih sesuai AAS

## Perubahan
- Kalibrasi pixel-ke-world memakai model pinhole, HFOV 1.05 rad, tinggi kamera 2.935 m, dan tinggi bola.
- Kamera hanya menerima pasangan merah-hijau yang sesuai jarak gate dan dekat dengan kedua posisi gate yang ada di field.yaml; deteksi palsu tidak boleh menggeser koordinat gerbang ke arah robot/roda.
- Garis gate visual di gambar kamera hanya memasangkan bola pada jarak piksel sesuai gap gate.
- Planner memakai radius obstacle gate target khusus seperti AAS, sementara gate lain dan kotak diberi margin footprint robot.
- Path A* dari posisi robot ke target disembunyikan di RViz secara default. Garis kuning /field/markers tetap menghubungkan bola merah dan hijau tiap gate, tidak ikut bergerak bersama robot. Path A* tetap dipublish dan bisa diaktifkan manual bila dibutuhkan.
- LiDAR tidak ditambahkan. Robot pose berasal dari ground truth simulator; itu feedback posisi simulasi, bukan sensor jarak.

## Catatan verifikasi
Validasi dilakukan secara offline (sintaks Python, YAML, tes paket). Belum ada eksekusi Gazebo pada lingkungan pembuat ZIP, sehingga keberhasilan bebas tabrakan wajib diverifikasi saat dijalankan di Ubuntu.

- Titik approach dan exit gerbang diubah dari 0.23 m menjadi 0.12 m mengikuti `gate_approach` pada AAS. Pemeriksaan geometri offline menunjukkan koridor 10 gate lolos dengan 0.12 m, sedangkan 0.23 m memotong area aman gate tetangga pada gate 1–3, 8–9.
