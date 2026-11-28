# Tahap 6 — Perbaikan keselamatan navigasi dan kamera

## Yang diubah
- `camera_gate_navigator.py`: jalur menuju gerbang kini memasukkan seluruh bola gerbang sebagai rintangan yang diperbesar sesuai lebar robot. Koridor pendekatan–tengah–keluar divalidasi titik demi titik terhadap bola, kotak, dan batas arena sebelum robot diizinkan mengikuti jalur.
- Pengaman lokal memeriksa area di depan robot pada beberapa titik, bukan hanya posisi pusat robot saat ini. Jika lintasan maju diprediksi terhalang, robot berhenti dan meminta perencanaan ulang.
- `camera_detector.py`: log startup sekarang mencantumkan topic gambar dan status GUI. Pesan watchdog menyebutkan topic kamera yang harus diperiksa. Downscale citra mempertahankan rasio aspek.
- `worlds/project1_field.sdf` disinkronkan kembali dengan `world_builder.py`, sehingga kamera pada world yang tersimpan konsisten dengan konfigurasi kamera aktif (640x640, FOV 1.05 rad, 10 Hz).
- Robot, arena, posisi kamera, dan geometri objek Project 1 tetap dipertahankan. Tidak ada LiDAR yang ditambahkan.

## Pemeriksaan yang dilakukan
- Python compile check: lulus untuk `camera_gate_navigator.py` dan `camera_detector.py`.
- Tes offline terpilih: 34 passed, 1 skipped.
- Tes ini tidak menjalankan Gazebo/ROS 2; gerak fisik simulasi tetap perlu diverifikasi di komputer pengguna.

## Diagnosis jika kamera tetap kosong
Di terminal kedua ketika simulasi hidup:
```bash
ros2 topic hz /overhead_camera/image_raw
ros2 topic hz /camera/detection_image
ros2 topic info /overhead_camera/image_raw
```
Jika topic pertama tidak mengirim pesan, masalahnya berada di sensor Gazebo/bridge, bukan pengolah gambar. Jika topic pertama aktif tetapi topic kedua tidak aktif, lihat error node `camera_detector`. Jika keduanya aktif tetapi panel RViz hitam, pastikan display Image di RViz menggunakan `/camera/detection_image`.

## Diagnosis navigasi
```bash
ros2 topic echo /navigation/status
ros2 topic echo /navigator/planned_path --once
ros2 topic echo /cmd_vel
```
Status `SAFE_STOP` atau `REPLANNING` berarti pengendali menahan robot karena pose/kamera/jalur tidak valid atau jalur dinilai terhalang. Jangan menonaktifkan pengaman untuk memaksa robot bergerak.
