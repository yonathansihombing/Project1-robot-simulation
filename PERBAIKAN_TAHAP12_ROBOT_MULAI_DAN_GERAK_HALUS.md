# Perbaikan Tahap 12 — robot tidak diam dan gerakan lebih halus

## Perubahan
- Navigasi tidak lagi berhenti permanen hanya karena pasangan warna gate tidak lolos proyeksi piksel kamera. Geometri gate dan kotak sudah ditentukan di `field.yaml`; pose tetap harus segar dari `/ground_truth/odom` sebagai interlock keselamatan simulasi.
- `mission_manager.require_camera` disetel `false` supaya timer mulai misi tidak terkunci pada deteksi warna kamera. Node `camera_detector` tetap aktif untuk deteksi objek/LED.
- Kontrol jalur: mengurangi kecepatan dan memutar di tempat saat target waypoint berada jauh dari arah depan, membatasi saturasi angular, serta membatasi perubahan perintah linear/angular per siklus agar gerak tidak berosilasi.
- Tidak mengubah desain world Project 1, ukuran arena, posisi gate/box, atau model robot.

## Validasi yang dilakukan
- Semua file Python lolos `ast.parse`.
- Semua YAML lolos parsing.
- Tes offline terkait gate/field/detection/mission: 26 passed.
- ROS 2 dan Gazebo tidak tersedia di lingkungan ini; belum ada uji runtime end-to-end. Perilaku final harus dikonfirmasi saat dijalankan pada mesin ROS 2 Jazzy.
