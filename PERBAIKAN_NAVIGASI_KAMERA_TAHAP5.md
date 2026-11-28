# Perbaikan kamera dan navigasi kamera-only — tahap 5

## Perubahan
- Menambahkan jendela OpenCV `Project 1 - Overhead Camera` yang menampilkan feed kamera langsung. Preview diperbarui setiap frame kamera (target 10 Hz), sedangkan deteksi warna tetap dibatasi agar tidak membebani CPU.
- `/camera/detection_image` sekarang dipublikasikan saat deteksi diproses, tidak hanya ketika ada subscriber.
- Navigator tidak lagi menunggu tiga pasangan gerbang terdeteksi sekaligus; satu pasangan valid cukup untuk mengizinkan navigasi sambil mempertahankan posisi awal gerbang lain sebagai prior.
- Menolak update posisi kotak dari blob yang terlalu jauh dari lokasi kotak yang dikenal, agar salah deteksi warna tidak menggeser peta rintangan.
- Mengganti kontrol lintasan menjadi pure-pursuit dengan interpolasi titik lookahead di sepanjang jalur A*, sehingga robot tidak langsung memotong sudut antara waypoint yang berjauhan.
- Menambahkan pemeriksaan kedekatan rintangan dan replan bila posisi kotak berubah dari deteksi kamera.
- Menjaga robot berhenti bila posisi robot tidak valid atau belum ada deteksi gerbang dari kamera. Tidak ada node LiDAR yang diluncurkan.

## Verifikasi
- `python -m compileall` berhasil.
- Tes offline terpilih: 36 passed.
- ZIP telah diuji integritasnya.
- Belum diuji dengan ROS 2 Jazzy + Gazebo Harmonic langsung; performa GUI dan gerak robot perlu diverifikasi pada mesin pengguna.

## Menjalankan
Dari workspace hasil ekstrak:

```bash
source /opt/ros/jazzy/setup.bash
rm -rf build install log
colcon build --symlink-install
source install/setup.bash
ros2 launch project1_sim simulation.launch.py
```

Jika jendela kamera tidak terbuka, pastikan terminal GUI memiliki variabel `DISPLAY` dan OpenCV GUI tersedia. Untuk melihat feed melalui ROS, topic yang relevan adalah `/overhead_camera/image_raw` dan `/camera/detection_image`.
