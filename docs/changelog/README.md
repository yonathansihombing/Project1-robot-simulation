# Folder `docs/changelog/` — Riwayat Perbaikan & Pengembangan Bertahap

Seluruh berkas catatan perbaikan yang sebelumnya berada di direktori utama dikumpulkan rapi di folder ini agar susunan *repository* tetap bersih. Setiap berkas mencatat alasan perubahan, perbaikan *bug*, dan hasil verifikasi pada masing-masing tahap pengerjaan Project 1.

## Daftar Catatan Perubahan

| Berkas | Topik Utama yang Dibahas |
| :--- | :--- |
| [`PERUBAHAN_KAMERA_OVERHEAD.md`](PERUBAHAN_KAMERA_OVERHEAD.md) | Transisi arsitektur ke kamera *overhead* statis di atas arena dan eliminasi ketergantungan LiDAR. |
| [`PERUBAHAN_KAMERA_AAS_KEL6_TAHAP1.md`](PERUBAHAN_KAMERA_AAS_KEL6_TAHAP1.md) | Penempatan awal kamera *overhead* tegak lurus di pusat arena dengan HFOV `1.05 rad`. |
| [`PERBAIKAN_RVIZ_ROBOT.md`](PERBAIKAN_RVIZ_ROBOT.md) | Penyempurnaan tampilan model 3D robot dan sinkronisasi frame TF pada RViz2. |
| [`PERBAIKAN_NAVIGASI_TAHAP3.md`](PERBAIKAN_NAVIGASI_TAHAP3.md) | Pembangunan rintangan lokal berbasis geometri `field.yaml` tanpa sensor LiDAR. |
| [`INTEGRASI_AAS_KEL6_TAHAP4.md`](INTEGRASI_AAS_KEL6_TAHAP4.md) | Integrasi `camera_gate_navigator` sebagai pengendali tunggal `/cmd_vel` pada file *launch*. |
| [`PERBAIKAN_NAVIGASI_KAMERA_TAHAP5.md`](PERBAIKAN_NAVIGASI_KAMERA_TAHAP5.md) | Penambahan jendela visual *Project 1 - Overhead Camera* OpenCV serta optimasi laju deteksi warna. |
| [`PERBAIKAN_TAHAP6_AAS_LOGIC.md`](PERBAIKAN_TAHAP6_AAS_LOGIC.md) | Penyempurnaan keselamatan jalur navigasi A* dan validasi koridor aman antar-bola gerbang. |
| [`PERBAIKAN_TAHAP7_GERBANG_TETAP_DAN_NAV_AAS.md`](PERBAIKAN_TAHAP7_GERBANG_TETAP_DAN_NAV_AAS.md) | Kalibrasi proyeksi piksel ke koordinat dunia (*pinhole model*) serta kestabilan penanda gerbang. |
| [`PERBAIKAN_TAHAP9_GARIS_GATE_TIDAK_MELINTANG_RODA.md`](PERBAIKAN_TAHAP9_GARIS_GATE_TIDAK_MELINTANG_RODA.md) | Pemisahan garis visual gerbang RViz2 menjadi dua segmen bercelah agar tidak menimpa roda robot. |
| [`PERBAIKAN_TAHAP10_CELAH_GARIS_GATE_LEBIH_LEBAR.md`](PERBAIKAN_TAHAP10_CELAH_GARIS_GATE_LEBIH_LEBAR.md) | Pelebaran celah garis visual gerbang agar sesuai lebar lintasan roda robot. |
| [`PERBAIKAN_TAHAP11_ALUR_AAS_KEL6.md`](PERBAIKAN_TAHAP11_ALUR_AAS_KEL6.md) | Penyelarasan alur fase gerak robot dari `START`, 10 gerbang, kotak biru/hijau, hingga `FINISH`. |
| [`PERBAIKAN_TAHAP12_ROBOT_MULAI_DAN_GERAK_HALUS.md`](PERBAIKAN_TAHAP12_ROBOT_MULAI_DAN_GERAK_HALUS.md) | Penanganan kondisi awal agar robot langsung bergerak mulus dengan *interlock* pose `/ground_truth/odom`. |
| [`PERBAIKAN_TAHAP13_PATH_SMOOTH_DAN_GUARD_GATE.md`](PERBAIKAN_TAHAP13_PATH_SMOOTH_DAN_GUARD_GATE.md) | Perhalusan jalur *waypoints* dan penyesuaian *safety guard* saat robot berada tepat di celah gerbang. |
| [`PERBAIKAN_TAHAP14_KONTROL_GERAK_HALUS.md`](PERBAIKAN_TAHAP14_KONTROL_GERAK_HALUS.md) | Penghapusan ambang berhenti mendadak pada *heading error* besar agar belokan tetap mengalir halus. |
| [`PERBAIKAN_TAHAP15_DEADLOCK_STOP_RECOVERY.md`](PERBAIKAN_TAHAP15_DEADLOCK_STOP_RECOVERY.md) | Mekanisme pemulihan ketika robot mengalami hambatan gerak atau mendekati kondisi *deadlock*. |
| [`PERBAIKAN_TAHAP16_STATUS_FINISH_TERKUNCI.md`](PERBAIKAN_TAHAP16_STATUS_FINISH_TERKUNCI.md) | Penguncian status `FINISHED` dan kecepatan nol permanen setelah robot sukses *docking* di area `FINISH`. |
| [`PERBAIKAN_TAHAP17_ALUR_RVIZ_REALTIME_OBJEK_DAN_ANTI_SPIN.md`](PERBAIKAN_TAHAP17_ALUR_RVIZ_REALTIME_OBJEK_DAN_ANTI_SPIN.md) | Pembaruan skala arena ke `0.46`, sinkronisasi posisi objek *real-time* RViz2 & Gazebo, perbaikan ukuran boks LED belakang, dan kontrol anti-*spin*. |
