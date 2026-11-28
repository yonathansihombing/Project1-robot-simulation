# Perbaikan Tahap 16 — Status FINISH terkunci dan berhenti aman

## Masalah yang diperbaiki

Sebelumnya, ketika navigator berhasil mencapai `FINISHED`, `mission_manager` dapat mematikan `/mission/enable`. Pada siklus timer berikutnya, cabang `if not self.enabled` berpotensi mengganti fase `FINISHED` menjadi `WAITING_CAMERA`. Akibatnya status akhir dapat hanya terlihat sesaat dan hasil misi bergantung pada timing antar-node.

## Perbaikan

- Fase `FINISHED` sekarang menjadi status terminal yang terkunci.
- Navigator selalu mengirim `Twist` nol saat berada di `FINISHED`.
- Navigator tetap memublikasikan status akhir agar `mission_manager` dan `led_controller` dapat membacanya secara konsisten.
- Misi baru dapat dimulai lagi melalui siklus reset/enable baru; status akhir tidak berubah hanya karena motor dinonaktifkan.

## Validasi

Jalankan pemeriksaan sintaks dan tes offline:

```bash
python3 -m compileall -q src/project1_sim/project1_sim
python3 -m pytest src/project1_sim/test/test_camera_gate_safety_offline.py -q
python3 scripts/offline_validation.py --out docs/offline_validation_stage16.png
```

Tes offline bukan pengganti pengujian ROS 2 Jazzy + Gazebo Harmonic. Verifikasi di simulasi nyata dengan memantau `/navigation/status`, `/mission/state`, `/cmd_vel`, dan memastikan `state` tetap `FINISHED` serta kecepatan nol setelah robot mencapai FINISH.
