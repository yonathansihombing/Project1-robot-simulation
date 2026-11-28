# Tahap 14 — kontrol gerak halus dan guard obstacle

Perubahan:
- Hapus ambang berhenti/pivot pada error heading 78° dan 105° yang memutus gerak ketika target jalur berubah.
- Kembali ke hukum kecepatan heading AAS: kecepatan linear turun kontinu, dan kecepatan angular proporsional dibatasi oleh `max_w`.
- Ubah pengaman prediksi tabrakan dari horizon panjang tetap (sampai 0.45 m) ke jarak pengereman berbasis kecepatan dengan maksimum 0.18 m, agar belokan aman tidak memicu stop/replan berulang.
- Jika guard benar-benar aktif, hentikan maju segera; bila jalur baru ditemukan, robot tetap boleh berputar menghadap jalur baru. Jika planner gagal, berhenti penuh.
- Longgarkan slew-rate angular dan linear agar robot lebih responsif tetapi tetap membatasi perubahan per siklus.

Batas verifikasi: tes offline, parsing Python/YAML, dan arsip ZIP diperiksa. Simulasi ROS 2/Gazebo belum dijalankan pada lingkungan pembuat berkas, sehingga keberhasilan gerak aktual tetap perlu diuji di komputer pengguna.
