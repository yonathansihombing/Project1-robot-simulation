# Tahap 13 — Path following lebih mulus dan guard tidak menghentikan robot di celah gate

Perubahan pada tahap ini:

- Jalur A* diresample menjadi titik tracking rapat dan diberi smoothing Chaikin seperti pendekatan `aas_kel6`; hasil smoothing hanya dipakai jika semua sampel dan segmen tetap bebas tabrakan.
- Koridor gate tidak ikut dibengkokkan oleh smoothing. Jalur dari titik approach ke titik tengah gate lalu ke exit tetap lurus dan tepat pada koordinat gate yang sudah ada di `field.yaml`.
- Target pure-pursuit diinterpolasi sepanjang arc jalur, bukan melompat ke waypoint berikutnya. Ini mengurangi gerakan menyentak saat waypoint jarang.
- Pengaman gerak memprediksi lintasan melengkung dari perintah linear/angular aktual. Pengaman sebelumnya menguji garis lurus berdasarkan yaw saat ini, sehingga bisa menghentikan robot ketika sedang belok menghindari kotak.
- Saat melewati gate, pengaman menggunakan radius khusus gate target yang sama dengan A*, bukan radius rintangan penuh yang bisa membuat robot berhenti tepat di depan celah.
- Skrip validasi offline tidak lagi merujuk ke `track_line` yang sudah dihapus dari model lapangan.

## Verifikasi yang dilakukan

- Python AST parse: lulus.
- YAML parse: lulus.
- Tes offline terpilih: 26 passed.
- Simulasi kinematik offline: 10/10 gate, selesai sekitar 83.1 s, nol tabrakan, clearance minimum 8.8 cm, galat finish 7.8 cm pada konfigurasi validasi bawaan. Angka ini bukan hasil uji Gazebo/ROS 2.

Gazebo/ROS 2 tidak tersedia di lingkungan pengemasan ini, jadi gerakan real-time tetap perlu diverifikasi pada mesin pengguna. Tidak ada klaim bahwa perilaku runtime sudah sempurna sebelum pengujian tersebut.
