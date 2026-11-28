Tahap 3 — penghindaran rintangan lokal tanpa LiDAR

Perubahan:
- path_follower membangun titik rintangan lokal dari geometri bola gate, kotak, dan dinding pada field.yaml.
- Titik diproyeksikan ke frame base_link berdasarkan pose ground-truth Gazebo; tidak membutuhkan /scan.
- Titik rintangan digabung dengan point sensor bila suatu saat tersedia.
- Kecepatan maksimum diturunkan dan jarak perlambatan/pengaruh rintangan diperbesar.
- Waypoint, desain robot, lapangan, objek, dan overlay garis kamera tetap dari tahap sebelumnya.

Batasan penting:
Ini merupakan avoidance berbasis geometri lapangan yang diketahui (simulasi), bukan deteksi posisi objek dinamis dari citra kamera dan bukan replanning A* penuh. Objek yang dipindahkan manual di Gazebo tidak akan diikuti kecuali field.yaml diperbarui. Karena itu, lakukan uji simulasi; jangan anggap keselamatan/finish sudah terbukti hanya dari build.
