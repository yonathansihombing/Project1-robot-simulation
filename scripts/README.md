# Folder `scripts/` — Skrip Otomasi Instalasi, Build, Eksekusi, & Pengujian

Folder ini berisi skrip Bash dan Python untuk mempermudah pengoperasian simulasi Project 1 pada **Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic** tanpa harus mengetik perintah panjang berulang kali.

## Daftar Skrip & Cara Penggunaan

| Berkas | Fungsi Utama | Cara Menjalankan |
| :--- | :--- | :--- |
| [`install_dependencies.sh`](install_dependencies.sh) | Memasang seluruh paket `apt` ROS 2 Jazzy, `ros_gz`, `xacro`, `rviz2`, OpenCV, PyYAML, dan pytest. | `chmod +x scripts/*.sh && ./scripts/install_dependencies.sh` |
| [`build.sh`](build.sh) | Melakukan kompilasi *workspace* ROS 2 (`colcon build --symlink-install`). | `./scripts/build.sh` |
| [`run_simulation.sh`](run_simulation.sh) | Menjalankan Gazebo Harmonic, kamera *overhead*, navigator, kontrol LED, dan RViz2 dalam satu perintah. | `./scripts/run_simulation.sh` *(opsional: `headless:=true`)* |
| [`check_system.sh`](check_system.sh) | Memeriksa daftar *node*, *topik*, pohon TF, dan laju data saat simulasi sedang aktif. | `./scripts/check_system.sh` *(jalankan di terminal kedua)* |
| [`offline_validation.py`](offline_validation.py) | Menguji algoritma perencanaan jalur dan misi secara *offline* (kinematik 2D tanpa perlu Gazebo). | `python3 scripts/offline_validation.py` |
| [`test_detection_static.py`](test_detection_static.py) | Utilitas uji mandiri deteksi warna HSV OpenCV pada berkas gambar statis atau kamera *webcam*. | `python3 scripts/test_detection_static.py foto.png` |
