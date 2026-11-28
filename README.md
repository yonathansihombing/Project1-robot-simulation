# Project 1 — Simulasi Arsitektur Robot Cerdas (`ROS 2 Jazzy` + `Gazebo Harmonic` + `RViz2`)

> **Mata Kuliah:** Arsitektur Sistem Robot Cerdas (`RET502`)  
> **Program Studi:** Teknologi Rekayasa Robotika — Politeknik Negeri Batam (2026)  
> **Video Demonstrasi (Google Drive):** [Tonton Rekaman Simulasi Gazebo & RViz2](https://drive.google.com/drive/folders/15DaAY3r7aPBfFMXxS2hIB_A_gsBBi-_L?usp=sharing)  
> **Dokumen Laporan:** [Laporan PDF](Laporan_Project1_Arsitektur_Sistem_Robot_Cerdas_RET502.pdf) · [Laporan DOCX](Laporan_Project1_Arsitektur_Sistem_Robot_Cerdas_RET502.docx)

---

## Anggota Kelompok

| No. | Nama Lengkap | NIM |
| :---: | :--- | :---: |
| 1 | **Yonatan Andreas** | `4222411028` |
| 2 | **Walter Frederik B.M** | `4222411020` |
| 3 | **Rachmat Cahyo Gustino** | `4222411004` |

---

## Panduan Isi Folder & Berkas *(Baca Sebelum Membuka Folder)*

Agar pembaca dapat langsung memahami fungsi setiap bagian tanpa harus membuka folder satu per satu, berikut ringkasan isi *repository* ini:

| Folder / Berkas | Kegunaan & Isi Utama |
| :--- | :--- |
| **[`src/`](src/)** | **Kode Inti ROS 2 Jazzy**: berisi paket deskripsi 3D robot [`project1_description`](src/project1_description/) (`urdf/p1_robot.urdf.xacro`) dan paket utama simulasi [`project1_sim`](src/project1_sim/) (node navigasi A*, deteksi kamera *overhead*, kontrol LED RGB, penanda RViz2, *world* Gazebo, konfigurasi `params.yaml` / `field.yaml` / `bridge.yaml`, dan *unit test*). |
| **[`docs/`](docs/)** | **Pusat Dokumentasi, Gambar Demo, & Riwayat Perbaikan**: mencakup subfolder [`images/`](docs/images/) (tangkapan layar Gazebo, RViz2, LED RGB, diagram arsitektur, grafik lintasan), [`changelog/`](docs/changelog/) (arsip lengkap **17 berkas `.md`** catatan perbaikan bertahap agar direktori utama tetap bersih), [`reference/`](docs/reference/) (gambar referensi lintasan awal), serta plot validasi `offline_validation*.png`. |
| **[`scripts/`](scripts/)** | **Skrip Siap Pakai (Ubuntu/ROS 2)**: kumpulan utilitas untuk instalasi dependensi (`install_dependencies.sh`), kompilasi *workspace* (`build.sh`), menjalankan simulasi lengkap (`run_simulation.sh`), mengecek topik/node aktif (`check_system.sh`), dan validasi *offline* (`offline_validation.py`). |
| **[`tools/`](tools/)** | **Alat Bantu Peta Arena**: skrip [`digitize_field.py`](tools/digitize_field.py) untuk mengubah gambar lintasan referensi menjadi koordinat terstruktur pada `config/field.yaml`. |
| **[`DEPENDENCIES.md`](DEPENDENCIES.md)** | Daftar versi OS (`Ubuntu 24.04`), `ROS 2 Jazzy`, `Gazebo Harmonic`, paket `apt`, dan pustaka Python yang diperlukan. |
| **[`Laporan_..._RET502.pdf`](Laporan_Project1_Arsitektur_Sistem_Robot_Cerdas_RET502.pdf)** / **[`.docx`](Laporan_Project1_Arsitektur_Sistem_Robot_Cerdas_RET502.docx)** | Dokumen **Laporan Resmi Project 1** format kertas HVS A4 (PDF siap baca & DOCX siap sunting). |

---

## Gambaran Umum Proyek

Proyek ini membangun simulasi lengkap robot beroda *differential drive* otonom menggunakan **ROS 2 Jazzy Jalisco**, **Gazebo Harmonic**, dan **RViz2** pada sistem operasi **Ubuntu 24.04 LTS**. Robot ditempatkan pada arena lintasan berskala **`13,8 × 13,8 meter`** (`field_scale = 0,46`) dan bertugas menjalankan misi otonom penuh dari titik awal hingga terparkir stabil (*docking*) di area akhir:

1. **Berangkat dari Area `START`** di sisi kiri-bawah arena setelah seluruh sensor dan topik kamera dinyatakan siap.
2. **Melintasi 10 Gerbang Berurutan** (masing-masing diapit pasangan bola **hijau** dan **merah**) tepat melewati bagian tengah celah tanpa menyentuh pembatas.
3. **Menghindari Rintangan Kotak Berwarna (`box_blue` & `box_green`)** serta menyusuri koridor tengah di antara keduanya berdasarkan posisi *real-time* dari kamera *overhead* dan status Gazebo.
4. **Menyalakan Indikator LED RGB di Boks Belakang Robot** secara fisik (mekanisme *slider* naik) sesuai kondisi sekitar:
   - **LED Biru menyala** ketika robot berada pada radius aman dekat kotak biru (`proximity_radius <= 1,35 m`), lalu berhenti sejenak menginspeksi sebelum melanjutkan jalur.
   - **LED Hijau menyala** ketika robot mendekati kotak hijau (`proximity_radius <= 1,35 m`).
   - **LED Merah menyala** saat robot selesai melakukan *docking* di zona `FINISH` dan seluruh kecepatan terkunci nol (`v = 0, ω = 0`).
5. **Visualisasi Pergerakan Real-Time di RViz2**, menampilkan model 3D robot, transformasi TF (`map → odom → base_link`), lintasan aktual, 10 garis gerbang, rintangan, progres gerbang, serta status misi dan LED secara langsung.

---

## Dokumentasi Hasil Simulasi & Demonstrasi

### 1. Eksekusi Terpadu Gazebo Sim, Kamera Overhead, dan RViz2

Saat melintasi rangkaian gerbang atas (Gerbang 4–7), robot dipantau serentak melalui jendela **Gazebo Harmonic** (fisika 3D), **Kamera Overhead OpenCV** (`GATE PAIRS: 10`), dan **RViz2** (lintasan aktual berwarna merah tepat melalui tengah celah setiap gerbang).

![Simulasi Gerbang di Gazebo, Kamera Overhead, dan RViz2](docs/images/simulasi_gerbang.png)

### 2. Pembuktian Respons Indikator LED RGB (Biru, Hijau, Merah)

Boks merah di bagian belakang robot menyimpan tiga indikator LED RGB yang tersembunyi penuh (`-0,01 m`) saat tidak aktif dan naik ke permukaan (`+0,15 m`) melalui `JointPositionController` sesuai objek yang sedang dihadapi robot:

![Bukti Respons LED Biru, Hijau, dan Merah](docs/images/led_panel_proof.png)

### 3. Kondisi Docking di Zona `FINISH` & Kurva Lintasan Validasi

Setelah melewati gerbang ke-10 dan koridor antara kotak biru dan hijau, robot memposisikan diri di penanda magenta `FINISH`, mengunci fase `FINISHED`, serta menyalakan **LED Merah**. Seluruh lintasan tervalidasi menyelesaikan **10/10 gerbang** dalam waktu simulasi sekitar **57,6 detik** tanpa satu pun tabrakan.

| Kondisi Selesai di Zona Finish | Profil Lintasan & Zona Aktivasi LED |
| :---: | :---: |
| ![Kondisi Finish](docs/images/simulasi_finish.png) | ![Grafik Lintasan Validasi](docs/images/grafik_lintasan_validasi.png) |

> **Rekaman Video Demo Lengkap:**  
> Silakan buka folder Google Drive berikut untuk melihat video berjalannya simulasi dari `START` hingga `FINISH`:  
> **https://drive.google.com/drive/folders/15DaAY3r7aPBfFMXxS2hIB_A_gsBBi-_L?usp=sharing**

---

## Arsitektur Sistem (`ROS 2 Jazzy` ↔ `Gazebo Harmonic`)

Komunikasi antara simulator fisika Gazebo Harmonic dan *node* kendali ROS 2 Jazzy ditangani oleh `ros_gz_bridge` (`config/bridge.yaml`) tanpa paket pesan kustom yang rumit—data status terstruktur dikirim melalui JSON string pada topik standar agar ringan dan mudah diinspeksi.

![Diagram Arsitektur Sistem](docs/images/diagram_arsitektur.png)

### Daftar Node ROS 2 Aktif (`simulation.launch.py`)

| Node | Paket / Skrip | Tugas Utama |
| :--- | :--- | :--- |
| `parameter_bridge` | `ros_gz_bridge` | Menjembatani `/clock`, `/cmd_vel`, `/imu`, `/joint_states`, `/overhead_camera/image_raw`, `/ground_truth/odom`, pose Gazebo, dan perintah slider `/led/{blue,green,red}/cmd_pos`. |
| `robot_state_publisher` | `robot_state_publisher` | Mempublikasikan model URDF robot (`/robot_description`) serta transformasi rangka mekanik dan sendi roda ke TF. |
| `ground_truth_tf` | `project1_sim/ground_truth_tf.py` | Menyiarkan transformasi `map → odom → base_link` secara *real-time* mengikuti pose Gazebo agar model robot di RViz2 identik dengan Gazebo. |
| `camera_detector` | `project1_sim/camera_detector.py` | Mengolah citra `/overhead_camera/image_raw` memakai tapis HSV OpenCV + validasi bentuk kontur (`solidity`, `extent`, `aspect ratio`) untuk mendeteksi kotak biru/hijau dan menerbitkan gambar debug `/camera/detection_image`. |
| `camera_gate_navigator` | `project1_sim/camera_gate_navigator.py` | Perencana jalur A* pada grid resolusi `0,14 m` + perhalusan lintasan *Chaikin*; menavigasi fase `TO_GATE → TO_BLUE → TO_BOX_MID → TO_GREEN → TO_FINISH` serta memacu `/cmd_vel`. |
| `led_controller` | `project1_sim/led_controller.py` | Memantau jarak pusat robot terhadap permukaan kotak (`_rect_distance <= 1,35 m`) dan status misi pada `20 Hz` untuk menaikkan/menurunkan slider LED Biru, Hijau, atau Merah. |
| `mission_manager` | `project1_sim/mission_manager.py` | Mengelola *state machine* misi (`WAITING → START → NAVIGATING → OBSTACLE_AVOIDANCE → OBJECT_DETECTED → FINISHED / SAFE_STOP`) serta mencatat statistik keberhasilan melewati 10 gerbang. |
| `rviz_markers` | `project1_sim/rviz_markers.py` | Mempublikasikan penanda lapangan (`/field/markers`) dan status misi dinamis (`/mission/markers`) beserta garis koridor dan teks status LED di RViz2. |

### Ringkasan Topik Utama

| Topik ROS 2 | Tipe Pesan | Arah / Keterangan |
| :--- | :--- | :--- |
| `/overhead_camera/image_raw` | `sensor_msgs/Image` | Citra arena penuh dari kamera *overhead* (`camera_height: 12,22 m`, `HFOV: 1,05 rad`) |
| `/camera/detection` & `/camera/detection_image` | `String` (JSON) / `Image` | Status deteksi kotak & *overlay* OpenCV untuk panel RViz2 |
| `/ground_truth/odom` & `/imu` | `Odometry` / `Imu` | Umpan balik pose presisi dan orientasi IMU robot dari Gazebo |
| `/gazebo/model_poses` | `tf2_msgs/TFMessage` | Sinkronisasi posisi objek kotak/gerbang secara *real-time* |
| `/cmd_vel` | `geometry_msgs/Twist` | Perintah kecepatan linear (`max_v = 0,80 m/s`) dan angular (`max_w = 1,8 rad/s`) ke `DiffDrive` |
| `/led/{blue,green,red}/cmd_pos` | `std_msgs/Float64` | Aktuasi fisik posisi indikator LED (`-0,01 m` mati, `0,15 m` menyala) |
| `/mission/state` & `/navigation/status` | `std_msgs/String` | Status *state machine*, progres gerbang, jarak aman, dan kondisi *docking* |

---

## Desain Fisik & Parameter Robot (`p1_robot.urdf.xacro`)

Model 3D robot disusun menggunakan **Xacro** dengan faktor skala **`robot_scale = 5,0`** agar proporsional terhadap arena `13,8 × 13,8 m` dan terlihat jelas oleh kamera *overhead*:

* **Rangka 3 Tingkat (MDF/Kayu):** Plat bawah (`0,90 × 0,70 m`), plat tengah berlekuk depan (*notch*), dan plat atas persegi (`0,775 × 0,775 m`) yang disatukan oleh **8 tiang *standoff* hitam**.
* **Sistem Penggerak:** Dua roda *differential drive* berdiameter `0,45 m` (`wheel_radius = 0,225 m`, `wheel_separation = 1,10 m`, `1024 ticks/rev`), motor DC kuning, serta dua roda *caster* belakang untuk keseimbangan.
* **Elektronik & Sensor:** Modul mikrokontroler pada plat tengah, *motor driver* L298N, paket baterai merah pada plat bawah, sensor **IMU (`imu_link`)**, dan **Marker ArUco (`DICT_6X6_50`, ID `23`)** di seluruh permukaan plat atas untuk identifikasi arah gerak robot dari kamera *overhead*.
* **Rumah LED Belakang:** Bracket huruf-L berwarna biru langit menopang kotak merah (`led_housing_link`) berisi tiga bohlam silinder RGB (`led_blue_link`, `led_green_link`, `led_red_link`) pada *prismatic joint*.

---

## Struktur Repository

```text
Project1-robot-simulation/
├── README.md                                                 # Dokumentasi utama proyek
├── DEPENDENCIES.md                                           # Rincian paket Ubuntu 24.04 & ROS 2 Jazzy
├── Laporan_Project1_Arsitektur_Sistem_Robot_Cerdas_RET502.pdf # Laporan resmi Project 1 (PDF)
├── Laporan_Project1_Arsitektur_Sistem_Robot_Cerdas_RET502.docx# Laporan resmi Project 1 (DOCX A4)
├── docs/                                                     # Dokumentasi visual, referensi, & arsip changelog
│   ├── README.md                                             # Penjelasan isi folder docs/
│   ├── images/                                               # Diagram arsitektur, screenshot Gazebo/RViz2, & bukti LED RGB
│   ├── changelog/                                            # 17 berkas riwayat perbaikan bertahap + indeks README.md
│   └── reference/                                            # Gambar referensi lintasan arena
├── scripts/                                                  # Skrip instalasi, build, eksekusi, & uji cepat
│   ├── README.md                                             # Penjelasan cara pakai setiap skrip
│   ├── install_dependencies.sh                               # Instalasi paket apt ROS 2 & Gazebo Harmonic
│   ├── build.sh                                              # Build workspace via colcon
│   ├── run_simulation.sh                                     # Peluncur cepat simulasi penuh
│   ├── check_system.sh                                       # Cek cepat node, topik, dan TF aktif
│   ├── offline_validation.py                                 # Validasi trajektori tertutup 2D
│   └── test_detection_static.py                              # Uji deteksi warna OpenCV pada citra statis
├── tools/                                                    # Alat digitalisasi peta arena
│   ├── README.md                                             # Penjelasan utilitas digitize_field.py
│   └── digitize_field.py                                     # Pembangkit koordinat field.yaml dari gambar
└── src/                                                      # Kode sumber paket ROS 2 Jazzy
    ├── README.md                                             # Ringkasan paket project1_description & project1_sim
    ├── project1_description/
    │   └── urdf/p1_robot.urdf.xacro                          # Model 3D robot + IMU + LED RGB + DiffDrive
    └── project1_sim/
        ├── config/                                           # params.yaml, field.yaml, bridge.yaml
        ├── launch/simulation.launch.py                       # Launch file terpadu Gazebo + ROS 2 + RViz2
        ├── models/                                           # Model SDF mandiri (bola gerbang & kotak)
        ├── worlds/project1_field.sdf                         # World SDF arena skala 0.46
        ├── rviz/project1.rviz                                # Konfigurasi tampilan RViz2
        ├── project1_sim/                                     # Node ROS 2 & modul core Python murni
        └── test/                                             # Suite pengujian unit & verifikasi
```

---

## Cara Instalasi, Build, dan Menjalankan Simulasi

### Prasyarat Sistem
* **OS:** Ubuntu 24.04 LTS (Noble Numbat)
* **ROS 2:** Jazzy Jalisco
* **Simulator:** Gazebo Harmonic (`gz-sim 8`, paket `ros-jazzy-ros-gz`)
* Detail lengkap paket tersedia di [DEPENDENCIES.md](DEPENDENCIES.md).

### 1. Clone Repository & Instal Dependensi
```bash
git clone https://github.com/yonathansihombing/Project1-robot-simulation.git
cd Project1-robot-simulation
chmod +x scripts/*.sh
./scripts/install_dependencies.sh
```

### 2. Build Workspace
```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

### 3. Jalankan Simulasi Lengkap (Gazebo + Navigator + Kamera + RViz2)
```bash
ros2 launch project1_sim simulation.launch.py
```
Atau menggunakan skrip pintasan:
```bash
./scripts/run_simulation.sh
```

**Opsi Argumen Launch Tambahan:**
```bash
# Menjalankan tanpa GUI Gazebo (mode headless untuk perangkat grafis terbatas)
ros2 launch project1_sim simulation.launch.py headless:=true

# Menyesuaikan skala arena secara dinamis (otomatis menghitung ulang tinggi kamera overhead)
ros2 launch project1_sim simulation.launch.py field_scale:=0.46 rviz:=true start_delay:=2.0
```

### 4. Memantau Sistem Saat Berjalan (Terminal Terpisah)
```bash
source install/setup.bash
./scripts/check_system.sh                  # Mengecek seluruh node & topik aktif
ros2 topic echo /mission/state             # Memantau fase misi (WAITING -> NAVIGATING -> FINISHED)
ros2 topic echo /navigation/status         # Memantau progres gerbang & target fase navigasi
ros2 topic echo /led/blue/status           # Memantau status LED indikator
ros2 topic echo /camera/detection/summary  # Ringkasan deteksi objek dari kamera overhead
```

---

## Ringkasan Hasil Pengujian & Verifikasi

| Aspek Pengujian | Metode / Perintah | Hasil |
| :--- | :--- | :--- |
| **Pengujian Unit Logika Inti** | 9 modul uji Python (`test_detection`, `test_field`, `test_odometry`, `test_navigation`, `test_led_logic`, `test_mission`, `test_localization`, `test_camera_gate_safety_offline`, `test_finish_terminal_guard`) | **51/51 skenario LULUS** (`0 gagal`) |
| **Konsistensi World SDF, Bridge, & URDF** | Validasi XML Xacro, kecocokan topik `bridge.yaml`, penskalaan arena `0,46`, serta seluruh joint/link Gazebo Harmonic | **5/5 pengecekan LULUS** |
| **Navigasi 10 Gerbang & Koridor Kotak** | Simulasi terpadu Gazebo Harmonic + Kamera Overhead + RViz2 | **10/10 gerbang terlewati mulus** (`~57,6 detik`, bebas tabrakan) |
| **Indikator LED RGB & Docking Finish** | Pengujian jarak dekat pada Gazebo + pemantauan topik `/mission/state` | **LED Biru, Hijau, & Merah aktif tepat**; robot terparkir stabil pada status `FINISHED` |

---

## Lisensi & Atribusi

Kode paket `project1_sim` dan `project1_description` disusun untuk keperluan akademik mata kuliah **Arsitektur Sistem Robot Cerdas (RET502)** di **Politeknik Negeri Batam** dengan lisensi `Apache-2.0`.
