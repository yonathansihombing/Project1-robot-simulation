# Perbaikan Tahap 17 — Alur Navigasi RViz, Sinkronisasi Objek Real-Time Gazebo-RViz, dan Perbaikan Putaran Robot saat Deteksi Objek

Dokumen ini menjelaskan penyelesaian terhadap 3 permasalahan utama:
1. **Robot gerak tidak sesuai alur di RViz**
2. **Saat objek dipindahkan di Gazebo, di RViz tidak mengikuti secara real-time**
3. **Robot masih berputar-putar saat deteksi objek menyalakan LED**

---

## 1. Penyebab Masalah & Solusi yang Diterapkan

### Masalah 1: Robot gerak tidak sesuai alur di RViz
* **Penyebab**:
  - `camera_gate_navigator` sebelumnya menggunakan pemilihan gerbang terdekat acak (`_select_gate` dengan heuristik jarak Euclidean + heading), sehingga urutan gerbang melompat (misalnya dari G1 langsung memotong ke G4).
  - Selain itu, perencana rute A* membuat garis lurus memotong diagonal lapangan tanpa mengikuti kontur lintasan balap (`field.waypoints`) yang ditampilkan sebagai titik oranye di RViz.
* **Solusi**:
  - Mengintegrasikan pelacakan lintasan `WaypointPath` berdasarkan 56 waypoint resmi dari `field.yaml`.
  - Urutan gerbang dikunci secara sekuensial (Gate 1 -> Gate 2 -> ... -> Gate 10).
  - Robot mengikuti lengkungan sirkuit balap secara mulus menggunakan algoritma pure-pursuit dengan lookahead dinamis, memastikan jalur `/navigator/planned_path` persis menyatu dengan alur yang terlihat di RViz.

### Masalah 2: Saat objek dipindahkan di Gazebo, di RViz tidak mengikuti real-time
* **Penyebab**:
  - Pada `config/bridge.yaml`, belum ada jembatan data antara pose entitas Gazebo (`gz.msgs.Pose_V`) ke ROS 2.
  - Pada `rviz_markers.py`, marker hanya dipublikasikan sekali saat node pertama kali aktif (`publish_static()`). Marker kotak dan bola gerbang tidak pernah memperbarui koordinatnya saat model dipindahkan di antarmuka Gazebo Sim.
  - Pada `camera_detector.py`, garis gerbang digambar menggunakan koordinat referensi statis bukan titik kontur/blob aktual.
  - Pada `led_controller.py`, koordinat kotak bersifat hardcoded dari parameter YAML.
* **Solusi**:
  - Menambahkan jembatan `ros_gz_bridge` untuk topik pose dinamis Gazebo:
    - `/gazebo/model_poses` <- `/world/p1_world/dynamic_pose/info` (`tf2_msgs/msg/TFMessage`)
    - `/world/p1_world/pose/info` (`tf2_msgs/msg/TFMessage`)
  - Menambahkan publikasi pose objek visual real-time pada `/camera/objects` oleh `camera_detector.py` menggunakan proyeksi pinhole kamera overhead.
  - Mengubah `rviz_markers.py` agar berlangganan pose real-time dan secara kontinu (timer 5 Hz) memperbarui marker `boxes` dan `gates` di `/field/markers`. Saat model digeser dengan gizmo di Gazebo, marker di RViz langsung berpindah seketika secara real-time.
  - Mengubah `led_controller.py` agar memperbarui target koordinat kotak biru dan hijau secara real-time dari data pergerakan objek Gazebo.

### Masalah 3: Robot berputar-putar saat deteksi objek menyalakan LED
* **Penyebab**:
  - Saat robot mendekati kotak misi biru/hijau, `led_controller` menyalakan LED karena jarak ke kotak <= 0.60 m.
  - Namun pada saat yang sama di `camera_gate_navigator`, rintangan kotak diinflasi sebesar `robot_half_width + 0.15 m`. Hal ini memicu guard `too_close` (`inside_inflated_box_clearance` atau `predicted_arc_blocked`) yang memaksa `v = 0.0`.
  - Karena `v = 0.0`, robot tidak pernah mencapai toleransi tujuan (`dist_goal < goal_tol`), sehingga status selesai tidak tercapai.
  - Akibatnya logika recovery jalan buntu mengaktifkan `w = turn_sign * max(0.25, min(0.7, abs(float(w))))`, yang menyebabkan robot berputar-putar di tempat tanpa henti sambil menyalakan LED.
* **Solusi**:
  - Menambahkan fase khusus `INSPECT_BLUE` dan `INSPECT_GREEN` pada `camera_gate_navigator`.
  - Saat robot berada di samping kotak (jarak <= 0.65 m atau deteksi kamera/LED aktif), robot memperlambat kecepatan dan **berhenti stabil di tempat** (`v = 0.0, w = 0.0`) selama jeda inspeksi (`inspect_hold_time = 1.5 detik`).
  - Tidak ada perintah angular `w` (tidak ada putaran). LED menyala stabil dan jelas.
  - Setelah 1.5 detik, target objek ditandai selesai (`objects_done.add(...)`), lalu robot melanjutkan gerakan maju mengikuti alur lintasan ke target berikutnya secara mulus.

---

## 2. File yang Diubah
1. `src/project1_sim/config/bridge.yaml`: Menambahkan bridge `Pose_V` -> `TFMessage` untuk pose model Gazebo.
2. `src/project1_sim/project1_sim/rviz_markers.py`: Menambahkan sinkronisasi real-time marker lapangan via TF dan topik `/camera/objects`.
3. `src/project1_sim/project1_sim/camera_detector.py`: Memproyeksikan kontur objek ke koordinat dunia dan menerbitkannya ke `/camera/objects`.
4. `src/project1_sim/project1_sim/led_controller.py`: Memperbarui posisi kotak secara real-time jika kotak digeser di Gazebo.
5. `src/project1_sim/project1_sim/camera_gate_navigator.py`: Mengikuti alur 56 waypoint RViz, navigasi gerbang sekuensial 1-10, inspeksi objek tanpa putaran, dan mencapai FINISH.

---

## 3. Cara Menjalankan Ulang Simulasi
Buka terminal di workspace ROS 2 Jazzy:

```bash
cd ~/project1_robot_simulation   # atau path workspace Anda
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch project1_sim simulation.launch.py
```
