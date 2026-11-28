# Folder `src/` — Kode Sumber Paket ROS 2 (`project1_description` & `project1_sim`)

Folder ini merupakan direktori kode inti *workspace* ROS 2 Jazzy yang berisi deskripsi fisik robot 3D serta seluruh logika persepsi, navigasi, kontrol LED, visualisasi RViz2, dan dunia simulasi Gazebo Harmonic.

## Pembagian Paket

| Paket | Tipe Build | Isi & Tanggung Jawab |
| :--- | :--- | :--- |
| [`project1_description/`](project1_description/) | `ament_cmake` | Berisi berkas URDF/Xacro robot (`urdf/p1_robot.urdf.xacro`) lengkap dengan rangka 3 plat kayu, 8 *standoff*, roda *differential drive* + *caster*, sensor IMU, *marker* ArUco `DICT_6X6_50` ID 23, serta rumah LED RGB dengan mekanisme *slider* prismatik. |
| [`project1_sim/`](project1_sim/) | `ament_python` | Berisi *launch file* utama (`launch/simulation.launch.py`), konfigurasi arena & jembatan (`config/params.yaml`, `field.yaml`, `bridge.yaml`), model SDF bola/kotak (`models/`), peta arena (`worlds/project1_field.sdf`), profil RViz2 (`rviz/project1.rviz`), seluruh *node* kontrol & modul inti Python (`project1_sim/`), serta paket pengujian (`test/`). |
