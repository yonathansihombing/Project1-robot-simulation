# Dependensi Project 1

## Kombinasi versi (dipilih karena pasangan resmi)
| Komponen | Versi |
|---|---|
| OS | Ubuntu 24.04 LTS (Noble) |
| ROS 2 | **Jazzy Jalisco** |
| Gazebo | **Gazebo Harmonic** (gz-sim 8, pasangan resmi ROS 2 Jazzy) |
| Jembatan | `ros_gz_sim`, `ros_gz_bridge` (paket `ros-jazzy-ros-gz`) |
| Python | 3.12 (bawaan Ubuntu 24.04) |

Plugin Gazebo yang dipakai (semua API Harmonic, nama `gz-sim-*-system`, **bukan** `ignition`/`gazebo_ros`):
`DiffDrive`, `JointStatePublisher`, `JointPositionController`, `OdometryPublisher`, `Physics`, `UserCommands`,
`SceneBroadcaster`, `Sensors` (ogre2; sensor `camera` dan `gpu_lidar`).

## Paket apt
```
ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-xacro ros-jazzy-robot-state-publisher ros-jazzy-tf2-ros
ros-jazzy-rviz2 python3-opencv python3-numpy python3-yaml python3-colcon-common-extensions python3-pytest
```
Jalankan `scripts/install_dependencies.sh` (asumsi apt repository ROS 2 sudah ditambahkan, lihat
https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html).

## Tidak dibutuhkan
* `cv_bridge` (konversi citra dilakukan langsung dengan numpy), `ros2_control`/`gz_ros2_control`
  (gerak memakai plugin `DiffDrive` bawaan Gazebo; lihat README bagian "Keputusan desain").
* GPU khusus: Gazebo dengan ogre2 butuh OpenGL 3.3+. Pada mesin tanpa GPU gunakan `headless:=true` dan
  pastikan driver Mesa terpasang; jika sensor kamera/lidar tidak mau jalan, lihat Troubleshooting.

## Hanya untuk pengujian offline tanpa ROS (opsional)
`pip install numpy opencv-python pyyaml shapely matplotlib lxml pytest xacro --break-system-packages`
Untuk membuat ulang `field.yaml` dari gambar: `scikit-image scipy pillow`.
