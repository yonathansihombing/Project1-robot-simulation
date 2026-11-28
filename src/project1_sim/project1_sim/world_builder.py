"""Pembangun world Gazebo (SDF 1.9, Gazebo Harmonic) dari geometri lapangan.

World dibuat dari config/field.yaml + field_scale sehingga ukuran lapangan dapat diubah tanpa mengedit SDF.
Semua model ditulis inline (tidak butuh GZ_SIM_RESOURCE_PATH). Folder ``models/`` berisi model mandiri
(bola, kotak) hasil generator yang sama untuk dipakai manual.

CLI:  ros2 run project1_sim generate_world --scale 0.10 --output /tmp/p1_world.sdf
"""
import argparse
import math
from pathlib import Path
from typing import Tuple

from .field import DEFAULT_SCALE, Field, load_field

WORLD_NAME = "p1_world"

COLORS = {
    # (r, g, b): sengaja tidak memakai warna biru/hijau untuk elemen yang bukan target kamera
    "red": (0.85, 0.05, 0.05),
    "green": (0.0, 0.75, 0.1),
    "blue": (0.0, 0.15, 0.95),
    "line": (0.02, 0.02, 0.02),
    "ground": (0.88, 0.88, 0.88),
    "wall": (0.35, 0.35, 0.38),
    "gate": (1.0, 0.85, 0.0),
    "start": (1.0, 0.5, 0.0),
    "finish": (0.9, 0.0, 0.9),
    "gray": (0.55, 0.55, 0.58),
}


def _mat(rgb, emissive=False) -> str:
    r, g, b = rgb
    em = f"<emissive>{r} {g} {b} 1</emissive>" if emissive else ""
    return (f"<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse>"
            f"<specular>0.05 0.05 0.05 1</specular>{em}</material>")


def _box_visual(name, size, pose, rgb) -> str:
    """Kotak visual saja (tanpa collision)."""
    sx, sy, sz = size
    x, y, z, yaw = pose
    geom = f"<geometry><box><size>{sx:.5f} {sy:.5f} {sz:.5f}</size></box></geometry>"
    return (f"<visual name='{name}_vis'><pose>{x:.5f} {y:.5f} {z:.5f} 0 0 {yaw:.5f}</pose>{geom}"
            f"{_mat(rgb)}</visual>")


def _static_model(name, body, pose=(0, 0, 0, 0)) -> str:
    x, y, z, yaw = pose
    return (f"<model name='{name}'><static>true</static><pose>{x:.5f} {y:.5f} {z:.5f} 0 0 {yaw:.5f}</pose>"
            f"<link name='link'>{body}</link></model>")


def _kinematic_model(name, body, pose=(0, 0, 0, 0)) -> str:
    """Model non-statis kinematik agar Gazebo mempublikasikan posenya secara real-time di dynamic_pose/info."""
    x, y, z, yaw = pose
    return (f"<model name='{name}'><static>false</static><pose>{x:.5f} {y:.5f} {z:.5f} 0 0 {yaw:.5f}</pose>"
            f"<link name='link'><kinematic>true</kinematic><gravity>false</gravity>{body}</link></model>")


def _ball(name, x, y, r, color) -> str:
    geom = f"<geometry><sphere><radius>{r:.5f}</radius></sphere></geometry>"
    body = (f"<collision name='col'>{geom}</collision>"
            f"<visual name='vis'>{geom}{_mat(COLORS[color])}</visual>")
    return _kinematic_model(name, body, (x, y, r, 0))


def _box_model(name, b, height, color) -> str:
    geom = f"<geometry><box><size>{b.size_x:.5f} {b.size_y:.5f} {height:.5f}</size></box></geometry>"
    body = (f"<collision name='col'>{geom}</collision>"
            f"<visual name='vis'>{geom}{_mat(COLORS[color])}</visual>")
    return _kinematic_model(name, body, (b.x, b.y, height / 2.0, b.yaw))


def build_world_sdf(field: Field) -> str:
    s = field.size
    h = s / 2.0
    margin = 0.6
    parts = []

    # ---- lantai + batas lapangan
    ground_geom = f"<geometry><plane><normal>0 0 1</normal><size>{s + 2 * margin:.3f} {s + 2 * margin:.3f}</size></plane></geometry>"
    parts.append(
        "<model name='ground'><static>true</static><link name='link'>"
        "<collision name='col'>" + ground_geom +
        "<surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision>"
        f"<visual name='vis'>{ground_geom}{_mat(COLORS['ground'])}</visual></link></model>")

    t = 0.04
    wall_links = []
    for k, (cx, cy, sx, sy) in enumerate([(0, -h - t / 2, s + 2 * t, t), (0, h + t / 2, s + 2 * t, t),
                                          (-h - t / 2, 0, t, s), (h + t / 2, 0, t, s)]):
        geom = f"<geometry><box><size>{sx:.4f} {sy:.4f} {field.wall_height:.4f}</size></box></geometry>"
        wall_links.append(
            f"<collision name='wall{k}_col'><pose>{cx:.4f} {cy:.4f} {field.wall_height / 2:.4f} 0 0 0</pose>{geom}</collision>"
            f"<visual name='wall{k}_vis'><pose>{cx:.4f} {cy:.4f} {field.wall_height / 2:.4f} 0 0 0</pose>{geom}"
            f"{_mat(COLORS['wall'])}</visual>")
    parts.append(_static_model("field_boundary", "".join(wall_links)))

    # ---- gerbang: bola hijau/merah + strip pembuka gerbang (visual datar kuning)
    for g in field.gates:
        parts.append(_ball(f"gate{g.id}_left_{g.left_color}", g.left[0], g.left[1], field.ball_radius, g.left_color))
        parts.append(_ball(f"gate{g.id}_right_{g.right_color}", g.right[0], g.right[1], field.ball_radius, g.right_color))

    # ---- kotak misi (biru & hijau)
    for b in field.boxes:
        parts.append(_box_model(f"box_{b.color}", b, field.box_height, b.color))

    # ---- penanda START / FINISH (visual datar)
    sx, sy, syaw = field.start
    mk = _box_visual("start", (3.0 * field.scale, 2.0 * field.scale, 0.002), (0, 0, 0.002, 0), COLORS["start"])
    parts.append(_static_model("marker_start", mk, (sx, sy, 0, syaw)))
    fx, fy = field.finish
    mk = _box_visual("finish", (2.2 * field.scale, 3.0 * field.scale, 0.002), (0, 0, 0.002, 0), COLORS["finish"])
    parts.append(_static_model("marker_finish", mk, (fx, fy, 0, 0)))

    plugins = (
        "<plugin filename='gz-sim-physics-system' name='gz::sim::systems::Physics'/>"
        "<plugin filename='gz-sim-user-commands-system' name='gz::sim::systems::UserCommands'/>"
        "<plugin filename='gz-sim-scene-broadcaster-system' name='gz::sim::systems::SceneBroadcaster'/>"
        "<plugin filename='gz-sim-sensors-system' name='gz::sim::systems::Sensors'>"
        "<render_engine>ogre2</render_engine></plugin>"
    )
    light = ("<light type='directional' name='sun'><cast_shadows>false</cast_shadows>"
             "<pose>0 0 10 0 0 0</pose><diffuse>0.9 0.9 0.9 1</diffuse><specular>0.1 0.1 0.1 1</specular>"
             "<direction>-0.3 0.2 -1.0</direction></light>")
    scene = "<scene><ambient>0.55 0.55 0.55 1</ambient><background>0.75 0.85 0.95 1</background><shadows>false</shadows></scene>"
    # Kamera overhead statis seperti pada proyek AAS: melihat seluruh arena dari atas.
    # Kamera overhead mengikuti konfigurasi AAS_KEL6: tegak lurus ke bawah,
    # FOV 1.05 rad dan gambar persegi. Coverage disesuaikan dengan arena Project 1
    # (3.0 m) + margin 0.2 m; tinggi dihitung dari coverage dan FOV.
    camera_coverage = s + 0.4
    camera_fov = 1.05
    camera_height = camera_coverage / (2.0 * math.tan(camera_fov / 2.0))
    camera = (
        "<model name='overhead_camera'><static>true</static>"
        f"<pose>0 0 {camera_height:.4f} 0 1.5708 1.5708</pose><link name='camera_link'>"
        "<sensor name='overhead_camera_sensor' type='camera'><always_on>true</always_on>"
        "<update_rate>10</update_rate><visualize>true</visualize><topic>/overhead_camera/image_raw</topic>"
        f"<camera><horizontal_fov>{camera_fov}</horizontal_fov>"
        "<image><width>640</width><height>640</height><format>R8G8B8</format></image>"
        f"<clip><near>0.1</near><far>{camera_height * 2.0:.1f}</far></clip></camera></sensor>"
        "</link></model>"
    )
    sdf = (
        "<?xml version='1.0'?>\n<sdf version='1.9'>"
        f"<world name='{WORLD_NAME}'>"
        "<physics name='fast' type='ode'><max_step_size>0.004</max_step_size><real_time_factor>1.0</real_time_factor></physics>"
        f"{plugins}{scene}{light}{camera}"
        f"{''.join(parts)}"
        "</world></sdf>\n")
    return sdf


def write_standalone_models(field: Field, out_dir: Path) -> None:
    """Tulis model mandiri (bola merah/hijau/biru, kotak biru/hijau) ke folder models/."""
    out_dir = Path(out_dir)
    r = field.ball_radius
    specs = {"ball_red": ("ball", "red"), "ball_green": ("ball", "green"), "ball_blue": ("ball", "blue"),
             "box_blue": ("box", "blue"), "box_green": ("box", "green")}
    for name, (kind, color) in specs.items():
        d = out_dir / name
        d.mkdir(parents=True, exist_ok=True)
        if kind == "ball":
            geom = f"<geometry><sphere><radius>{r:.4f}</radius></sphere></geometry>"
            z = r
        else:
            geom = "<geometry><box><size>0.30 0.15 0.08</size></box></geometry>"
            z = 0.04
        (d / "model.config").write_text(
            f"<?xml version='1.0'?><model><name>{name}</name><version>1.0</version>"
            f"<sdf version='1.9'>model.sdf</sdf><description>Model {name} (Project 1)</description></model>\n")
        (d / "model.sdf").write_text(
            f"<?xml version='1.0'?>\n<sdf version='1.9'><model name='{name}'><static>true</static>"
            f"<link name='link'><pose>0 0 {z:.4f} 0 0 0</pose><collision name='col'>{geom}</collision>"
            f"<visual name='vis'>{geom}{_mat(COLORS[color])}</visual></link></model></sdf>\n")


def main(argv=None):
    ap = argparse.ArgumentParser(description="Generate world Gazebo Project 1 dari field.yaml")
    ap.add_argument("--scale", type=float, default=DEFAULT_SCALE, help="meter per satuan gambar (default 0.10)")
    ap.add_argument("--field", default=None, help="path field.yaml (opsional)")
    ap.add_argument("--output", default="project1_field.sdf")
    ap.add_argument("--models-dir", default=None, help="jika diisi, tulis juga model mandiri ke folder ini")
    a = ap.parse_args(argv)
    f = load_field(a.field, scale=a.scale)
    Path(a.output).write_text(build_world_sdf(f))
    if a.models_dir:
        write_standalone_models(f, Path(a.models_dir))
    print(f"world ditulis ke {a.output} (scale={a.scale} m/satuan, lapangan {f.size:.2f} x {f.size:.2f} m)")


if __name__ == "__main__":
    main()
