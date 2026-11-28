import math
import re
from pathlib import Path

import pytest
from lxml import etree

from project1_sim.field import load_field
from project1_sim.world_builder import WORLD_NAME, build_world_sdf

ROOT = Path(__file__).resolve().parents[1]


def test_world_sdf_wellformed_and_complete():
    f = load_field(scale=0.30)
    root = etree.fromstring(build_world_sdf(f).encode())
    assert root.tag == "sdf" and root.get("version") == "1.9"
    world = root.find("world")
    assert world.get("name") == WORLD_NAME
    names = [m.get("name") for m in world.findall("model")]
    assert len(names) == len(set(names)), "nama model harus unik"
    for n in ["ground", "field_boundary", "box_blue", "box_green",
              "marker_start", "marker_finish"]:
        assert n in names
    assert "track_line" not in names
    assert "dock_body" not in names
    assert not any(n.startswith("dock_ball_blue") for n in names)
    assert not any(n.startswith("gate") and n.endswith("_opening") for n in names)
    assert sum(1 for n in names if re.match(r"gate\d+_(left|right)_", n)) == 20
    plugins = {p.get("filename") for p in world.findall("plugin")}
    assert {"gz-sim-physics-system", "gz-sim-sensors-system", "gz-sim-scene-broadcaster-system",
            "gz-sim-user-commands-system"} <= plugins


def test_world_scales_with_field_scale():
    a = etree.fromstring(build_world_sdf(load_field(scale=0.3)).encode())
    b = etree.fromstring(build_world_sdf(load_field(scale=0.6)).encode())

    def ball(root):
        m = [m for m in root.iter("model") if m.get("name") == "gate1_left_green"][0]
        return [float(v) for v in m.find("pose").text.split()[:2]]
    pa, pb = ball(a), ball(b)
    assert math.isclose(pb[0], 2 * pa[0], rel_tol=1e-3, abs_tol=1e-4)


def test_committed_world_matches_generator():
    committed = (ROOT / "worlds" / "project1_field.sdf").read_text()
    assert committed == build_world_sdf(load_field(scale=0.10)), \
        "worlds/project1_field.sdf kedaluwarsa: jalankan `python3 -m project1_sim.world_builder --output worlds/project1_field.sdf`"


def test_xacro_expands_and_is_consistent():
    xacro = pytest.importorskip("xacro")
    xf = ROOT.parent / "project1_description" / "urdf" / "p1_robot.urdf.xacro"
    if not xf.exists():
        pytest.skip("paket deskripsi tidak ditemukan")
    xml = xacro.process_file(str(xf)).toxml()
    r = etree.fromstring(xml.encode())
    links = {l.get("name") for l in r.findall("link")}
    for j in r.findall("joint"):
        assert j.find("parent").get("link") in links and j.find("child").get("link") in links
    for need in ["base_link", "left_wheel", "right_wheel", "led_blue_link", "led_green_link", "led_red_link",
                 "led_housing_link", "aruco_link", "mini_pc_link", "battery_link", "motor_driver_link",
                 "left_motor", "right_motor"]:
        assert need in links
    jn = {j.get("name") for j in r.findall("joint")}
    assert {"left_wheel_joint", "right_wheel_joint", "led_blue_slider_joint", "led_green_slider_joint",
            "led_red_slider_joint"} <= jn
    assert not any("lidar" in name.lower() for name in links | jn)
    assert "gz-sim-diff-drive-system" in xml and "gz::sim::systems::DiffDrive" in xml
    topics = {t.text for t in r.iter("topic")}
    assert {"/cmd_vel", "/led/blue/cmd_pos", "/led/green/cmd_pos", "/led/red/cmd_pos"} <= topics
    assert "/scan" not in topics and "/camera/image_raw" not in topics
    from project1_sim.world_builder import build_world_sdf
    from project1_sim.field import load_field
    world = build_world_sdf(load_field(scale=0.10))
    assert "overhead_camera" in world and "/overhead_camera/image_raw" in world
    assert "<pose>0 0 2.9350 0 1.5708 1.5708</pose>" in world
    assert "<horizontal_fov>1.05</horizontal_fov>" in world
    assert "track_line" not in world


def test_bridge_topics_match_plugins():
    import yaml
    br = yaml.safe_load((ROOT / "config" / "bridge.yaml").read_text())
    names = {b["ros_topic_name"] for b in br}
    assert {"/cmd_vel", "/joint_states", "/overhead_camera/image_raw", "/led/blue/cmd_pos", "/clock",
            "/ground_truth/odom"} <= names
    assert "/scan" not in names and "/camera/image_raw" not in names
    for b in br:
        assert b["direction"] in ("GZ_TO_ROS", "ROS_TO_GZ")


def test_params_consistent_with_urdf_and_code():
    import yaml
    p = yaml.safe_load((ROOT / "config" / "params.yaml").read_text())
    from project1_sim.core.navigation import NavParams
    nav = p["path_follower"]["ros__parameters"]
    for k in NavParams().__dict__:
        assert k in nav, f"parameter {k} belum ada di params.yaml"
    assert nav["allow_sensorless"] is True
    assert p["camera_detector"]["ros__parameters"]["image_topic"] == "/overhead_camera/image_raw"
