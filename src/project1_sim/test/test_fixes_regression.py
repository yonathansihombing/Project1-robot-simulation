"""Regression tests for 5x robot scale, hidden-when-off LEDs, gate arrow overlay, box avoidance, and finish stop."""
import math
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest
import rclpy
from lxml import etree

from project1_sim.camera_detector import annotate_gate_pairs
from project1_sim.camera_gate_navigator import CameraGateNavigator
from project1_sim.field import load_field
from project1_sim.led_controller import LedControllerNode


ROOT = Path(__file__).resolve().parents[1]


def test_urdf_5x_scale_and_led_hidden_at_zero():
    xacro = pytest.importorskip("xacro")
    xf = ROOT.parent / "project1_description" / "urdf" / "p1_robot.urdf.xacro"
    xml = xacro.process_file(str(xf)).toxml()
    r = etree.fromstring(xml.encode())

    # Wheel separation 1.10 m (5x 0.22), wheel radius 0.225 m (5x 0.045)
    for j in r.findall("joint"):
        if j.get("name") == "left_wheel_joint":
            xyz = [float(v) for v in j.find("origin").get("xyz").split()]
            assert math.isclose(xyz[1], 0.55, abs_tol=1e-4)
        if j.get("name") == "led_blue_slider_joint":
            lim = j.find("limit")
            assert float(lim.get("upper")) >= 0.26

    housing = next(l for l in r.findall("link") if l.get("name") == "led_housing_link")
    hbox = [float(v) for v in housing.find("visual/geometry/box").get("size").split()]
    h_orig = [float(v) for v in next(
        j for j in r.findall("joint") if j.get("name") == "led_housing_joint"
    ).find("origin").get("xyz").split()]

    for color in ("blue", "green", "red"):
        bulb = next(l for l in r.findall("link") if l.get("name") == f"led_{color}_link")
        rad = float(bulb.find("visual/geometry/sphere").get("radius"))
        j_orig = [float(v) for v in next(
            j for j in r.findall("joint") if j.get("name") == f"led_{color}_slider_joint"
        ).find("origin").get("xyz").split()]
        # At q=0 (OFF), sphere must fit completely inside housing on X, Y, Z
        assert abs(j_orig[0] - h_orig[0]) + rad < hbox[0] / 2.0
        assert abs(j_orig[1] - h_orig[1]) + rad < hbox[1] / 2.0
        assert abs(j_orig[2] - h_orig[2]) + rad < hbox[2] / 2.0
        # At q=0.26 (ON), sphere bottom must be completely above housing top
        assert (j_orig[2] + 0.26 - rad) > (h_orig[2] + hbox[2] / 2.0)


def test_overhead_camera_draws_connecting_line_and_center_arrow():
    field = load_field(scale=0.50)
    cam_h = (field.size + 0.4) / (2.0 * math.tan(1.05 / 2.0))
    w = h = 640
    focal = (w / 2.0) / math.tan(1.05 / 2.0)
    depth = cam_h - field.ball_radius
    img = np.full((h, w, 3), 225, dtype=np.uint8)
    for g in field.gates:
        for pt, bgr in ((g.right, (10, 10, 220)), (g.left, (10, 190, 10))):
            px = int(round((w - 1) / 2.0 + pt[0] * focal / depth))
            py = int(round((h - 1) / 2.0 - pt[1] * focal / depth))
            cv2.circle(img, (px, py), 8, bgr, -1)

    out = annotate_gate_pairs(img, field=field, camera_height=cam_h)
    # Gate 1 midpoint in pixel space should have the cyan/yellow connecting line & arrow drawn (not plain gray 225)
    g1 = field.gates[0]
    mx = int(round((w - 1) / 2.0 + g1.center[0] * focal / depth))
    my = int(round((h - 1) / 2.0 - g1.center[1] * focal / depth))
    patch = out[max(0, my - 12):my + 13, max(0, mx - 12):mx + 13]
    # Connecting line + yellow arrow produce strong yellow/cyan channel differences vs gray background
    assert np.any((patch[:, :, 1] > 235) & (patch[:, :, 0] < 100)) or np.any(patch[:, :, 0] > 240)


def test_rviz_markers_publishes_without_error():
    from project1_sim.rviz_markers import RvizMarkersNode
    rclpy.init()
    try:
        node = RvizMarkersNode()
        node.publish_field_markers()
        node.publish_dynamic()
    finally:
        rclpy.shutdown()


def test_navigator_avoids_green_box_and_stops_at_finish():
    rclpy.init()
    try:
        nav = CameraGateNavigator()
        nav.enabled = True
        nav.phase = 'TO_GREEN'
        nav.visited = set(range(1, 11))
        nav.target_gate = 11
        nav.track_path.seg_idx = 40

        # Free point approaching the green box from the right/south-east side
        gb = nav.box_poses['green']
        start_xy = np.array([gb['pos'][0] + 1.5, gb['pos'][1] + 0.1], dtype=float)
        nav.pose = (float(start_xy[0]), float(start_xy[1]), math.pi)
        nav.pose_t = 1e9
        s_c, _ = nav.track_path.closest(start_xy[0], start_xy[1])

        circles, rects = nav._obstacles(exclude_gate=None)
        assert nav._track_ahead_blocked(start_xy[0], start_xy[1], s_c, circles, rects)
        detour, _ = nav._plan_detour(start_xy, s_c, circles, rects)
        assert detour is not None and len(detour) >= 2
        for pt in detour:
            assert nav._free(pt, circles, rects)

        # Full closed-loop kinematic simulation from START to FINISH
        nav.track_path.reset()
        nav.visited.clear()
        nav.objects_done.clear()
        nav.target_gate = 1
        nav.detour_pts = None
        nav.phase = 'TO_GATE'
        x, y, yaw = nav.field.start
        dt = 0.05
        t_sim = 1.0
        min_box_clear = float('inf')
        min_ball_clear = float('inf')
        blue_paused = False
        green_paused = False

        # Stub clock so now_sec(nav) and _publish_path use simulated time
        from builtin_interfaces.msg import Time
        nav.get_clock = lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(
                nanoseconds=int(t_sim * 1e9),
                to_msg=lambda: Time(sec=int(t_sim), nanosec=int((t_sim % 1.0) * 1e9)),
            )
        )
        led = LedControllerNode()
        led.update_color()
        assert led.color == 'off'  # Must start completely OFF

        for _ in range(4000):  # up to 150s sim time
            nav.pose = (x, y, yaw)
            nav.pose_t = t_sim
            nav.loop()
            led.robot_xy = (x, y)
            if nav.phase == 'FINISHED':
                led.finished = True
            led.update_color()
            if led.color == 'blue':
                blue_paused = True
            elif led.color == 'green':
                green_paused = True
            if nav.phase == 'FINISHED':
                assert led.color == 'red'
                break
            v, w = nav.last_cmd_v, nav.last_cmd_w
            x += v * math.cos(yaw) * dt
            y += v * math.sin(yaw) * dt
            yaw = math.atan2(math.sin(yaw + w * dt), math.cos(yaw + w * dt))
            t_sim += dt

            for b in nav.box_poses.values():
                dx, dy = x - b['pos'][0], y - b['pos'][1]
                d_rect = math.hypot(max(abs(dx) - b['hx'], 0.0), max(abs(dy) - b['hy'], 0.0)) - nav.robot_radius
                min_box_clear = min(min_box_clear, d_rect)
            for g in nav.gates.values():
                for key in ('red', 'green'):
                    d_ball = float(np.linalg.norm(np.array([x, y]) - g[key])) - nav.field.ball_radius - nav.robot_half_width
                    min_ball_clear = min(min_ball_clear, d_ball)

        assert nav.phase == 'FINISHED', f'Did not finish, ended in {nav.phase} at ({x:.2f}, {y:.2f})'
        assert len(nav.visited) == 10
        assert blue_paused and green_paused
        assert min_box_clear > 0.05, f'Collided/grazed box: clearance={min_box_clear:.3f}'
        assert min_ball_clear > 0.05, f'Collided/grazed gate ball: clearance={min_ball_clear:.3f}'
        # After FINISHED, next loop ticks must keep v=0, w=0
        for _ in range(5):
            t_sim += dt
            nav.pose = (x, y, yaw)
            nav.pose_t = t_sim
            nav.loop()
            assert nav.last_cmd_v == 0.0 and nav.last_cmd_w == 0.0

        # Test moved-box scenario: move green box directly onto a track waypoint after Gate 7
        nav.track_path.reset()
        nav.visited.clear()
        nav.objects_done.clear()
        nav.target_gate = 1
        nav.detour_pts = None
        nav.phase = 'TO_GATE'
        nav.box_poses['green']['pos'] = np.array([4.5, 4.0], dtype=float)
        led.boxes['green'] = (4.5, 4.0, led.boxes['green'][2], led.boxes['green'][3], led.boxes['green'][4])
        led.finished = False
        x, y, yaw = nav.field.start
        t_sim = 1.0
        moved_min_clear = float('inf')
        for _ in range(4000):
            nav.pose = (x, y, yaw)
            nav.pose_t = t_sim
            nav.loop()
            if nav.phase == 'FINISHED':
                break
            v, w = nav.last_cmd_v, nav.last_cmd_w
            x += v * math.cos(yaw) * dt
            y += v * math.sin(yaw) * dt
            yaw = math.atan2(math.sin(yaw + w * dt), math.cos(yaw + w * dt))
            t_sim += dt
            b = nav.box_poses['green']
            d_rect = math.hypot(max(abs(x - b['pos'][0]) - b['hx'], 0.0), max(abs(y - b['pos'][1]) - b['hy'], 0.0)) - nav.robot_radius
            moved_min_clear = min(moved_min_clear, d_rect)

        assert nav.phase == 'FINISHED', f'Moved-box run did not finish: {nav.phase}'
        assert moved_min_clear > 0.05, f'Collided with moved green box: {moved_min_clear:.3f}'
        led.destroy_node()
        nav.destroy_node()
    finally:
        rclpy.try_shutdown()
