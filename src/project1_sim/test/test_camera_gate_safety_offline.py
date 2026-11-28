"""Offline regression tests for Project 1's AAS-style gate corridor geometry."""
import math
from pathlib import Path

import numpy as np
import yaml

from project1_sim.field import Field


def _field():
    cfg = Path(__file__).resolve().parents[1] / "config" / "field.yaml"
    return Field(yaml.safe_load(cfg.read_text(encoding="utf-8")))


def _point_free(p, field, target_id):
    half = 0.1025
    for gate in field.gates:
        radius = (min(field.ball_radius + half + 0.01, gate.width * 0.40)
                  if gate.id == target_id else field.ball_radius + half + 0.035)
        for ball in (gate.left, gate.right):
            if np.linalg.norm(p - np.asarray(ball, dtype=float)) < radius:
                return False
    for box in field.boxes:
        margin = half + 0.045
        d = p - np.array([box.x, box.y])
        c, s = math.cos(box.yaw), math.sin(box.yaw)
        lx, ly = c*d[0] + s*d[1], -s*d[0] + c*d[1]
        if abs(lx) < box.size_x/2 + margin and abs(ly) < box.size_y/2 + margin:
            return False
    return True


def test_all_gate_crossing_corridors_are_clear_with_aas_approach_distance():
    field = _field()
    assert len(field.gates) == 10
    for gate in field.gates:
        center = np.asarray(gate.center, dtype=float)
        axis = np.asarray(gate.left, dtype=float) - np.asarray(gate.right, dtype=float)
        axis /= np.linalg.norm(axis)
        normal = np.array([-axis[1], axis[0]])
        approach, exit_point = center - normal * 0.12, center + normal * 0.12
        for a, b in ((approach, center), (center, exit_point)):
            for k in range(1, 100):
                p = a + (b - a) * (k / 100.0)
                assert _point_free(p, field, gate.id), f"gate {gate.id} corridor collides at {p}"


def test_rviz_route_path_is_not_shown_as_gate_line_by_default():
    rviz = Path(__file__).resolve().parents[1] / "rviz" / "project1.rviz"
    text = rviz.read_text(encoding="utf-8")
    route_block = text.split("Name: Rute A* dari robot ke target (opsional)", 1)[1].split("- Class:", 1)[0]
    assert "Enabled: false" in route_block
    assert "/field/markers" in text


def test_all_gate_crossing_corridors_are_clear_for_5x_robot():
    field = _field()
    assert len(field.gates) == 10
    half_5x = 0.615
    for gate in field.gates:
        center = np.asarray(gate.center, dtype=float)
        # Robot lebar 1.23 m harus muat melewati celah antar bola gerbang
        assert gate.width - 2 * field.ball_radius > 2 * half_5x + 0.25
        axis = np.asarray(gate.left, dtype=float) - np.asarray(gate.right, dtype=float)
        axis /= np.linalg.norm(axis)
        normal = np.array([-axis[1], axis[0]])
        approach, exit_point = center - normal * 0.35, center + normal * 0.35
        for a, b in ((approach, center), (center, exit_point)):
            for k in range(1, 50):
                p = a + (b - a) * (k / 50.0)
                for ball in (gate.left, gate.right):
                    assert np.linalg.norm(p - np.asarray(ball, dtype=float)) > field.ball_radius + half_5x + 0.10


def test_gate_visual_line_and_center_arrow_exist():
    markers = Path(__file__).resolve().parents[1] / "project1_sim" / "rviz_markers.py"
    camera = Path(__file__).resolve().parents[1] / "project1_sim" / "camera_detector.py"
    marker_text = markers.read_text(encoding="utf-8")
    camera_text = camera.read_text(encoding="utf-8")
    assert "cv2.line(img, rp, gp" in camera_text
    assert "cv2.arrowedLine(" in camera_text
    assert "Marker.ARROW" in marker_text
    assert 'frame=\"map\"' in marker_text
