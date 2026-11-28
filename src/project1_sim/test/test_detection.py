import cv2
import numpy as np

from project1_sim.core.detection import DetectionTracker, detect_boxes

BLUE, GREEN, RED = (242, 38, 0), (25, 190, 0), (13, 13, 217)   # BGR


def canvas():
    return np.full((480, 640, 3), 215, np.uint8)


def test_blue_box_detected_and_green_not():
    img = canvas()
    cv2.rectangle(img, (200, 300), (300, 340), BLUE, -1)
    d = detect_boxes(img)
    assert len(d["blue"]) == 1 and not d["green"]
    assert abs(d["blue"][0].cx - 250.0) < 2 and d["blue"][0].area > 3000


def test_green_box_detected_and_blue_not():
    img = canvas()
    cv2.rectangle(img, (400, 300), (480, 330), GREEN, -1)
    d = detect_boxes(img)
    assert len(d["green"]) == 1 and not d["blue"]
    assert d["green"][0].cx_norm > 0


def test_both_colors_and_red_ignored():
    img = canvas()
    cv2.rectangle(img, (50, 300), (130, 340), BLUE, -1)
    cv2.rectangle(img, (400, 300), (480, 330), GREEN, -1)
    cv2.rectangle(img, (250, 300), (330, 340), RED, -1)
    d = detect_boxes(img)
    assert len(d["blue"]) == 1 and len(d["green"]) == 1


def test_round_balls_are_not_boxes():
    img = canvas()
    cv2.circle(img, (200, 250), 30, BLUE, -1)      # bola biru (dock)
    cv2.circle(img, (400, 250), 30, GREEN, -1)     # bola hijau (gerbang)
    d = detect_boxes(img)
    assert not d["blue"] and not d["green"]


def test_oval_objects_are_not_boxes():
    img = canvas()
    cv2.ellipse(img, (200, 250), (42, 30), 0, 0, 360, BLUE, -1)
    cv2.ellipse(img, (400, 250), (38, 27), 25, 0, 360, GREEN, -1)
    d = detect_boxes(img)
    assert not d["blue"] and not d["green"]


def test_hexagon_like_perspective_box_accepted():
    img = canvas()
    pts = np.array([[200, 310], [290, 310], [300, 330], [300, 345], [190, 345], [190, 330]], np.int32)
    cv2.fillConvexPoly(img, pts, BLUE)
    d = detect_boxes(img)
    assert len(d["blue"]) == 1


def test_noise_and_small_blobs_rejected():
    rng = np.random.default_rng(0)
    img = np.clip(canvas().astype(int) + rng.normal(0, 6, (480, 640, 3)), 0, 255).astype(np.uint8)
    cv2.rectangle(img, (10, 10), (14, 14), BLUE, -1)        # terlalu kecil
    img[100:102, 100:140] = GREEN                            # garis tipis
    d = detect_boxes(img)
    assert not d["blue"] and not d["green"]


def test_hsv_tolerance_for_shaded_box():
    img = canvas()
    cv2.rectangle(img, (200, 300), (300, 340), (150, 25, 0), -1)   # biru lebih gelap (bayangan)
    assert len(detect_boxes(img)["blue"]) == 1


def test_tracker_confirms_after_n_frames():
    img = canvas()
    cv2.rectangle(img, (200, 300), (300, 340), BLUE, -1)
    tr = DetectionTracker(2)
    d = detect_boxes(img)
    assert tr.update(d)["blue"] is False
    assert tr.update(d)["blue"] is True
    assert tr.update(detect_boxes(canvas()))["blue"] is False


def test_low_resolution_round_objects_are_not_boxes():
    # Simulasi bola kecil/jauh di kamera; kontur tetap harus ditolak.
    img = canvas()
    cv2.circle(img, (200, 250), 10, BLUE, -1)
    cv2.circle(img, (400, 250), 13, GREEN, -1)
    d = detect_boxes(img)
    assert not d["blue"] and not d["green"]


def test_green_gate_ball_not_detected_even_if_low_resolution():
    img = canvas()
    # A gate ball can look polygonal at low resolution; it must still be rejected.
    cv2.circle(img, (320, 240), 22, GREEN, -1)
    d = detect_boxes(img)
    assert not d["green"]


def test_box_still_detected_with_circularity_filter():
    img = canvas()
    cv2.rectangle(img, (220, 300), (320, 340), GREEN, -1)
    d = detect_boxes(img)
    assert len(d["green"]) == 1


def test_near_square_gate_ball_rejected_by_aspect_ratio():
    img = canvas()
    cv2.circle(img, (320, 240), 22, GREEN, -1)
    d = detect_boxes(img)
    assert not d["green"]


def test_field_rectangle_detected_with_aspect_filter():
    img = canvas()
    cv2.rectangle(img, (220, 300), (300, 330), GREEN, -1)
    d = detect_boxes(img)
    assert len(d["green"]) == 1
